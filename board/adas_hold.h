#ifndef BOARD_ADAS_HOLD_H
#define BOARD_ADAS_HOLD_H

// Fork (Ioniq 6 openpilot long, 2026-12-07): keep the ADAS DRV muted through a comma reboot while the car is Ready.
// The ECU is muted by a UDS communication control that it accepts only before Ready and that lasts only while a
// tester present keeps its diagnostic session open (S3 ~5 s). On a comma reboot the heartbeat stops, the panda goes
// SILENT, the ECU returns and the car latches a relay malfunction and the brake ECU's SCC fault for the drive.
//
// pandad uploads the frames card sends while not engaged (SCC standby, zero torque, ...) plus the tester present and
// arms a hold. While armed, with the ignition on and a car safety mode set, the panda sends these frames itself,
// through the safety tx hook, as soon as the host has sent none of the standby addresses for HOST_GAP_US (card
// stopped: comma reboot or crash; the brake ECU faults after ~1.25 s without SCC frames), and stops the moment the
// host sends them again. A heartbeat loss keeps the car mode instead of going SILENT while armed. The hold is
// disarmed when the host clears it, the ignition goes off or it has run for the armed number of seconds; the ECU
// then comes back by itself after S3. Frames on HKG CAN-FD addresses get a fresh 8-bit counter in byte 2 and the
// CRC-16 in bytes 0-1.

#define ADAS_HOLD_ENABLED
#define ADAS_HOLD_SLOTS 12U
#define ADAS_HOLD_MAX_S 120U
#define ADAS_HOLD_MIN_PERIOD_MS 10U
#define ADAS_HOLD_MAX_PERIOD_MS 5000U
#define ADAS_HOLD_HOST_GAP_US 500000U  // a short card stall while engaged must not inject standby frames

typedef struct {
  bool used;
  bool hkg_crc;
  uint8_t bus;
  uint8_t len;
  uint8_t counter;
  uint16_t addr;
  uint16_t period_ms;
  uint32_t next_us;
  uint8_t data[64];
} adas_hold_slot_t;

static adas_hold_slot_t adas_hold_slots[ADAS_HOLD_SLOTS];
static uint16_t adas_hold_seconds = 0U;  // armed when > 0
static bool adas_hold_active = false;    // sending
static bool adas_hold_eligible = false;  // ignition on and a car safety mode (tick, 1 Hz)
static bool adas_hold_host_seen = false;
static uint32_t adas_hold_last_host_us = 0U;
static uint16_t adas_hold_elapsed_s = 0U;
static uint32_t adas_hold_sent = 0U;

static const uint16_t adas_hold_crc_lut[256] = {
  0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U, 0x8108U, 0x9129U, 0xA14AU, 0xB16BU,
  0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU, 0x1231U, 0x0210U, 0x3273U, 0x2252U, 0x52B5U, 0x4294U, 0x72F7U, 0x62D6U,
  0x9339U, 0x8318U, 0xB37BU, 0xA35AU, 0xD3BDU, 0xC39CU, 0xF3FFU, 0xE3DEU, 0x2462U, 0x3443U, 0x0420U, 0x1401U,
  0x64E6U, 0x74C7U, 0x44A4U, 0x5485U, 0xA56AU, 0xB54BU, 0x8528U, 0x9509U, 0xE5EEU, 0xF5CFU, 0xC5ACU, 0xD58DU,
  0x3653U, 0x2672U, 0x1611U, 0x0630U, 0x76D7U, 0x66F6U, 0x5695U, 0x46B4U, 0xB75BU, 0xA77AU, 0x9719U, 0x8738U,
  0xF7DFU, 0xE7FEU, 0xD79DU, 0xC7BCU, 0x48C4U, 0x58E5U, 0x6886U, 0x78A7U, 0x0840U, 0x1861U, 0x2802U, 0x3823U,
  0xC9CCU, 0xD9EDU, 0xE98EU, 0xF9AFU, 0x8948U, 0x9969U, 0xA90AU, 0xB92BU, 0x5AF5U, 0x4AD4U, 0x7AB7U, 0x6A96U,
  0x1A71U, 0x0A50U, 0x3A33U, 0x2A12U, 0xDBFDU, 0xCBDCU, 0xFBBFU, 0xEB9EU, 0x9B79U, 0x8B58U, 0xBB3BU, 0xAB1AU,
  0x6CA6U, 0x7C87U, 0x4CE4U, 0x5CC5U, 0x2C22U, 0x3C03U, 0x0C60U, 0x1C41U, 0xEDAEU, 0xFD8FU, 0xCDECU, 0xDDCDU,
  0xAD2AU, 0xBD0BU, 0x8D68U, 0x9D49U, 0x7E97U, 0x6EB6U, 0x5ED5U, 0x4EF4U, 0x3E13U, 0x2E32U, 0x1E51U, 0x0E70U,
  0xFF9FU, 0xEFBEU, 0xDFDDU, 0xCFFCU, 0xBF1BU, 0xAF3AU, 0x9F59U, 0x8F78U, 0x9188U, 0x81A9U, 0xB1CAU, 0xA1EBU,
  0xD10CU, 0xC12DU, 0xF14EU, 0xE16FU, 0x1080U, 0x00A1U, 0x30C2U, 0x20E3U, 0x5004U, 0x4025U, 0x7046U, 0x6067U,
  0x83B9U, 0x9398U, 0xA3FBU, 0xB3DAU, 0xC33DU, 0xD31CU, 0xE37FU, 0xF35EU, 0x02B1U, 0x1290U, 0x22F3U, 0x32D2U,
  0x4235U, 0x5214U, 0x6277U, 0x7256U, 0xB5EAU, 0xA5CBU, 0x95A8U, 0x8589U, 0xF56EU, 0xE54FU, 0xD52CU, 0xC50DU,
  0x34E2U, 0x24C3U, 0x14A0U, 0x0481U, 0x7466U, 0x6447U, 0x5424U, 0x4405U, 0xA7DBU, 0xB7FAU, 0x8799U, 0x97B8U,
  0xE75FU, 0xF77EU, 0xC71DU, 0xD73CU, 0x26D3U, 0x36F2U, 0x0691U, 0x16B0U, 0x6657U, 0x7676U, 0x4615U, 0x5634U,
  0xD94CU, 0xC96DU, 0xF90EU, 0xE92FU, 0x99C8U, 0x89E9U, 0xB98AU, 0xA9ABU, 0x5844U, 0x4865U, 0x7806U, 0x6827U,
  0x18C0U, 0x08E1U, 0x3882U, 0x28A3U, 0xCB7DU, 0xDB5CU, 0xEB3FU, 0xFB1EU, 0x8BF9U, 0x9BD8U, 0xABBBU, 0xBB9AU,
  0x4A75U, 0x5A54U, 0x6A37U, 0x7A16U, 0x0AF1U, 0x1AD0U, 0x2AB3U, 0x3A92U, 0xFD2EU, 0xED0FU, 0xDD6CU, 0xCD4DU,
  0xBDAAU, 0xAD8BU, 0x9DE8U, 0x8DC9U, 0x7C26U, 0x6C07U, 0x5C64U, 0x4C45U, 0x3CA2U, 0x2C83U, 0x1CE0U, 0x0CC1U,
  0xEF1FU, 0xFF3EU, 0xCF5DU, 0xDF7CU, 0xAF9BU, 0xBFBAU, 0x8FD9U, 0x9FF8U, 0x6E17U, 0x7E36U, 0x4E55U, 0x5E74U,
  0x2E93U, 0x3EB2U, 0x0ED1U, 0x1EF0U,
};

static uint16_t adas_hold_crc_step(uint16_t crc, uint8_t b) {
  return (uint16_t)(((uint32_t)crc << 8U) ^ adas_hold_crc_lut[((crc >> 8U) ^ b) & 0xFFU]);
}

static uint16_t adas_hold_checksum(uint16_t addr, const uint8_t *d, uint8_t len) {
  uint16_t crc = 0U;
  for (uint8_t i = 2U; i < len; i++) {
    crc = adas_hold_crc_step(crc, d[i]);
  }
  crc = adas_hold_crc_step(crc, (uint8_t)(addr & 0xFFU));
  crc = adas_hold_crc_step(crc, (uint8_t)((addr >> 8U) & 0xFFU));
  if (len == 8U) {
    crc ^= 0x5F29U;
  } else if (len == 16U) {
    crc ^= 0x041DU;
  } else if (len == 24U) {
    crc ^= 0x819DU;
  } else if (len == 32U) {
    crc ^= 0x9F5BU;
  } else {
  }
  return crc;
}

static bool adas_hold_len_valid(uint8_t len) {
  bool valid = false;
  for (uint8_t i = 0U; i < 16U; i++) {
    if (dlc_to_len[i] == len) {
      valid = true;
    }
  }
  return valid && (len > 0U);
}

// **** host commands (control requests 0x9a-0x9f), refused while a hold runs ****

void adas_hold_clear(void) {
  adas_hold_active = false;
  adas_hold_host_seen = false;
  adas_hold_seconds = 0U;
  adas_hold_elapsed_s = 0U;
  for (uint8_t i = 0U; i < ADAS_HOLD_SLOTS; i++) {
    adas_hold_slots[i].used = false;
  }
}

// param1: slot << 11 | address (11 bit), param2: bus << 14 | hkg_crc << 13 | length
bool adas_hold_set_header(uint16_t param1, uint16_t param2) {
  uint8_t slot = (uint8_t)(param1 >> 11U);
  uint8_t bus = (uint8_t)(param2 >> 14U);
  uint8_t len = (uint8_t)(param2 & 0x7FU);
  bool ok = !adas_hold_active && (slot < ADAS_HOLD_SLOTS) && (bus < PANDA_CAN_CNT) && adas_hold_len_valid(len);
  if (ok) {
    adas_hold_slot_t *s = &adas_hold_slots[slot];
    s->used = true;
    s->addr = param1 & 0x7FFU;
    s->bus = bus;
    s->len = len;
    s->hkg_crc = ((param2 >> 13U) & 1U) == 1U;
    s->period_ms = 0U;
    (void)memset(s->data, 0, sizeof(s->data));
  }
  return ok;
}

bool adas_hold_set_period(uint16_t slot, uint16_t period_ms) {
  bool ok = !adas_hold_active && (slot < ADAS_HOLD_SLOTS) && adas_hold_slots[slot].used &&
            (period_ms >= ADAS_HOLD_MIN_PERIOD_MS) && (period_ms <= ADAS_HOLD_MAX_PERIOD_MS);
  if (ok) {
    adas_hold_slots[slot].period_ms = period_ms;
  }
  return ok;
}

// param1: slot << 8 | byte offset, param2: data[offset] | data[offset + 1] << 8
bool adas_hold_set_data(uint16_t param1, uint16_t param2) {
  uint8_t slot = (uint8_t)(param1 >> 8U);
  uint8_t offset = (uint8_t)(param1 & 0xFFU);
  bool ok = !adas_hold_active && (slot < ADAS_HOLD_SLOTS) && adas_hold_slots[slot].used &&
            ((uint32_t)offset + 1U < adas_hold_slots[slot].len);
  if (ok) {
    adas_hold_slots[slot].data[offset] = (uint8_t)(param2 & 0xFFU);
    adas_hold_slots[slot].data[offset + 1U] = (uint8_t)(param2 >> 8U);
  }
  return ok;
}

bool adas_hold_arm(uint16_t seconds) {
  adas_hold_host_seen = false;
  bool any = false;
  bool complete = true;
  for (uint8_t i = 0U; i < ADAS_HOLD_SLOTS; i++) {
    if (adas_hold_slots[i].used) {
      any = true;
      complete = complete && (adas_hold_slots[i].period_ms != 0U);
    }
  }
  bool ok = !adas_hold_active && any && complete && (seconds > 0U) && (seconds <= ADAS_HOLD_MAX_S);
  if (ok) {
    adas_hold_seconds = seconds;
  }
  return ok;
}

// sending, armed seconds, elapsed seconds, frames sent (low byte)
int adas_hold_status(uint8_t *resp) {
  resp[0] = adas_hold_active ? 1U : 0U;
  resp[1] = (uint8_t)adas_hold_seconds;
  resp[2] = (uint8_t)MIN(adas_hold_elapsed_s, 0xFFU);
  resp[3] = (uint8_t)(adas_hold_sent & 0xFFU);
  return 4;
}

// **** firmware side ****

// tick handler, heartbeat lost: keep the car mode (no SILENT) while armed
bool adas_hold_keep(bool started, bool car_safety_mode) {
  return (adas_hold_seconds > 0U) && started && car_safety_mode;
}

// tick handler at 1 Hz
void adas_hold_tick(bool started, bool car_safety_mode) {
  adas_hold_eligible = (adas_hold_seconds > 0U) && started && car_safety_mode;
  if (!started && (adas_hold_seconds > 0U)) {
    print("adas hold: ignition off, disarmed\n");
    adas_hold_clear();
  } else if (adas_hold_active) {
    adas_hold_elapsed_s += 1U;
    if (!car_safety_mode) {
      adas_hold_active = false;
    } else if (adas_hold_elapsed_s >= adas_hold_seconds) {
      print("adas hold: time up, disarmed\n");
      adas_hold_clear();
    } else {
    }
  } else {
  }
}

// host CAN tx (comms): one of the standby addresses from the host means card is sending, the hold steps back
void adas_hold_host_tx(const CANPacket_t *pkt) {
  if (adas_hold_seconds > 0U) {
    for (uint8_t i = 0U; i < ADAS_HOLD_SLOTS; i++) {
      const adas_hold_slot_t *s = &adas_hold_slots[i];
      if (s->used && s->hkg_crc && (s->addr == pkt->addr) && (s->bus == pkt->bus)) {
        adas_hold_last_host_us = microsecond_timer_get();
        adas_hold_host_seen = true;
        if (adas_hold_active) {
          adas_hold_active = false;
          print("adas hold: host sending again\n");
        }
      }
    }
  }
}

static void adas_hold_start(uint32_t now) {
  for (uint8_t i = 0U; i < ADAS_HOLD_SLOTS; i++) {
    adas_hold_slots[i].next_us = now;
    adas_hold_slots[i].counter = adas_hold_slots[i].data[2];
  }
  adas_hold_elapsed_s = 0U;
  adas_hold_active = true;
  print("adas hold: host stopped sending, holding the ADAS DRV off\n");
}

// from CAN rx (the ECAN is busy while the car is on): send what is due
void adas_hold_service(void) {
  uint32_t now = microsecond_timer_get();
  if (!adas_hold_active && adas_hold_eligible && adas_hold_host_seen && (adas_hold_seconds > 0U) &&
      ((now - adas_hold_last_host_us) > ADAS_HOLD_HOST_GAP_US)) {
    adas_hold_start(now);
  }
  if (adas_hold_active) {
    for (uint8_t i = 0U; i < ADAS_HOLD_SLOTS; i++) {
      adas_hold_slot_t *s = &adas_hold_slots[i];
      if (s->used && ((int32_t)(now - s->next_us) >= 0)) {
        uint32_t period_us = (uint32_t)s->period_ms * 1000U;
        s->next_us += period_us;
        if ((int32_t)(now - s->next_us) >= 0) {
          s->next_us = now + period_us;  // fell behind (no CAN for a while): no burst
        }
        if (s->hkg_crc && (s->len >= 3U)) {
          s->counter += 1U;
          s->data[2] = s->counter;
          uint16_t crc = adas_hold_checksum(s->addr, s->data, s->len);
          s->data[0] = (uint8_t)(crc & 0xFFU);
          s->data[1] = (uint8_t)(crc >> 8U);
        }
        CANPacket_t pkt;
        pkt.fd = (s->len > 8U) ? 1U : 0U;
        pkt.returned = 0U;
        pkt.rejected = 0U;
        pkt.extended = 0U;
        pkt.addr = s->addr;
        pkt.bus = s->bus;
        pkt.data_len_code = 0U;
        for (uint8_t k = 0U; k < 16U; k++) {
          if (dlc_to_len[k] == s->len) {
            pkt.data_len_code = k;
          }
        }
        (void)memcpy(pkt.data, s->data, s->len);
        can_set_checksum(&pkt);
        can_send(&pkt, s->bus, false);  // through the safety tx hook of the held car mode
        adas_hold_sent += 1U;
      }
    }
  }
}

#endif  // BOARD_ADAS_HOLD_H
