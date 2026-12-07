#include "config.h"
#include "can.h"

bool can_init(uint8_t can_number) { return true; }
void process_can(uint8_t can_number) { }
//int safety_tx_hook(CANPacket_t *to_send) { return 1; }

typedef struct harness_configuration harness_configuration;
void can_tx_comms_resume_usb(void) { };
void can_tx_comms_resume_spi(void) { };
void fault_safe_state(void) { }
void mpu_safety_open(void) { }
void mpu_safety_close(void) { }

#include "health.h"
#include "sys/faults.h"
#include "libc.h"
#include "boards/board_declarations.h"
#include "opendbc/safety/safety.h"
#include "main_definitions.h"
#include "drivers/can_common.h"

can_ring *rx_q = &can_rx_q;
can_ring *tx1_q = &can_tx1_q;
can_ring *tx2_q = &can_tx2_q;
can_ring *tx3_q = &can_tx3_q;

// fork: Ioniq 6 ADAS DRV hold (board/adas_hold.h), before can_comms.h which reports host frames to it
#include "adas_hold.h"

#include "comms_definitions.h"
#include "can_comms.h"
void adas_hold_test_set_time(uint32_t us) { MICROSECOND_TIMER->CNT = us; }
