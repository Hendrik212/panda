"""Fork: Ioniq 6 ADAS DRV hold through a comma reboot (board/adas_hold.h), run in libpanda with the real safety.
The standby set is card's own (route 2d2), the safety mode the car's (hyundaiCanfd, param 149, param_sp 2)."""
import ctypes

import pytest

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.structs import car
from panda import DLC_TO_LEN
from panda.tests.libpanda import libpanda_py

lib = libpanda_py.libpanda
HYUNDAI_CANFD = int(car.CarParams.SafetyModel.hyundaiCanfd)
ELM327 = int(car.CarParams.SafetyModel.elm327)

# (bus, addr, period ms, hkg crc, payload) as in /data/adas_early_off on the car, plus pandad's tester present
STANDBY = [
  (1, 0x12a, 10, True, "05100002400008000000000000640000"),
  (1, 0x160, 20, True, "2d84000100000002fffc090000000000"),
  (1, 0x1a0, 20, True, "7bd70000207564000000000200080000fff33f0a320000000000000000000000"),
  (1, 0x1da, 1000, True, "6c80002200410000000000000000000000000000000000000000000000000000"),
  (1, 0x1e0, 50, True, "8e040000000000000000000000000000"),
  (1, 0x1ea, 50, True, "dd22001c0000000000000000000000ff000000000000000000000000000f0f00"),
  (1, 0x200, 50, True, "677600e13a000000"),
  (1, 0x345, 200, True, "afd3001500000000"),
  (1, 0x730, 1000, False, "023e800000000000"),
]


def upload(frames=STANDBY):
  lib.adas_hold_clear()
  for slot, (bus, addr, period, crc, hexdat) in enumerate(frames):
    dat = bytes.fromhex(hexdat)
    assert lib.adas_hold_set_header((slot << 11) | addr, (bus << 14) | (int(crc) << 13) | len(dat))
    assert lib.adas_hold_set_period(slot, period)
    for off in range(0, len(dat), 2):
      assert lib.adas_hold_set_data((slot << 8) | off, dat[off] | (dat[off + 1] << 8))


def status():
  buf = (ctypes.c_uint8 * 4)()
  assert lib.adas_hold_status(buf) == 4
  return list(buf)


def drain(q):
  out = []
  pkt = libpanda_py.CANPacket()
  while lib.can_pop(q, pkt):
    out.append((pkt.addr, pkt.bus, bytes(pkt.data[:DLC_TO_LEN[pkt.data_len_code]]), pkt.rejected))
  return out


def car_mode(model=HYUNDAI_CANFD, param=149):
  lib.safety_param_sp(2)
  assert lib.set_safety_hooks(model, param) == 0


@pytest.fixture(autouse=True)
def clean():
  lib.comms_can_reset()
  lib.adas_hold_clear()
  set_time(0)
  drain(lib.tx2_q)
  drain(lib.rx_q)
  yield
  lib.adas_hold_clear()


clock = [0]


def set_time(us):
  clock[0] = us
  lib.adas_hold_test_set_time(us & 0xFFFFFFFF)


def run(seconds, step_us=1000, host=False):
  """service from 'CAN rx' every step, as the busy ECAN does on the car; host=True: card sends 0x1a0 every 20 ms"""
  for _ in range(int(seconds * 1e6 / step_us)):
    set_time(clock[0] + step_us)
    if host and clock[0] % 20000 < step_us:
      lib.comms_can_write(*host_frame())
    lib.adas_hold_service()


def host_frame():
  pkt = libpanda_py.make_CANPacket(0x1a0, 1, bytes.fromhex(STANDBY[2][4]))
  raw = bytes(pkt)[:6 + 32]
  return raw, len(raw)


def armed():
  car_mode()
  upload()
  assert lib.adas_hold_arm(90)
  set_time(0)
  lib.adas_hold_tick(True, True)  # ignition on, car mode
  run(0.1, host=True)             # card sending
  drain(lib.tx2_q)


def start():
  armed()
  run(0.6)  # card stops: the hold takes over after 0.5 s
  assert status()[0] == 1
  drain(lib.tx2_q)


def test_takes_over_only_after_the_host_stops():
  armed()
  run(2.0, host=True)
  assert status()[0] == 0
  assert {f[0] for f in drain(lib.tx2_q)} == {0x1a0}  # only the host's own frames
  run(0.45)
  assert status()[0] == 0  # a short stall: nothing injected
  assert drain(lib.tx2_q) == []
  run(0.1)
  assert status()[0] == 1
  run(0.5)
  assert {f[0] for f in drain(lib.tx2_q)} == {a for _, a, *_ in STANDBY}
  run(0.02, host=True)  # card is back: the hold steps back at once
  assert status()[0] == 0
  drain(lib.tx2_q)
  run(0.1, host=True)
  assert {f[0] for f in drain(lib.tx2_q)} == {0x1a0}
  assert status()[1] == 90  # still armed for the next time


def test_frames_rates_counter_crc_and_safety():
  armed()
  run(0.501)  # takes over
  assert status()[0] == 1
  run(1.0)
  sent = drain(lib.tx2_q)
  assert drain(lib.rx_q) == []  # nothing rejected by the hyundaiCanfd tx hook
  by_addr = {}
  for addr, bus, dat, rejected in sent:
    assert bus == 1 and not rejected
    by_addr.setdefault(addr, []).append(dat)
  expected = {addr: 1000 // period for _, addr, period, _, _ in STANDBY}
  for addr, n in expected.items():
    assert abs(len(by_addr[addr]) - n) <= 1, (hex(addr), len(by_addr[addr]), n)
  for _, addr, _, crc, hexdat in STANDBY:
    ref = bytes.fromhex(hexdat)
    frames = by_addr[addr]
    if not crc:
      assert all(d == ref for d in frames)  # tester present as uploaded
      continue
    for i, d in enumerate(frames):
      assert d[2] == (frames[0][2] + i) & 0xFF  # one up per frame
      assert d[3:] == ref[3:]  # standby content unchanged
      assert hkg_can_fd_checksum(addr, None, bytearray(d)) == d[0] | (d[1] << 8), hex(addr)


def test_no_burst_after_a_quiet_bus():
  start()
  run(0.1)
  drain(lib.tx2_q)
  set_time(clock[0] + 2_000_000)  # no CAN rx for 2 s
  run(0.001)
  burst = drain(lib.tx2_q)
  assert len(burst) <= len(STANDBY)  # at most one of each


@pytest.mark.parametrize("arm,started,car", [(False, True, True), (True, False, True), (True, True, False)])
def test_only_armed_with_ignition_in_car_mode(arm, started, car):
  car_mode()
  upload()
  if arm:
    assert lib.adas_hold_arm(90)
  set_time(0)
  lib.adas_hold_tick(True, car)
  lib.adas_hold_tick(started, car)
  run(0.1, host=True)
  drain(lib.tx2_q)
  run(1.0)
  assert status()[0] == 0
  assert drain(lib.tx2_q) == []
  assert lib.adas_hold_keep(started, car) == (arm and started and car)  # heartbeat loss: SILENT unless armed


def test_never_before_the_host_sent_anything():
  car_mode()
  upload()
  assert lib.adas_hold_arm(90)
  lib.adas_hold_tick(True, True)
  run(1.0)
  assert status()[0] == 0


def test_ends_after_armed_time_and_with_ignition():
  start()
  for _ in range(89):
    lib.adas_hold_tick(True, True)
  assert status()[0] == 1 and status()[2] == 89
  lib.adas_hold_tick(True, True)
  assert status()[:2] == [0, 0]  # expired and disarmed
  run(1.0)
  assert drain(lib.tx2_q) == []
  assert not lib.adas_hold_keep(True, True)

  start()
  lib.adas_hold_tick(False, True)  # ignition off
  assert status()[:2] == [0, 0]
  assert not lib.adas_hold_keep(True, True)  # disarmed: the next loss goes SILENT


def test_car_mode_lost_stops_it():
  start()
  lib.adas_hold_tick(True, False)
  assert status()[0] == 0


def test_host_clear_stops_it():
  start()
  run(0.1)
  lib.adas_hold_clear()
  drain(lib.tx2_q)
  run(0.1)
  assert drain(lib.tx2_q) == []


def test_uploads_refused_while_holding_and_bad_input():
  start()
  assert not lib.adas_hold_set_header((0 << 11) | 0x1a0, (1 << 14) | 8)
  assert not lib.adas_hold_set_period(0, 20)
  assert not lib.adas_hold_set_data(0, 0)
  assert not lib.adas_hold_arm(90)
  lib.adas_hold_clear()
  assert not lib.adas_hold_set_header((12 << 11) | 0x1a0, (1 << 14) | 8)  # slot
  assert not lib.adas_hold_set_header(0x1a0, (3 << 14) | 8)  # bus
  assert not lib.adas_hold_set_header(0x1a0, (1 << 14) | 9)  # not a CAN-FD length
  assert lib.adas_hold_set_header(0x1a0, (1 << 14) | 8)
  assert not lib.adas_hold_arm(90)  # no period yet
  assert not lib.adas_hold_set_period(0, 5)  # faster than 100 Hz
  assert lib.adas_hold_set_period(0, 20)
  assert not lib.adas_hold_set_data(7, 0)  # past the end of 8 bytes
  assert not lib.adas_hold_arm(121)
  assert not lib.adas_hold_arm(0)
  assert lib.adas_hold_arm(90)


def test_safety_mode_change_blocks_it():
  """if anything puts the panda in another mode (e.g. ELM327), the tx hook drops the frames: fail-safe direction"""
  start()
  assert lib.set_safety_hooks(ELM327, 1) == 0
  drain(lib.rx_q)
  run(1.1)
  sent = drain(lib.tx2_q)
  assert sent and all(addr == 0x730 for addr, *_ in sent)  # ELM327 passes only the diagnostic frame
  rejected = drain(lib.rx_q)
  assert rejected and all(r[3] for r in rejected)
