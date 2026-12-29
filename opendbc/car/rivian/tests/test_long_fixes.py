import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.rivian.interface import CarInterface
from opendbc.car.rivian.values import CAR
from opendbc.car.rivian.riviancan import create_adas_status, create_longitudinal

DBC = "rivian_primary_actuator"
ADAS_FIELDS = ("VDM_AdasStatus_Counter", "VDM_AdasDecelLimit", "VDM_AdasDriverAccelPriorityStatus", "VDM_AdasFaultStatus",
               "VDM_AdasAccelLimit", "VDM_AdasDriverModeStatus", "VDM_AdasUnkown1", "VDM_AdasInterfaceStatus",
               "VDM_AdasVehicleHoldStatus", "VDM_UserAdasRequest")


def adas_status(**overrides):
  return {f: 0 for f in ADAS_FIELDS} | overrides


def decode(msg):
  parser = CANParser(DBC, [("VDM_AdasSts", float("nan"))], 2)
  parser.update([(0, [msg])])
  return parser.vl["VDM_AdasSts"]


class TestAdasStatusSpoof(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC)

  def test_cancel_spoofs_driver_cancel_press(self):
    # "available" first, the ACM only accepts "unavailable" after seeing it
    out = decode(create_adas_status(self.packer, adas_status(VDM_UserAdasRequest=0), 1))
    self.assertEqual(out["VDM_AdasInterfaceStatus"], 1)
    self.assertEqual(out["VDM_UserAdasRequest"], 1)  # UP_1: cancel

    out = decode(create_adas_status(self.packer, adas_status(VDM_UserAdasRequest=0), 0))
    self.assertEqual(out["VDM_AdasInterfaceStatus"], 0)
    self.assertEqual(out["VDM_UserAdasRequest"], 0)

  def test_passthrough_without_cancel(self):
    for req in range(5):
      out = decode(create_adas_status(self.packer, adas_status(VDM_UserAdasRequest=req, VDM_AdasInterfaceStatus=1), None))
      self.assertEqual(out["VDM_UserAdasRequest"], req)
      self.assertEqual(out["VDM_AdasInterfaceStatus"], 1)

  def test_block_engage_only_passes_idle_and_cancel(self):
    for req in range(5):
      out = decode(create_adas_status(self.packer, adas_status(VDM_UserAdasRequest=req), None, block_engage=True))
      self.assertEqual(out["VDM_UserAdasRequest"], req if req in (0, 1) else 0, req)
      out = decode(create_adas_status(self.packer, adas_status(VDM_UserAdasRequest=req), None, block_engage=False))
      self.assertEqual(out["VDM_UserAdasRequest"], req)

  def test_driver_override_sets_mode_status(self):
    out = decode(create_adas_status(self.packer, adas_status(VDM_AdasDriverModeStatus=2), None, driver_override=0))
    self.assertEqual(out["VDM_AdasDriverModeStatus"], 0)
    out = decode(create_adas_status(self.packer, adas_status(VDM_AdasDriverModeStatus=2), None))
    self.assertEqual(out["VDM_AdasDriverModeStatus"], 2)

  def test_cancel_wins_over_block(self):
    out = decode(create_adas_status(self.packer, adas_status(VDM_UserAdasRequest=3), 1, block_engage=True))
    self.assertEqual(out["VDM_UserAdasRequest"], 1)


class TestLongitudinalCounter(unittest.TestCase):
  def test_counter_wraps_at_15(self):
    packer = CANPacker(DBC)
    parser = CANParser(DBC, [("ACM_longitudinalRequest", float("nan"))], 0)
    seen = []
    for counter in range(40):
      parser.update([(0, [create_longitudinal(packer, counter, 0.5, True)])])
      seen.append(int(parser.vl["ACM_longitudinalRequest"]["ACM_longitudinalRequest_Counter"]))
    self.assertEqual(seen, [c % 15 for c in range(40)])


def long_controller():
  fp = {i: {} for i in range(8)}
  fp[0][0x321] = 7
  CP = CarInterface.get_params(CAR.RIVIAN_R1, fp, [], alpha_long=True, is_release=False, docs=False)
  CP.carVin = "7FCTGAAL0RN000000"
  return CarInterface(CP).CC


def long_msg(cc, rejected=None, enabled=True, acm_cruise=True, accel=0.0):
  CC = structs.CarControl()
  CC.enabled = CC.latActive = enabled
  CC.actuators.accel = accel
  out = structs.CarState()
  out.cruiseState.enabled = acm_cruise
  cs = SimpleNamespace(out=out, vdm_adas_status=[],
                       sccm_wheel_touch={f: 0 for f in ("SCCM_WheelTouch_Counter", "SCCM_WheelTouch_HandsOn", "SCCM_WheelTouch_Calibration",
                                                         "SCCM_WheelTouch_CapacitiveValue", "SCCM_WheelTouch_ResistiveValue")},
                       hands_on_level=0, eac_status=1, eac_error_code=0,
                       acm_lka_hba_cmd={s: 0 for s in ("ACM_hbaSysState", "ACM_hbaLamp", "ACM_hbaOnOffState", "ACM_slifOnOffState")},
                       long_cmd_rejected_updated=rejected is not None, long_cmd_rejected_counter=rejected or 0)
  _, sends = cc.update(CC.as_reader(), cs, 0)
  parser = CANParser(DBC, [("ACM_longitudinalRequest", float("nan"))], 0)
  parser.update([(0, [m for m in sends if m[0] == 0x160])])
  return parser.vl["ACM_longitudinalRequest"]


def long_counter_sent(cc, rejected=None):
  return int(long_msg(cc, rejected)["ACM_longitudinalRequest_Counter"])


def long_accel_sent(cc, **kw):
  return round(long_msg(cc, **kw)["ACM_AccelerationRequest"], 2)


class TestRejectedFrameResend(unittest.TestCase):
  def test_counter_advances_normally(self):
    cc = long_controller()
    self.assertEqual([long_counter_sent(cc) for _ in range(4)], [1, 2, 3, 4])

  def test_no_accel_before_acm_reports_cruise_enabled(self):
    cc = long_controller()
    self.assertEqual(long_accel_sent(cc, enabled=True, acm_cruise=False), 0.0)
    self.assertEqual(long_accel_sent(cc, enabled=True, acm_cruise=True, accel=1.0), 1.0)

  def test_rejected_frame_counter_is_resent(self):
    cc = long_controller()
    sent = [long_counter_sent(cc) for _ in range(3)]
    # panda rejected the frame we just sent, so the ACM never saw that counter: send it again
    self.assertEqual(long_counter_sent(cc, rejected=sent[-1]), sent[-1])
    # a rejection of an older frame does not hold the counter back
    self.assertEqual(long_counter_sent(cc, rejected=(sent[-1] + 5) % 15), sent[-1] + 1)

  def test_counter_wraps_across_resend(self):
    cc = long_controller()
    last = [long_counter_sent(cc) for _ in range(14)][-1]
    self.assertEqual(last, 14)
    self.assertEqual(long_counter_sent(cc), 0)
    self.assertEqual(long_counter_sent(cc, rejected=0), 0)


if __name__ == "__main__":
  unittest.main()
