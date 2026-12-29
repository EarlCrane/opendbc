import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car.rivian.riviancan import create_adas_status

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

  def test_cancel_wins_over_block(self):
    out = decode(create_adas_status(self.packer, adas_status(VDM_UserAdasRequest=3), 1, block_engage=True))
    self.assertEqual(out["VDM_UserAdasRequest"], 1)


if __name__ == "__main__":
  unittest.main()
