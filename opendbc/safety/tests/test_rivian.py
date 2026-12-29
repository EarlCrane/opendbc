#!/usr/bin/env python3
import unittest
import numpy as np

from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import away_round, round_speed
from opendbc.car.rivian.ext_controller import get_safety_CP
from opendbc.car.rivian.values import CarControllerParams, RivianSafetyFlags


class TestRivianSafetyBase(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest, common.LongitudinalAccelSafetyTest,
                           common.VehicleSpeedSafetyTest):

  DBC = "rivian_primary_actuator"
  SAFETY_MODEL = CarParams.SafetyModel.rivian

  TX_MSGS = [[0x120, 0], [0x321, 2], [0x162, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x120,), 2: (0x321, 0x162)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321, 0x162], 2: [0x120]}

  MAX_TORQUE_LOOKUP = [9, 17], [350, 250]
  DYNAMIC_MAX_TORQUE = True
  MAX_RATE_UP = 3
  MAX_RATE_DOWN = 5

  MAX_RT_DELTA = 125

  DRIVER_TORQUE_ALLOWANCE = 100
  DRIVER_TORQUE_FACTOR = 2

  cnt_speed = 0
  cnt_speed_2 = 0
  cnt_torque = 0
  cnt_brake = 0
  cnt_pcm = 0

  RX_QUALITY_FLAGS = {
    "ESP_Status": {"ESP_Vehicle_Speed_Q": (1,)},
    "VDM_PropStatus": {"VDM_VehicleSpeedQ": (1,)},
    "iBESP2": {"iBESP2_BrakePedalApplied_Q": (1,)},
  }

  def _torque_driver_msg(self, torque):
    values = {"EPAS_TorsionBarTorque": torque / 100.0, "EPAS_SystemStatus_Counter": self.cnt_torque % 15}
    self.__class__.cnt_torque += 1
    return self.packer.make_can_msg_safety("EPAS_SystemStatus", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"ACM_lkaStrToqReq": torque, "ACM_lkaActToi": steer_req}
    return self.packer.make_can_msg_safety("ACM_lkaHbaCmd", 0, values)

  def _speed_msg(self, speed):
    values = {"ESP_Vehicle_Speed": speed * 3.6, "ESP_Status_Counter": self.cnt_speed % 15, "ESP_Vehicle_Speed_Q": 1}
    self.__class__.cnt_speed += 1
    return self.packer.make_can_msg_safety("ESP_Status", 0, values)

  def _speed_msg_2(self, speed):
    # Rivian has a dynamic max torque limit based on speed, so it checks two sources
    return self._user_gas_msg(0, speed)

  def _user_brake_msg(self, brake):
    values = {"iBESP2_BrakePedalApplied": brake, "iBESP2_BrakePedalApplied_Q": 1,
              "iBESP2_AliveCounter": self.cnt_brake % 15}
    self.__class__.cnt_brake += 1
    return self.packer.make_can_msg_safety("iBESP2", 0, values)

  def _user_gas_msg(self, gas, speed=0):
    values = {"VDM_AcceleratorPedalPosition": gas, "VDM_VehicleSpeed": speed * 3.6,
              "VDM_PropStatus_Counter": self.cnt_speed_2 % 15, "VDM_VehicleSpeedQ": 1}
    self.__class__.cnt_speed_2 += 1
    return self.packer.make_can_msg_safety("VDM_PropStatus", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"ACM_FeatureStatus": enable, "ACM_Unkown1": 1, "ACM_Status_Counter": self.cnt_pcm % 15}
    self.__class__.cnt_pcm += 1
    return self.packer.make_can_msg_safety("ACM_Status", 2, values)

  def _accel_msg(self, accel: float):
    values = {"ACM_AccelerationRequest": accel}
    return self.packer.make_can_msg_safety("ACM_longitudinalRequest", 0, values)

  def test_wheel_touch(self):
    # For hiding hold wheel alert on engage
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      values = {
        "SCCM_WheelTouch_HandsOn": 1 if controls_allowed else 0,
        "SCCM_WheelTouch_CapacitiveValue": 100 if controls_allowed else 0,
        "SCCM_WheelTouch_Calibration": 100,
      }
      self.assertTrue(self._tx(self.packer.make_can_msg_safety("SCCM_WheelTouch", 2, values)))


class TestRivianStockSafety(TestRivianSafetyBase):

  LONGITUDINAL = False

  def test_adas_status(self):
    # For canceling stock ACC
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for interface_status in range(4):
        values = {"VDM_AdasInterfaceStatus": interface_status}
        self.assertTrue(self._tx(self.packer.make_can_msg_safety("VDM_AdasSts", 2, values)))


class TestRivianLongitudinalSafety(TestRivianSafetyBase):

  SAFETY_PARAM = RivianSafetyFlags.LONG_CONTROL

  TX_MSGS = [[0x120, 0], [0x321, 2], [0x160, 0], [0x162, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x120, 0x160), 2: (0x321, 0x162)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321, 0x162], 2: [0x120, 0x160]}


def round_angle(apply_angle, can_offset=0):
  apply_angle_can = (apply_angle + 1638.4) / 0.1 + can_offset
  # 0.49999_ == 0.5
  rnd_offset = 1e-5 if apply_angle >= 0 else -1e-5
  return away_round(apply_angle_can + rnd_offset) * 0.1 - 1638.4


class TestRivianAngleSafety(TestRivianSafetyBase, common.AngleSteeringSafetyTest):
  """xnor extreme angle harness: ACM_SteeringControl angle requests with a cooperative torque override on ACM_lkaHbaCmd."""

  LONGITUDINAL = False
  SAFETY_PARAM = RivianSafetyFlags.ANGLE_CONTROL

  TX_MSGS = [[0x100, 0], [0x110, 0], [0x120, 0], [0x321, 2], [0x162, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x100, 0x110, 0x120), 2: (0x321, 0x162)}
  FWD_BLACKLISTED_ADDRS = {0: [0x321, 0x162], 2: [0x100, 0x110, 0x120]}

  STEER_ANGLE_MAX = 500  # deg
  DEG_TO_CAN = 10
  LATERAL_FREQUENCY = 100  # Hz

  cnt_angle_cmd = 0

  def setUp(self):
    super().setUp()
    self.VM = VehicleModel(get_safety_CP())

  def _get_steer_cmd_angle_max(self, speed):
    return get_max_angle_vm(max(speed, 1), self.VM, CarControllerParams)

  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True):
    values = {"ACM_SteeringAngleRequest": angle, "ACM_EacEnabled": int(enabled)}
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("ACM_SteeringControl", 0, values)

  def _angle_meas_msg(self, angle: float):
    values = {"EPAS_InternalSas": angle}
    return self.packer.make_can_msg_safety("EPAS_AdasStatus", 0, values)

  # Like Tesla, the angle limits are lateral accel and jerk from a vehicle model, tested below
  def test_angle_cmd_when_enabled(self):
    pass

  def test_lateral_accel_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = max(speed, 1)
      # match ESP_Vehicle_Speed rounding on CAN
      speed = round_speed(away_round(speed / 0.01 * 3.6) * 0.01 / 3.6)
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed

        # at limit
        max_angle = round_angle(get_max_angle_vm(speed, self.VM, CarControllerParams), 0) * sign
        max_angle = np.clip(max_angle, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX)
        self.safety.set_desired_angle_last(round(max_angle * self.DEG_TO_CAN))
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle, True)))

        # 2 CAN units above limit (1 unit is within the rounding tolerance of the safety)
        max_angle_raw = round_angle(get_max_angle_vm(speed, self.VM, CarControllerParams), 2) * sign
        max_angle = np.clip(max_angle_raw, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX)
        self._tx(self._angle_cmd_msg(max_angle, True))

        # at low speeds max angle is above the EPAS limit, so adding units has no effect
        should_tx = abs(max_angle_raw) >= self.STEER_ANGLE_MAX
        self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(max_angle, True)))

  def test_lateral_jerk_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = max(speed, 1)
      speed = round_speed(away_round(speed / 0.01 * 3.6) * 0.01 / 3.6)
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed
        self._tx(self._angle_cmd_msg(0, True))

        # Stay within limits, up
        max_angle_delta = round_angle(get_max_angle_delta_vm(speed, self.VM, CarControllerParams), 0) * sign
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))
        # Don't change
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))
        # Down
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

        # Inject too high rate (2 CAN units above the limit), up
        max_angle_delta = round_angle(get_max_angle_delta_vm(speed, self.VM, CarControllerParams), 2) * sign
        self.assertFalse(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # violation resets the reference to the measured angle, 0
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  def test_angle_cmd_requires_controls_allowed(self):
    self._reset_speed_measurement(10)
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._angle_cmd_msg(1, True)))
    # an inactive request must track the measured angle
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
    self._reset_angle_measurement(20)
    self.assertFalse(self._tx(self._angle_cmd_msg(0, False)))

  def test_torque_steer_req_cut_tolerance(self):
    # EPAS ToiFlt avoidance blip at high angle: with torque on the bus the request bit may drop for 2 frames after 89 valid
    # frames and 810 ms, never longer. (The car controller zeroes torque during the blip, this covers the margin.)
    def tx(frame, steer_req):
      self.safety.set_timer(frame * 10000)  # 100 Hz
      return self._tx(self._torque_cmd_msg(1, steer_req=steer_req))

    self.safety.set_controls_allowed(True)
    self._set_prev_torque(1)
    frame = 100
    for _ in range(89):
      frame += 1
      self.assertTrue(tx(frame, 1))
    # two cut frames are tolerated, the third is a violation
    self.assertTrue(tx(frame + 1, 0))
    self.assertTrue(tx(frame + 2, 0))
    self.assertFalse(tx(frame + 3, 0))

    # cutting again before 89 new valid frames is a violation
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(1)
    frame += 10
    for _ in range(10):
      frame += 1
      self.assertTrue(tx(frame, 1))
    self.assertFalse(tx(frame + 1, 0))


class TestRivianIgnition(common.CanIgnitionSafetyTest):
  DBC = "rivian_primary_actuator"
  IGNITION_VALUES = range(4)
  IGNITION_ON_VALUES = {1}  # VDM_EpasPowerMode_Drive_On
  IGNITION_COUNTER_MOD = 15

  def _ignition_msg(self, value, counter=None, bus=0):
    return self.packer.make_can_msg_safety("VDM_OutputSignals", bus,
                                           {"VDM_OutputSigs_Counter": counter, "VDM_EpasPowerMode": value})


if __name__ == "__main__":
  unittest.main()
