import math
import random
import unittest
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.rivian.ext_controller import (ExternalController, HANDS_OFF_EXIT_FRAMES, MIN_TORQUE_FRAMES, TOI_MAX_ANGLE_DEG,
                                               TOI_MAX_ANGLE_FRAMES, apply_angle_limits)
from opendbc.car.rivian.interface import CarInterface
from opendbc.car.rivian.values import CAR, CarControllerParams, RivianFlags, RivianSafetyFlags, R1S_WHEELBASE, R1T_WHEELBASE, \
                                      set_model_line_specs

ANGLE_HARNESS_ADDR = 0x1310
R1T_VIN = "7FCTGAAL0RN000000"
R1S_VIN = "7PDSGAAL0RN000000"


def fingerprint(angle_harness: bool, gen2: bool = False):
  fp = {i: {} for i in range(8)}
  if not gen2:
    fp[0][0x321] = 7  # SCCM_WheelTouch
  if angle_harness:
    fp[1][ANGLE_HARNESS_ADDR] = 8
  return fp


def get_params(angle_harness: bool, **kwargs):
  return CarInterface.get_params(CAR.RIVIAN_R1, fingerprint(angle_harness, **kwargs), [], alpha_long=False, is_release=False, docs=False)


def make_cs(v_ego=20.0, angle=0.0, torque=0.0, pressed=False, eac_status=2, hands_on_level=0, rate=0.0):
  out = structs.CarState()
  out.vEgoRaw = out.vEgo = v_ego
  out.steeringAngleDeg = angle
  out.steeringTorque = torque
  out.steeringPressed = pressed
  out.steeringRateDeg = rate
  return SimpleNamespace(out=out, sccm_wheel_touch=None, hands_on_level=hands_on_level, eac_status=eac_status, eac_error_code=0)


def make_actuators(angle, torque=0.0):
  return SimpleNamespace(steeringAngleDeg=angle, torque=torque)


class TestAngleHarnessParams(unittest.TestCase):
  def test_harness_detection(self):
    CP = get_params(angle_harness=True)
    self.assertTrue(CP.flags & RivianFlags.ANGLE_HARNESS)
    self.assertTrue(CP.safetyConfigs[0].safetyParam & RivianSafetyFlags.ANGLE_CONTROL)
    self.assertTrue(CP.steerAtStandstill)
    # torque stays the primary channel, the angle command rides on actuators.steeringAngleDeg
    self.assertEqual(CP.steerControlType, structs.CarParams.SteerControlType.torque)

  def test_stock_harness_unchanged(self):
    CP = get_params(angle_harness=False)
    self.assertFalse(CP.flags & RivianFlags.ANGLE_HARNESS)
    self.assertFalse(CP.safetyConfigs[0].safetyParam & RivianSafetyFlags.ANGLE_CONTROL)
    self.assertFalse(CP.steerAtStandstill)
    self.assertAlmostEqual(CP.steerActuatorDelay, 0.15, places=5)

  def test_model_line_wheelbase(self):
    for vin, wheelbase in ((R1T_VIN, R1T_WHEELBASE), (R1S_VIN, R1S_WHEELBASE), ("0" * 17, R1S_WHEELBASE)):
      CP = get_params(angle_harness=True)
      CP.carVin = vin
      front_ratio = CP.centerToFront / CP.wheelbase
      set_model_line_specs(CP)
      set_model_line_specs(CP)  # idempotent
      self.assertAlmostEqual(CP.wheelbase, wheelbase, places=4, msg=vin)
      self.assertAlmostEqual(CP.centerToFront / CP.wheelbase, front_ratio, places=4)

  def test_model_line_wheelbase_stock_untouched(self):
    CP = get_params(angle_harness=False)
    CP.carVin = R1T_VIN
    set_model_line_specs(CP)
    self.assertAlmostEqual(CP.wheelbase, R1S_WHEELBASE, places=4)


class TestAngleHarnessCarController(unittest.TestCase):
  def _controller(self, angle_harness):
    CP = get_params(angle_harness)
    CP.carVin = R1T_VIN
    CI = CarInterface(CP)
    return CI.CP, CI.CC

  def _update(self, CI_CC, CP, lat_active, angle=0.0):
    CC = structs.CarControl()
    CC.enabled = CC.latActive = lat_active
    CC.actuators.steeringAngleDeg = angle
    CS = make_cs()
    CS.acm_lka_hba_cmd = {s: 0 for s in ("ACM_hbaSysState", "ACM_hbaLamp", "ACM_hbaOnOffState", "ACM_slifOnOffState")}
    CS.sccm_wheel_touch = {s: 0 for s in ("SCCM_WheelTouch_Counter", "SCCM_WheelTouch_HandsOn", "SCCM_WheelTouch_Calibration",
                                          "SCCM_WheelTouch_CapacitiveValue", "SCCM_WheelTouch_ResistiveValue")}
    CS.vdm_adas_status = []
    # production passes a reader
    return CI_CC.update(CC.as_reader(), CS, 0)

  def test_message_set(self):
    # stock harness: only the torque LKA message (plus wheel touch every 5th frame)
    CP, cc = self._controller(angle_harness=False)
    _, sends = self._update(cc, CP, True)
    self.assertEqual({s[0] for s in sends}, {0x120, 0x321})

    # angle harness additionally sends ACM_SteeringControl and ACM_Status
    CP, cc = self._controller(angle_harness=True)
    _, sends = self._update(cc, CP, True)
    self.assertEqual({s[0] for s in sends}, {0x120, 0x110, 0x100, 0x321})


class TestExternalController(unittest.TestCase):
  def setUp(self):
    self.erc = ExternalController()

  def step(self, desired, **kwargs):
    lat_active = kwargs.pop("lat_active", True)
    cs = make_cs(**kwargs)
    self.erc.update(cs, lat_active, make_actuators(desired))
    return cs

  def test_angle_mode_when_hands_off(self):
    # EPAS reports available (1) when we engage, and active (2) once it follows the request
    self.step(5.0, eac_status=1)
    for _ in range(20):
      self.step(5.0, angle=self.erc.apply_angle_last, eac_status=2)
    self.assertTrue(self.erc.angle_active)
    self.assertFalse(self.erc.torque_active)
    self.assertEqual(self.erc.apply_torque_last, 0)
    self.assertGreater(self.erc.apply_angle_last, 0)

  def test_tracks_wheel_when_inactive(self):
    self.step(10.0, angle=3.0, lat_active=False)
    self.assertFalse(self.erc.angle_active)
    self.assertAlmostEqual(self.erc.apply_angle_last, 3.0)

  def test_driver_override_falls_back_to_torque_and_hands_back(self):
    angle = 0.0
    self.step(0.0, angle=angle, eac_status=1)
    for _ in range(10):
      self.step(0.0, angle=angle, eac_status=2)

    # driver grabs the wheel hard
    self.step(0.0, angle=angle, torque=6.0, pressed=True, hands_on_level=2, eac_status=1)
    self.assertTrue(self.erc.torque_active)
    self.assertFalse(self.erc.angle_active)

    # hands off: must stay in torque for the minimum frames and the hands-off time before handing back
    frames = 0
    while self.erc.torque_active and frames < 1000:
      self.step(0.0, angle=angle, torque=0.0, pressed=False, hands_on_level=0, eac_status=1)
      frames += 1
    self.assertFalse(self.erc.torque_active, "never handed back to angle")
    self.assertGreaterEqual(frames, max(MIN_TORQUE_FRAMES, HANDS_OFF_EXIT_FRAMES))

  def test_no_handoff_mid_turn(self):
    # wheel is turned beyond the handoff window, openpilot must keep the cooperative torque channel
    angle = 40.0
    self.step(angle, angle=angle, torque=6.0, pressed=True, hands_on_level=2, eac_status=1)
    self.assertTrue(self.erc.torque_active)
    for _ in range(500):
      self.step(angle, angle=angle, torque=0.0, pressed=False, hands_on_level=0, eac_status=1)
    self.assertTrue(self.erc.torque_active)

  def test_eac_dead_falls_back_to_torque(self):
    # we think we steer on angle but EPAS reports EAC not active for too long
    for _ in range(40):
      self.step(0.0, eac_status=1)
    self.assertTrue(self.erc.torque_active)

  def test_toi_blip_at_high_angle(self):
    self.step(TOI_MAX_ANGLE_DEG + 5, angle=TOI_MAX_ANGLE_DEG + 10, torque=6.0, pressed=True, hands_on_level=2, eac_status=1)
    self.assertTrue(self.erc.torque_active)
    act_toi_cmds = []
    for _ in range(TOI_MAX_ANGLE_FRAMES + 5):
      self.step(TOI_MAX_ANGLE_DEG + 5, angle=TOI_MAX_ANGLE_DEG + 10, torque=6.0, pressed=True, hands_on_level=2, eac_status=1)
      act_toi_cmds.append(self.erc.toi_act_cmd)
    self.assertFalse(all(act_toi_cmds[1:]), "ACM_lkaActToi was never released")
    # released for a short blip only
    self.assertLessEqual(act_toi_cmds.count(False), 4)

  def test_output_always_within_panda_limits(self):
    """Whatever openpilot asks for, the angle sent must satisfy the same lateral accel and jerk limits panda enforces."""
    rng = random.Random(1234)
    VM = self.erc.VM_safety
    checked = 0
    for v_ego in (0.0, 1.0, 3.0, 8.0, 15.0, 25.0, 35.0):
      self.erc = ExternalController()
      angle = 0.0
      # EPAS reports "available" when we engage and "active" once it follows our request
      self.step(0.0, v_ego=v_ego, angle=angle, eac_status=1)
      for i in range(1500):
        desired = rng.choice([0.0, 400.0, -400.0, rng.uniform(-60, 60), rng.uniform(-500, 500)])
        last = self.erc.apply_angle_last
        self.step(desired, v_ego=v_ego, angle=angle, eac_status=2)
        sent = self.erc.apply_angle_last
        self.assertTrue(self.erc.angle_active, f"left angle mode without a driver or EPAS fault v={v_ego} i={i}")
        # panda fudges the speed down by 1 m/s, so use that as the reference (more permissive than ours)
        v_panda = max(v_ego - 1.0, 1.0)
        self.assertLessEqual(abs(sent - last), get_max_angle_delta_vm(v_panda, VM, CarControllerParams) + 0.11, f"jerk v={v_ego} i={i}")
        self.assertLessEqual(abs(sent), get_max_angle_vm(v_panda, VM, CarControllerParams) + 0.11, f"lat accel v={v_ego} i={i}")
        self.assertLessEqual(abs(sent), CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX)
        angle = sent  # assume EPAS tracks the request
        checked += 1
    self.assertEqual(checked, 7 * 1500)

  def test_angle_limits_order(self):
    VM = self.erc.VM_safety
    # an envelope that shrank (speed up) must be followed at the jerk limit, not jumped to
    last = 400.0  # deg, inside the 500 deg EPAS range
    out = apply_angle_limits(last, last, 30.0, last, True, VM)
    step = get_max_angle_delta_vm(30.0, VM, CarControllerParams)
    self.assertLessEqual(abs(out - last), min(step, CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE) + 1e-6)
    self.assertTrue(math.isfinite(out))


if __name__ == "__main__":
  unittest.main()
