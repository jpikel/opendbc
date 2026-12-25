#!/usr/bin/env python3
import unittest
from collections.abc import Callable

from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.gm.values import CAR, GMSafetyFlags
from opendbc.car.structs import CarControl, CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py


class Buttons:
  UNPRESS = 1
  RES_ACCEL = 2
  DECEL_SET = 3
  CANCEL = 6


class GmLongitudinalBase(common.CarSafetyTest, common.LongitudinalGasBrakeSafetyTest):

  RELAY_MALFUNCTION_ADDRS = {0: (0x180, 0x2CB), 2: (0x184,)}  # ASCMLKASteeringCmd, ASCMGasRegenCmd, PSCMStatus

  MAX_POSSIBLE_BRAKE = 2 ** 12
  MAX_BRAKE = 400

  MAX_POSSIBLE_GAS = 4000  # reasonably excessive limits, not signal max
  MIN_POSSIBLE_GAS = -4000

  PCM_CRUISE = False  # openpilot can control the PCM state if longitudinal

  BRAKE_BUS: int
  packer_chassis: CANPackerSafety
  _button_msg: Callable[..., libsafety_py.CANPacket]

  def _send_brake_msg(self, brake):
    values = {"FrictionBrakeCmd": -brake}
    return self.packer_chassis.make_can_msg_safety("EBCMFrictionBrakeCmd", self.BRAKE_BUS, values)

  def _send_gas_msg(self, gas):
    values = {"GasRegenCmd": gas}
    return self.packer.make_can_msg_safety("ASCMGasRegenCmd", 0, values)

  def test_gas_apply(self):
    # apply bit is only allowed with controls allowed
    values = {"GasRegenCmd": self.INACTIVE_GAS, "GasRegenCmdActive": 1}
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("ASCMGasRegenCmd", 0, values)))

  # override these tests from CarSafetyTest, GM longitudinal uses button enable
  def test_disable_control_allowed_from_cruise(self):
    pass

  def test_enable_control_allowed_from_cruise(self):
    pass

  def test_cruise_engaged_prev(self):
    pass

  def test_set_resume_buttons(self):
    """
      SET and RESUME enter controls allowed on their falling and rising edges, respectively.
    """
    for btn_prev in range(8):
      for btn_cur in range(8):
        with self.subTest(btn_prev=btn_prev, btn_cur=btn_cur):
          self._rx(self._button_msg(btn_prev))
          self.safety.set_controls_allowed(0)
          for _ in range(10):
            self._rx(self._button_msg(btn_cur))

          should_enable = btn_cur != Buttons.DECEL_SET and btn_prev == Buttons.DECEL_SET
          should_enable = should_enable or (btn_cur == Buttons.RES_ACCEL and btn_prev != Buttons.RES_ACCEL)
          should_enable = should_enable and btn_cur != Buttons.CANCEL
          self.assertEqual(should_enable, self.safety.get_controls_allowed())

  def test_cancel_button(self):
    self.safety.set_controls_allowed(1)
    self._rx(self._button_msg(Buttons.CANCEL))
    self.assertFalse(self.safety.get_controls_allowed())


class TestGmSafetyBase(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):
  DBC = "gm_global_a_powertrain_generated"
  SAFETY_MODEL = CarParams.SafetyModel.gm

  STANDSTILL_THRESHOLD = 10 * 0.0311
  # Ensures ASCM is off on ASCM cars, and relay is not malfunctioning for camera-ACC cars
  RELAY_MALFUNCTION_ADDRS = {0: (0x180,), 2: (0x184,)}  # ASCMLKASteeringCmd, PSCMStatus
  BUTTONS_BUS = 0  # rx or tx
  BRAKE_BUS = 0  # tx only

  MAX_RATE_UP = 10
  MAX_RATE_DOWN = 15
  MAX_TORQUE_LOOKUP = [0], [325]
  MAX_RT_DELTA = 128
  DRIVER_TORQUE_ALLOWANCE = 65
  DRIVER_TORQUE_FACTOR = 4

  PCM_CRUISE = True  # openpilot is tied to the PCM state if not longitudinal

  EXTRA_SAFETY_PARAM = 0

  def setUp(self):
    super().setUp()
    self.packer_chassis = CANPackerSafety("gm_global_a_chassis")

  def _pcm_status_msg(self, enable):
    if self.PCM_CRUISE:
      values = {"CruiseState": enable}
      return self.packer.make_can_msg_safety("AcceleratorPedal2", 0, values)
    else:
      raise NotImplementedError

  def _speed_msg(self, speed):
    values = {"%sWheelSpd" % s: speed for s in ("RL", "RR")}
    return self.packer.make_can_msg_safety("EBCMWheelSpdRear", 0, values)

  def _user_brake_msg(self, brake):
    # GM safety has a brake threshold of 8
    values = {"BrakePedalPos": 8 if brake else 0}
    return self.packer.make_can_msg_safety("ECMAcceleratorPos", 0, values)

  def _user_gas_msg(self, gas):
    values = {"AcceleratorPedal2": 1 if gas else 0}
    if self.PCM_CRUISE:
      # Fill CruiseState with expected value if the safety mode reads cruise state from gas msg
      values["CruiseState"] = self.safety.get_controls_allowed()
    return self.packer.make_can_msg_safety("AcceleratorPedal2", 0, values)

  def _torque_driver_msg(self, torque):
    # Safety tests assume driver torque is an int, use DBC factor
    values = {"LKADriverAppldTrq": torque * 0.01}
    return self.packer.make_can_msg_safety("PSCMStatus", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKASteeringCmd": torque, "LKASteeringCmdActive": steer_req}
    return self.packer.make_can_msg_safety("ASCMLKASteeringCmd", 0, values)

  def _button_msg(self, buttons):
    values = {"ACCButtons": buttons}
    return self.packer.make_can_msg_safety("ASCMSteeringButton", self.BUTTONS_BUS, values)


class TestGmEVSafetyBase(TestGmSafetyBase):
  EXTRA_SAFETY_PARAM = GMSafetyFlags.EV

  # existence of _user_regen_msg adds regen tests
  def _user_regen_msg(self, regen):
    values = {"RegenPaddle": 2 if regen else 0}
    return self.packer.make_can_msg_safety("EBCMRegenPaddle", 0, values)

  def test_regen_braking_bits(self):
    self._test_signal_bits(self._user_regen_msg, self.safety.get_regen_braking_prev, 0)


class TestGmAscmSafety(GmLongitudinalBase, TestGmSafetyBase):
  TX_MSGS = [[0x180, 0], [0x409, 0], [0x40A, 0], [0x2CB, 0], [0x370, 0],  # pt bus
             [0xA1, 1], [0x306, 1], [0x308, 1], [0x310, 1],  # obs bus
             [0x315, 2]]  # ch bus
  FWD_BLACKLISTED_ADDRS: dict[int, list[int]] = {}
  RELAY_MALFUNCTION_ADDRS = {0: (0x180, 0x2CB)}  # ASCMLKASteeringCmd, ASCMGasRegenCmd
  FWD_BUS_LOOKUP: dict[int, int] = {}
  BRAKE_BUS = 2

  MAX_GAS = 1018
  MIN_GAS = -650  # maximum regen
  INACTIVE_GAS = -650

  @property
  def SAFETY_PARAM(self):
    return self.EXTRA_SAFETY_PARAM


class TestGmAscmEVSafety(TestGmAscmSafety, TestGmEVSafetyBase):
  pass


class TestGmCameraSafetyBase(TestGmSafetyBase):
  def _user_brake_msg(self, brake):
    values = {"BrakePressed": brake}
    return self.packer.make_can_msg_safety("ECMEngineStatus", 0, values)


class TestGmCameraSafety(TestGmCameraSafetyBase):
  TX_MSGS = [[0x180, 0],  # pt bus
             [0x184, 2]]  # camera bus
  FWD_BLACKLISTED_ADDRS = {2: [0x180], 0: [0x184]}  # block LKAS message and PSCMStatus
  BUTTONS_BUS = 2  # tx only

  @property
  def SAFETY_PARAM(self):
    return GMSafetyFlags.HW_CAM | self.EXTRA_SAFETY_PARAM

  def test_rx_buttons_do_not_enable(self):
    self._rx(self.packer.make_can_msg_safety("ASCMSteeringButton", 0, {"ACCButtons": Buttons.RES_ACCEL}))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_buttons(self):
    # Only CANCEL button is allowed while cruise is enabled
    self.safety.set_controls_allowed(0)
    for btn in range(8):
      self.assertFalse(self._tx(self._button_msg(btn)))

    self.safety.set_controls_allowed(1)
    for btn in range(8):
      self.assertFalse(self._tx(self._button_msg(btn)))

    for enabled in (True, False):
      self._rx(self._pcm_status_msg(enabled))
      self.assertEqual(enabled, self._tx(self._button_msg(Buttons.CANCEL)))


class TestGmCameraEVSafety(TestGmCameraSafety, TestGmEVSafetyBase):
  pass


class TestGmCameraLongitudinalSafety(GmLongitudinalBase, TestGmCameraSafetyBase):
  TX_MSGS = [[0x180, 0], [0x315, 0], [0x2CB, 0], [0x370, 0],  # pt bus
             [0x184, 2]]  # camera bus
  FWD_BLACKLISTED_ADDRS = {2: [0x180, 0x2CB, 0x370, 0x315], 0: [0x184]}  # block LKAS, ACC messages and PSCMStatus
  RELAY_MALFUNCTION_ADDRS = {0: (0x180, 0x2CB, 0x370, 0x315), 2: (0x184,)}
  BUTTONS_BUS = 0  # rx only

  MAX_GAS = 1346
  MIN_GAS = -540  # maximum regen
  INACTIVE_GAS = -500

  @property
  def SAFETY_PARAM(self):
    return GMSafetyFlags.HW_CAM | GMSafetyFlags.HW_CAM_LONG | self.EXTRA_SAFETY_PARAM


class TestGmSdgmCameraLongitudinalSafety(TestGmCameraLongitudinalSafety):
  TX_MSGS = [[0x180, 0], [0x2CB, 0], [0x370, 0],  # pt bus
             [0x315, 2], [0x184, 2]]  # camera bus
  FWD_BLACKLISTED_ADDRS = {2: [0x180, 0x2CB, 0x370], 0: [0x184]}
  RELAY_MALFUNCTION_ADDRS = {0: (0x180, 0x2CB, 0x370), 2: (0x184,)}
  BRAKE_BUS = 2
  MAX_BRAKE = 600

  @property
  def SAFETY_PARAM(self):
    return GMSafetyFlags.HW_CAM | GMSafetyFlags.HW_CAM_LONG | GMSafetyFlags.HW_SDGM | self.EXTRA_SAFETY_PARAM


class TestGmCameraLongitudinalEVSafety(TestGmCameraLongitudinalSafety, TestGmEVSafetyBase):
  pass


class GmAlwaysOnLateralBase:
  """Personal: steering-only, allowed by holding the distance button with the cruise main switch on"""

  def setUp(self):
    super().setUp()
    self.now = 1000000
    self.safety.set_timer(self.now)
    self._init_mode(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)

  def _init_mode(self, alternative_experience, param=None):
    self.safety.set_alternative_experience(alternative_experience)
    self.safety.set_safety_hooks(CarParams.SafetyModel.gm, self.SAFETY_PARAM if param is None else param)
    for _ in range(2):  # the relay malfunction check starts after 1s in the mode
      self.safety.safety_tick()

  def _main_msg(self, main, brake=False):
    return self.packer.make_can_msg_safety("ECMEngineStatus", 0, {"CruiseMainOn": main, "BrakePressed": brake})

  def _user_brake_msg(self, brake):
    return self._main_msg(True, brake)

  def _hold(self, seconds, main=True):
    self._rx(self._main_msg(main))
    for ms in range(0, int(seconds * 1000) + 1, 50):
      self.safety.set_timer(self.now + ms * 1000)
      self._rx(self.packer.make_can_msg_safety("ASCMSteeringButton", 0, {"DistanceButton": 1, "ACCButtons": Buttons.UNPRESS}))
    self.now += int(seconds * 1e6) + 50000
    self.safety.set_timer(self.now)
    self._rx(self.packer.make_can_msg_safety("ASCMSteeringButton", 0, {"DistanceButton": 0, "ACCButtons": Buttons.UNPRESS}))

  def _steer_tx(self):
    self._set_prev_torque(0)
    return self._tx(self._torque_cmd_msg(self.MAX_RATE_UP))

  def _gas_or_brake_tx(self):
    msgs = [self.packer.make_can_msg_safety("ASCMGasRegenCmd", 0, {"GasRegenCmd": 100, "GasRegenCmdActive": 1}),
            self.packer.make_can_msg_safety("ASCMGasRegenCmd", 0, {"GasRegenCmd": -500, "GasRegenCmdActive": 1})]
    msgs += [self.packer_chassis.make_can_msg_safety("EBCMFrictionBrakeCmd", bus, {"FrictionBrakeCmd": -50}) for bus in (0, 2)]
    return any([self._tx(m) for m in msgs])

  def test_hold_allows_steering_only(self):
    self.assertFalse(self._steer_tx())
    self._hold(0.35)
    self.assertTrue(self.safety.get_lateral_allowed())
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self._steer_tx())
    self.assertFalse(self._gas_or_brake_tx())

  def test_tap_does_not_allow(self):
    for _ in range(5):
      self._hold(0.2)
      self.assertFalse(self.safety.get_lateral_allowed())
    self.assertFalse(self._steer_tx())

  def test_needs_main(self):
    self._hold(1.0, main=False)
    self.assertFalse(self.safety.get_lateral_allowed())
    self._hold(1.0)
    self.assertTrue(self.safety.get_lateral_allowed())
    self._rx(self._main_msg(False))
    self.assertFalse(self.safety.get_lateral_allowed())
    self.assertFalse(self._steer_tx())
    # main coming back doesn't bring steering back
    self._rx(self._main_msg(True))
    self.assertFalse(self._steer_tx())

  def test_brake_keeps_steering_only(self):
    self._hold(0.5)
    self.safety.set_controls_allowed(True)
    self._rx(self._speed_msg(20))
    for brake in (True, True, False, True):
      self._rx(self._user_brake_msg(brake))
      self.assertFalse(self.safety.get_controls_allowed())
      self.assertTrue(self._steer_tx())
      self.assertFalse(self._gas_or_brake_tx())

  def test_brake_without_hold_disengages(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._steer_tx())
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self._steer_tx())

  def test_torque_limits_still_apply(self):
    self._hold(0.5)
    self._set_prev_torque(0)
    self.assertFalse(self._tx(self._torque_cmd_msg(self.MAX_RATE_UP + 1)))
    max_torque = self.MAX_TORQUE_LOOKUP[1][0]
    self._set_prev_torque(max_torque)
    self.assertTrue(self._tx(self._torque_cmd_msg(max_torque)))
    self._set_prev_torque(max_torque)
    self.assertFalse(self._tx(self._torque_cmd_msg(max_torque + 1)))

  def test_heartbeat_revokes(self):
    self._hold(0.5)
    self.safety.safety_heartbeat(True)
    for _ in range(10):
      self.safety.safety_heartbeat_check()
    self.assertTrue(self._steer_tx())
    self.safety.safety_heartbeat(False)
    for i in range(3):
      self.assertTrue(self.safety.get_lateral_allowed(), i)
      self.safety.safety_heartbeat_check()
    self.assertFalse(self._steer_tx())

  def test_stale_rx_revokes(self):
    self._hold(0.5)
    self.safety.set_timer(self.now + 1500000)
    self.safety.safety_tick()
    self.assertFalse(self.safety.get_lateral_allowed())

  def test_relay_malfunction_blocks(self):
    self._hold(0.5)
    self.safety.set_relay_malfunction(True)
    self.assertFalse(self._steer_tx())

  def test_mode_change_resets(self):
    self._hold(0.5)
    self._init_mode(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)
    self.assertFalse(self.safety.get_lateral_allowed())

  def test_needs_flag_and_camera_harness(self):
    self._init_mode(ALTERNATIVE_EXPERIENCE.DEFAULT)
    self._hold(1.0)
    self.assertFalse(self.safety.get_lateral_allowed())
    self._init_mode(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL, param=0)  # ASCM
    self._hold(1.0)
    self.assertFalse(self.safety.get_lateral_allowed())


class TestGmCameraAlwaysOnLateral(GmAlwaysOnLateralBase, TestGmCameraSafety):
  pass


class TestGmSdgmLongAlwaysOnLateral(GmAlwaysOnLateralBase, TestGmSdgmCameraLongitudinalSafety):
  def test_car_controller_not_blocked(self):
    # openpilot treats panda blocking messages during steering-only as a controls mismatch, so nothing may be blocked
    CarInterface = interfaces[CAR.CADILLAC_XT6]
    CP = CarInterface.get_params(CAR.CADILLAC_XT6, gen_empty_fingerprint(), [], alpha_long=True, is_release=False, docs=False)
    self.assertEqual(CP.safetyConfigs[0].safetyParam, self.SAFETY_PARAM)
    self.assertFalse(CP.radarUnavailable)
    CI = CarInterface(CP)
    CC = CarControl(enabled=False, latActive=True).as_reader()

    self._hold(0.5)
    sent = set()
    for frame in range(200):
      now = self.now + frame * 10000
      self.safety.set_timer(now)
      CI.update([])
      for addr, dat, bus in CI.apply(CC, now * 1000)[1]:
        sent.add((addr, bus))
        self.assertTrue(self._tx(libsafety_py.make_CANPacket(addr, bus, dat)), (hex(addr), bus))
    self.assertTrue({(0x180, 0), (0x2CB, 0), (0x315, 2)} <= sent)


class TestGmIgnition(common.CanIgnitionSafetyTest):
  DBC = "gm_global_a_powertrain_generated"
  IGNITION_VALUES = range(4)
  IGNITION_ON_VALUES = {2, 3}  # SystemPowerMode 2=Run, 3=Crank Request

  def _ignition_msg(self, value, counter=None, bus=0):
    return self.packer.make_can_msg_safety("BCMGeneralPlatformStatus", bus, {"SystemPowerMode": value})


if __name__ == "__main__":
  unittest.main()
