#!/usr/bin/env python3
import random
import unittest
from types import SimpleNamespace
import numpy as np

from opendbc.car import Bus, structs
from opendbc.car.lateral import AngleSteeringLimitsVM, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.structs import CarParams
from opendbc.car.psa.carcontroller import CarController, get_safety_CP
from opendbc.car.psa.interface import CarInterface
from opendbc.car.psa.values import CAR, CarControllerParams, CautiousSteerParams, PSASafetyFlags
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common

LANE_KEEP_ASSIST = 0x3F2
REQ_DIAG_ARTIV = 0x6B6
HS2_DYN1_MDD_ETAT_2B6 = 0x2B6
HS2_DYN_MDD_ETAT_2F6 = 0x2F6


class SafetyLimits:
  # safety uses the ISO limits, openpilot steers within a lower lateral accel
  ANGLE_LIMITS = AngleSteeringLimitsVM(CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX)
  STEER_STEP = CarControllerParams.STEER_STEP


class TestPsaSafetyBase(common.CarSafetyTest, common.AngleSteeringSafetyTest):
  DBC = "psa_aee2010_r3"
  SAFETY_MODEL = CarParams.SafetyModel.psa

  RELAY_MALFUNCTION_ADDRS = {0: (LANE_KEEP_ASSIST,)}
  FWD_BLACKLISTED_ADDRS = {2: [LANE_KEEP_ASSIST]}
  TX_MSGS = [[LANE_KEEP_ASSIST, 0]]

  MAIN_BUS = 0
  ADAS_BUS = 1
  CAM_BUS = 2
  EPS_BUS = MAIN_BUS

  STEER_ANGLE_MAX = 390
  DEG_TO_CAN = 10
  LATERAL_FREQUENCY = 100  # Hz

  def setUp(self):
    super().setUp()
    self.VM = VehicleModel(get_safety_CP())

  def _get_steer_cmd_angle_max(self, speed):
    return get_max_angle_vm(max(speed, 1), self.VM, SafetyLimits)

  cnt_angle_cmd = 0

  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True):
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    values = {"SET_ANGLE": angle, "TORQUE_FACTOR": 100 if enabled else 0}
    return self.packer.make_can_msg_safety("LANE_KEEP_ASSIST", self.MAIN_BUS, values)

  def _angle_meas_msg(self, angle: float):
    values = {"ANGLE": angle}
    return self.packer.make_can_msg_safety("STEERING_ALT", self.EPS_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"RVV_ACC_ACTIVATION_REQ": enable}
    return self.packer.make_can_msg_safety("HS2_DAT_MDD_CMD_452", self.ADAS_BUS, values)

  def _speed_msg(self, speed):
    values = {"VITESSE_VEHICULE_ROUES": speed * 3.6}
    return self.packer.make_can_msg_safety("HS2_DYN_ABR_38D", self.MAIN_BUS, values)

  def _acc_state_msg(self, enabled):
    values = {"ACC_STATUS": 3 if enabled else 1}
    return self.packer.make_can_msg_safety("HS2_DYN1_MDD_ETAT_2B6", self.ADAS_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"APPUI_FREIN_RECONSTRUIT": 2 if brake else 1}
    return self.packer.make_can_msg_safety("HS2_DYN_UCF_MDD_32D", self.ADAS_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"GAS_PEDAL": int(gas * 100)}
    return self.packer.make_can_msg_safety("DRIVER", self.CAM_BUS, values)

  # PSA uses get_max_angle_delta_vm and get_max_angle_vm for real lateral accel and jerk limits
  def test_angle_cmd_when_enabled(self):
    # We properly test lateral acceleration and jerk below
    pass

  @staticmethod
  def _round_speed(speed):
    # match the 0.01 km/h speed on CAN
    return common.round_speed(common.away_round(speed * 3.6 / 0.01) * 0.01 / 3.6)

  @staticmethod
  def _max_can(limit):
    # safety allows one CAN unit of tolerance
    return int(limit * 10 + 1)

  def test_lateral_accel_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = self._round_speed(max(speed, 1))
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed

        max_can = min(self._max_can(get_max_angle_vm(speed, self.VM, SafetyLimits)), self.STEER_ANGLE_MAX * self.DEG_TO_CAN)
        self.safety.set_desired_angle_last(max_can * sign)
        self.assertTrue(self._tx(self._angle_cmd_msg(max_can * sign / self.DEG_TO_CAN, True)))

        # one unit above the limit, at low speed the limit is above the max angle
        should_tx = max_can >= self.STEER_ANGLE_MAX * self.DEG_TO_CAN
        self.safety.set_desired_angle_last((max_can + 1) * sign)
        self.assertEqual(should_tx, self._tx(self._angle_cmd_msg((max_can + 1) * sign / self.DEG_TO_CAN, True)))

  def test_lateral_jerk_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = self._round_speed(max(speed, 1))
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed
        self._tx(self._angle_cmd_msg(0, True))

        max_delta_can = self._max_can(get_max_angle_delta_vm(speed, self.VM, SafetyLimits))
        max_delta_can = min(max_delta_can, self.STEER_ANGLE_MAX * self.DEG_TO_CAN)
        max_delta = max_delta_can * sign / self.DEG_TO_CAN

        # within limits up, hold, down
        self.assertTrue(self._tx(self._angle_cmd_msg(max_delta, True)))
        self.assertTrue(self._tx(self._angle_cmd_msg(max_delta, True)))
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

        # too fast up and down
        too_fast = min(self.STEER_ANGLE_MAX * self.DEG_TO_CAN, max_delta_can + 1)
        if too_fast > max_delta_can:
          self.assertFalse(self._tx(self._angle_cmd_msg(too_fast * sign / self.DEG_TO_CAN, True)))
          self.safety.set_desired_angle_last(too_fast * sign)
          self.assertTrue(self._tx(self._angle_cmd_msg(too_fast * sign / self.DEG_TO_CAN, True)))
          self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))

        # recover
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  def test_invalid_angle(self):
    # no active steering while the EPS has no angle, the last valid one stays for inactive commands
    self._reset_angle_measurement(5)
    self._reset_speed_measurement(10)
    self.safety.set_controls_allowed(True)
    self.safety.set_desired_angle_last(50)
    self.assertTrue(self._tx(self._angle_cmd_msg(5, True)))

    self.assertTrue(self._rx(self._angle_meas_msg(3276.7)))
    self.assertEqual((50, 50), (self.safety.get_angle_meas_min(), self.safety.get_angle_meas_max()))
    self.assertFalse(self._tx(self._angle_cmd_msg(5, True)))
    self.assertTrue(self._tx(self._angle_cmd_msg(5, False)))

    self.assertTrue(self._rx(self._angle_meas_msg(5)))
    self.assertTrue(self._tx(self._angle_cmd_msg(5, True)))

  def test_openpilot_within_safety(self):
    car = CarControllerParams.ANGLE_LIMITS
    self.assertLessEqual(car.MAX_LATERAL_ACCEL, SafetyLimits.ANGLE_LIMITS.MAX_LATERAL_ACCEL)
    self.assertLessEqual(car.MAX_LATERAL_JERK, SafetyLimits.ANGLE_LIMITS.MAX_LATERAL_JERK)

  def test_rx_hook(self):
    # brake
    for _ in range(10):
      self.assertTrue(self._rx(self._user_brake_msg(False)))
    msg = self._user_brake_msg(False)
    # invalidate checksum
    msg[0].data[7] ^= 0x01
    self.assertFalse(self._rx(msg))

    # speed
    for _ in range(10):
      self.assertTrue(self._rx(self._speed_msg(0)))
    msg = self._speed_msg(0)
    # invalidate checksum
    msg[0].data[5] = 0x00
    self.assertFalse(self._rx(msg))

    # cruise
    for _ in range(10):
      self.assertTrue(self._rx(self._pcm_status_msg(0)))
    msg = self._pcm_status_msg(0)
    # invalidate checksum
    msg[0].data[5] = 0x00
    self.assertFalse(self._rx(msg))
    msg = self._pcm_status_msg(0)
    # write to unused payload byte
    msg[0].data[6] = 0xAB
    self.assertTrue(self._rx(msg))

  def _ign_msg(self, bus, counter, ign):
    return common.make_msg(bus, 0x432, dat=bytes([0, counter, 0, 0, 0, 0, ign, 0]))

  def test_ignition_on(self):
    for bus in (0, 2):
      for i in range(16):
        self.safety.init_tests()
        self.safety.ignition_can_hook(self._ign_msg(bus, i, 1))
        self.assertFalse(self.safety.get_ignition_can())
        self.safety.ignition_can_hook(self._ign_msg(bus, (i + 1) % 16, 1))
        self.assertTrue(self.safety.get_ignition_can())

  def test_ignition_off(self):
    for bus in (0, 2):
      self.safety.ignition_can_hook(self._ign_msg(bus, 0, 1))
      self.safety.ignition_can_hook(self._ign_msg(bus, 1, 1))
      self.assertTrue(self.safety.get_ignition_can())
      self.safety.ignition_can_hook(self._ign_msg(bus, 2, 0))
      self.assertFalse(self.safety.get_ignition_can())


class TestPsaStockSafety(TestPsaSafetyBase):
  def test_acc_main_on(self):
    # ACC main is on from standby (3) up, inhibited (2) and below is off
    for status in range(16):
      msg = self.packer.make_can_msg_safety("HS2_DYN1_MDD_ETAT_2B6", self.ADAS_BUS, {"ACC_STATUS": status})
      self.assertTrue(self._rx(msg))
      self.assertEqual(status > 2, self.safety.get_acc_main_on())


class TestPsaEpsCamBusSafety(TestPsaSafetyBase):
  SAFETY_PARAM = PSASafetyFlags.EPS_CAM_BUS.value
  EPS_BUS = TestPsaSafetyBase.CAM_BUS

  def test_eps_bus(self):
    # the angle is only read from the EPS bus, the relay shows it on both while open
    for bus, should_update in ((self.CAM_BUS, True), (self.MAIN_BUS, False)):
      self._reset_angle_measurement(0)
      self._rx(self.packer.make_can_msg_safety("STEERING_ALT", bus, {"ANGLE": 100}))
      self.assertEqual(should_update, self.safety.get_angle_meas_max() == 1000)


class TestPsaGasCmmSafety(TestPsaSafetyBase):
  # Expert, the gas pedal comes from the CMM on the ADAS bus
  SAFETY_PARAM = PSASafetyFlags.GAS_CMM.value

  def _user_gas_msg(self, gas):
    values = {"P334_ACCPed_Position": gas * 0.5}
    return self.packer.make_can_msg_safety("Dyn5_CMM", self.ADAS_BUS, values)

  def test_gas_source(self):
    # the lowest pedal step counts, DRIVER does not and can't clear a press
    self._rx(self._user_gas_msg(1))
    self.assertTrue(self.safety.get_gas_pressed_prev())
    self._rx(self.packer.make_can_msg_safety("DRIVER", self.CAM_BUS, {"GAS_PEDAL": 0}))
    self.assertTrue(self.safety.get_gas_pressed_prev())
    self._rx(self._user_gas_msg(0))
    self.assertFalse(self.safety.get_gas_pressed_prev())
    self._rx(self.packer.make_can_msg_safety("DRIVER", self.CAM_BUS, {"GAS_PEDAL": 50}))
    self.assertFalse(self.safety.get_gas_pressed_prev())

  def test_gas_checksum(self):
    for _ in range(10):
      self.assertTrue(self._rx(self._user_gas_msg(0)))
    msg = self._user_gas_msg(0)
    msg[0].data[3] ^= 0x01
    self.assertFalse(self._rx(msg))

  def test_gas_from_car(self):
    # frames logged on a 2024 Expert
    for dat, gas in (("5a30012500be0000", True), ("57303d6900b82000", True), ("6030ad0000c60100", True), ("3930006800c82000", False)):
      self.assertTrue(self._rx(libsafety_py.make_CANPacket(0x228, self.ADAS_BUS, bytes.fromhex(dat))))
      self.assertEqual(gas, self.safety.get_gas_pressed_prev())


class TestPsaExpertSafety(TestPsaGasCmmSafety):
  SAFETY_PARAM = PSASafetyFlags.GAS_CMM.value | PSASafetyFlags.MAIN_ON_MODE.value

  def _pcm_status_msg(self, enable):
    # ASSIST selected, ACC active or paused
    values = {"RVV_ACC_ACTIVATION_REQ": enable, "LONGITUDINAL_REGULATION_TYPE": 3}
    return self.packer.make_can_msg_safety("HS2_DAT_MDD_CMD_452", self.ADAS_BUS, values)

  def _acc_state_msg(self, enabled):
    values = {"LONGITUDINAL_REGULATION_TYPE": 2 if enabled else 0}
    return self.packer.make_can_msg_safety("HS2_DAT_MDD_CMD_452", self.ADAS_BUS, values)

  def test_main_on_mode(self):
    # LIMIT (2) and ASSIST (3) are main on, the radar's ACC status does not matter
    for mode in range(4):
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("HS2_DAT_MDD_CMD_452", self.ADAS_BUS, {"LONGITUDINAL_REGULATION_TYPE": mode})))
      for status in range(8):
        self.assertTrue(self._rx(self.packer.make_can_msg_safety("HS2_DYN1_MDD_ETAT_2B6", self.ADAS_BUS, {"ACC_STATUS": status})))
        self.assertEqual(mode != 0, self.safety.get_acc_main_on())


class TestPsaCautiousSteerSafety(TestPsaExpertSafety):
  SAFETY_PARAM = TestPsaExpertSafety.SAFETY_PARAM | PSASafetyFlags.CAUTIOUS_STEER.value

  LIMITS = type("Limits", (), {"ANGLE_LIMITS": AngleSteeringLimitsVM(390, MAX_LATERAL_ACCEL=1.5 + 9.81 * 0.06, MAX_LATERAL_JERK=1.0 + 9.81 * 0.06),
                               "STEER_STEP": 1})

  def setUp(self):
    super().setUp()
    self._rx(self._gear_msg(3))
    self._reset_speed_measurement(20)

  def _gear_msg(self, gear):
    return self.packer.make_can_msg_safety("Dyn_V2_BVMP", self.MAIN_BUS, {"P287_Com_stGearRat": gear})

  def _driver_torque_msg(self, torque):
    return self.packer.make_can_msg_safety("STEERING", self.MAIN_BUS, {"DRIVER_TORQUE": torque})

  def _steer(self, angle=0., last=None, meas=None):
    self._reset_angle_measurement(angle if meas is None else meas)
    self.safety.set_controls_allowed(True)
    self.safety.set_desired_angle_last(round((angle if last is None else last) * self.DEG_TO_CAN))
    return self._tx(self._angle_cmd_msg(angle, True))

  def test_gear(self):
    for gear in range(16):
      self._rx(self._gear_msg(gear))
      self.assertEqual(gear == 3, self._steer())
      self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))

  # the common versions of these steer far from the wheel, or start at standstill
  def test_angle_cmd_when_disabled(self):
    for controls_allowed in (True, False):
      for meas in range(-30, 31, 10):
        for cmd in range(-30, 31, 10):
          for active in (True, False):
            self._reset_angle_measurement(meas)
            self._set_prev_desired_angle(cmd)
            self.safety.set_controls_allowed(controls_allowed)
            should_tx = cmd == meas and (controls_allowed or not active)
            self._reset_speed_measurement(5)
            self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(cmd, active)))

  def test_angle_violation(self):
    self.safety.set_controls_allowed(True)
    for speed in (0., 1., 5., 10., 15., 50.):
      self._reset_speed_measurement(speed)
      self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))
      for _ in range(20):
        self.assertFalse(self._tx(self._angle_cmd_msg(self._get_steer_cmd_angle_max(speed), True)))
      self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  def test_vehicle_moving(self):
    self._reset_speed_measurement(0)
    super().test_vehicle_moving()

  def test_no_steering_before_gear(self):
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self._reset_speed_measurement(20)
    self.assertFalse(self._steer())
    self._rx(self._gear_msg(3))
    self.assertTrue(self._steer())

  def test_any_speed(self):
    for gear in (0, 1, 2, 3):
      self._rx(self._gear_msg(gear))
      for kph in (0, 1, 10, 50, 130):
        self._reset_speed_measurement(kph / 3.6)
        self.assertEqual(gear == 3, self._steer(), kph)

  def test_mads_standstill(self):
    # ACC brakes to a stop, holds and drives off, steering stays allowed until the mode is deselected
    self._lateral_only(ALTERNATIVE_EXPERIENCE.ENABLE_MADS)
    self._rx(self._pcm_status_msg(True))
    for speed, brake, acc in ((5, False, True), (0, False, True), (0, True, True), (0, True, False), (0, False, False), (0, False, True), (5, False, True)):
      self._reset_speed_measurement(speed)
      self._rx(self._user_brake_msg(brake))
      self._rx(self._pcm_status_msg(acc))
      self.assertTrue(self._tx(self._angle_cmd_msg(0, True)), (speed, brake, acc))
    self._rx(self._acc_state_msg(False))
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))

  def _lateral_only(self, alternative_experience):
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self.safety.mads_apply_alternative_experience(alternative_experience)
    self._rx(self._gear_msg(3))
    self._reset_speed_measurement(20)
    self._reset_angle_measurement(0)
    self._rx(self._user_brake_msg(False))
    self._rx(self._acc_state_msg(False))
    self._rx(self._acc_state_msg(True))
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  def test_mads_brake(self):
    # the brake follows the MADS setting, deselecting LIMIT always ends steering
    for mode, steers in ((0, True), (ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE, False)):
      self._lateral_only(ALTERNATIVE_EXPERIENCE.ENABLE_MADS | mode)
      for _ in range(5):
        self._rx(self._user_brake_msg(True))
      self.assertFalse(self.safety.get_controls_allowed())
      self.assertEqual(steers, self._tx(self._angle_cmd_msg(0, True)))
      self._rx(self._acc_state_msg(False))
      self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))

  def _mode_msg(self, mode, acc=False):
    # 0: nothing selected, 2: LIMIT, 3: ASSIST
    return self.packer.make_can_msg_safety("HS2_DAT_MDD_CMD_452", self.ADAS_BUS, {"LONGITUDINAL_REGULATION_TYPE": mode, "RVV_ACC_ACTIVATION_REQ": acc})

  def _assert_steers(self, steers, msg, frames=5):
    # the same message several times, as on the bus, steering is checked after each
    for i in range(frames):
      self._rx(msg())
      self.assertEqual(steers, self._tx(self._angle_cmd_msg(0, True)), i)
      self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))

  def _pause_on_brake(self, mode, acc):
    self._lateral_only(ALTERNATIVE_EXPERIENCE.ENABLE_MADS | ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE)
    self._assert_steers(True, lambda: self._mode_msg(mode, acc))

  def test_mads_pause_on_brake(self):
    brake, release = (lambda: self._user_brake_msg(True)), (lambda: self._user_brake_msg(False))
    for mode, acc in ((2, False), (3, False), (3, True)):
      with self.subTest(mode=mode, acc=acc):
        select, deselect = (lambda mode=mode: self._mode_msg(mode)), (lambda: self._mode_msg(0))

        # blocked while braking, also when stopping, back after every release
        self._pause_on_brake(mode, acc)
        for speed in (20, 5, 0, 20):
          self._reset_speed_measurement(speed)
          self._assert_steers(False, brake)
          self._assert_steers(False, select)
          self._assert_steers(True, release)

        # deselected without the brake, braking and releasing does not bring it back
        self._assert_steers(False, deselect)
        for _ in range(3):
          self._assert_steers(False, brake)
          self._assert_steers(False, release)
        self._assert_steers(True, select)

        # deselected while braking
        self._assert_steers(False, brake)
        self._assert_steers(False, deselect)
        for _ in range(3):
          self._assert_steers(False, release)
          self._assert_steers(False, brake)

        # selected while braking, starts with the release
        self._assert_steers(False, select)
        self._assert_steers(True, release)

  def test_mads_pause_select_and_deselect_while_braking(self):
    # LIMIT or ASSIST selected and deselected again during one brake press: nothing is selected at the release
    for mode in (2, 3):
      for selected_before in (False, True):
        with self.subTest(mode=mode, selected_before=selected_before):
          self._pause_on_brake(mode, False)
          if not selected_before:
            self._assert_steers(False, lambda: self._mode_msg(0))
          self._assert_steers(False, lambda: self._user_brake_msg(True))
          self._assert_steers(False, lambda: self._mode_msg(0))
          self._assert_steers(False, lambda mode=mode: self._mode_msg(mode))
          self._assert_steers(False, lambda: self._mode_msg(0))
          self._assert_steers(False, lambda: self._user_brake_msg(False))

  def test_mads_pause_messages_lost_while_braking(self):
    # LIMIT or ASSIST selected during the brake press, then the car's messages are lost and come back: the release does not start steering
    for mode in (2, 3):
      for lost in (False, True):
        with self.subTest(mode=mode, lost=lost):
          select, deselect = (lambda mode=mode: self._mode_msg(mode)), (lambda: self._mode_msg(0))
          self._pause_on_brake(mode, False)
          self._assert_steers(False, deselect)
          self._assert_steers(False, lambda: self._user_brake_msg(True))
          self._assert_steers(False, select)

          if lost:
            self.safety.set_timer(int(3e6))
            self.safety.safety_tick()
            self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))
            self._reset_speed_measurement(20)
            self._assert_steers(False, select)
            self._assert_steers(False, lambda: self._user_brake_msg(True))
          self._assert_steers(not lost, lambda: self._user_brake_msg(False))
          self._assert_steers(not lost, select)

          # a new request starts it again
          self._assert_steers(False, deselect)
          self._assert_steers(True, select)

  def test_driver_torque(self):
    for torque in (0, 1.5, 2.5, 2.6, 3.1, 8, -2.5, -2.6, -8):
      for _ in range(6):
        self._rx(self._driver_torque_msg(torque))
      self.assertEqual(abs(torque) <= 2.5, self._steer(), torque)

  def test_angle_error(self):
    self._reset_speed_measurement(12 / 3.6)
    for sign in (-1, 1):
      self.assertTrue(self._steer(6 * sign, meas=0))
      self.assertFalse(self._steer(6.2 * sign, meas=0))

  def test_torque_factor_steps(self):
    for factor in range(128):
      self._reset_angle_measurement(0)
      self.safety.set_controls_allowed(True)
      self.safety.set_desired_angle_last(0)
      msg = self.packer.make_can_msg_safety("LANE_KEEP_ASSIST", self.MAIN_BUS, {"SET_ANGLE": 0, "TORQUE_FACTOR": factor})
      self.assertEqual(factor in (0, 100), self._tx(msg))

  def test_lateral_accel_limit(self):
    for speed in np.linspace(1, 40, 100):
      speed = self._round_speed(speed)
      self._reset_speed_measurement(speed + 1)
      max_can = min(self._max_can(get_max_angle_vm(speed, self.VM, self.LIMITS)), 310)
      for sign in (-1, 1):
        self.assertTrue(self._steer(max_can * sign / 10))
        self.assertFalse(self._steer((max_can + 1) * sign / 10))

  def test_lateral_jerk_limit(self):
    for speed in np.linspace(1, 40, 100):
      speed = self._round_speed(speed)
      self._reset_speed_measurement(speed + 1)
      max_delta = min(self._max_can(get_max_angle_delta_vm(speed, self.VM, self.LIMITS)), 3)
      for sign in (-1, 1):
        self.assertTrue(self._steer(max_delta * sign / 10, last=0, meas=0))
        self.assertFalse(self._steer((max_delta + 1) * sign / 10, last=0, meas=0))
        self.assertTrue(self._steer(0, last=max_delta * sign / 10, meas=0))
        self.assertFalse(self._steer(0, last=(max_delta + 1) * sign / 10, meas=0))

  def test_openpilot_within_safety(self):
    self.assertLess(CautiousSteerParams.ANGLE_LIMITS.MAX_LATERAL_ACCEL, self.LIMITS.ANGLE_LIMITS.MAX_LATERAL_ACCEL)
    self.assertLess(CautiousSteerParams.ANGLE_LIMITS.MAX_LATERAL_JERK, self.LIMITS.ANGLE_LIMITS.MAX_LATERAL_JERK)
    self.assertLess(CautiousSteerParams.ANGLE_LIMITS.MAX_ANGLE_RATE, 0.3)
    self.assertLess(CautiousSteerParams.MAX_ANGLE_ERROR_DROP, 6)
    self.assertLess(CautiousSteerParams.MAX_ANGLE, 31)
    # openpilot takes the offset out of the torque, safety does not
    self.assertLess(CautiousSteerParams.MAX_DRIVER_TORQUE + abs(CarControllerParams.STEER_DRIVER_OFFSET_EXPERT), 2.5)
    self.assertLess(CautiousSteerParams.DRIVER_TORQUE_HELD, CautiousSteerParams.MAX_DRIVER_TORQUE)
    self.assertGreaterEqual(CautiousSteerParams.DRIVER_TORQUE_HELD, CarControllerParams.STEER_DRIVER_ALLOWANCE_EXPERT)

  def test_openpilot_at_the_limit(self):
    # random curves, half of them beyond the limit, while the speed changes and the wheel does not follow exactly:
    # openpilot keeps steering and safety accepts every message
    rng = random.Random(0)
    FP = {0: {}, 1: {}, 2: {}}
    CP = CarInterface.get_params(CAR.PSA_PEUGEOT_EXPERT, FP, [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.PSA_PEUGEOT_EXPERT, FP, [], False, False, False)
    at_limit = 0
    for run in range(20):
      cc = CarController({Bus.main: self.DBC, Bus.pt: self.DBC}, CP.as_reader(), CP_SP)
      speed, accel, wheel, request, push = rng.uniform(9, 30), 0., 0., 0., 0.
      self._reset_speed_measurement(speed)
      self._reset_angle_measurement(0)
      self.safety.set_controls_allowed(True)
      for i in range(3000):
        self.safety.set_timer(i * 10000)
        if i > CautiousSteerParams.RESUME_FRAMES and i % 200 == 0:
          accel, push = rng.uniform(-4, 2), rng.uniform(-2, 2)
          request = rng.uniform(-2, 2) * get_max_angle_vm(speed, self.VM, CautiousSteerParams)
        speed = float(np.clip(speed + accel * 0.01, 9, 32))
        if cc.lat_active:
          wheel += (cc.apply_angle_last + push - wheel) * 0.1 + rng.uniform(-0.1, 0.1)
        v, a = self._round_speed(speed), round(wheel, 1)
        self._rx(self._speed_msg(v))
        self._rx(self._angle_meas_msg(a))
        out = structs.CarState(vEgo=v, vEgoRaw=v, steeringAngleDeg=a, gearShifter=structs.CarState.GearShifter.drive)
        CC = structs.CarControl(enabled=True, latActive=True)
        CC.actuators.steeringAngleDeg = request
        _, sends = cc.update(CC.as_reader(), structs.CarControlSP(), SimpleNamespace(out=out, eps_state=3, eps_active=True), 0)
        addr, dat, bus = sends[0]
        self.assertTrue(self._tx(libsafety_py.make_CANPacket(addr, bus, dat)), (run, i))
        self.assertEqual(i >= CautiousSteerParams.RESUME_FRAMES, cc.lat_active, (run, i))
        at_limit += abs(a) > get_max_angle_vm(v, self.VM, CautiousSteerParams)
    self.assertGreater(at_limit, 1000)


class TestPsaGasCmmEpsCamBusSafety(TestPsaGasCmmSafety):
  SAFETY_PARAM = PSASafetyFlags.GAS_CMM.value | PSASafetyFlags.EPS_CAM_BUS.value
  EPS_BUS = TestPsaSafetyBase.CAM_BUS


class TestPsaGasCmmNoLongitudinal(TestPsaGasCmmSafety):
  # the longitudinal flag has no effect, the radar messages stay blocked
  SAFETY_PARAM = PSASafetyFlags.GAS_CMM.value | PSASafetyFlags.LONG_CONTROL.value


class TestPsaLongitudinalSafety(TestPsaSafetyBase, common.LongitudinalAccelSafetyTest):
  SAFETY_PARAM = PSASafetyFlags.LONG_CONTROL.value
  TX_MSGS = [[LANE_KEEP_ASSIST, 0], [REQ_DIAG_ARTIV, 1], [HS2_DYN1_MDD_ETAT_2B6, 1], [HS2_DYN_MDD_ETAT_2F6, 1]]

  INACTIVE_ACCEL = 2.05
  MAX_TORQUE = 1500
  MIN_TORQUE = -400
  INACTIVE_TORQUE = -4000

  def _acc_msg(self, decel=INACTIVE_ACCEL, torque=INACTIVE_TORQUE, potential_torque=INACTIVE_TORQUE, decel_req=False):
    values = {
      "MDD_DESIRED_DECELERATION": decel,
      "GMP_WHEEL_TORQUE": torque,
      "GMP_POTENTIAL_WHEEL_TORQUE": potential_torque,
      "MDD_DECEL_CONTROL_REQ": decel_req,
    }
    return self.packer.make_can_msg_safety("HS2_DYN1_MDD_ETAT_2B6", self.ADAS_BUS, values)

  def _accel_msg(self, accel: float):
    return self._acc_msg(decel=accel)

  def _acc_state_msg(self, enabled):
    # the radar is silent, ACC main is always on
    raise NotImplementedError

  def test_acc_main_on(self):
    self.safety.set_acc_main_on(False)
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    self.assertTrue(self.safety.get_acc_main_on())

  def test_torque_limits(self):
    for torque in [*range(-1000, 2000, 50), self.INACTIVE_TORQUE]:
      for controls_allowed in (True, False):
        self.safety.set_controls_allowed(controls_allowed)
        should_tx = (controls_allowed and self.MIN_TORQUE <= torque <= self.MAX_TORQUE) or torque == self.INACTIVE_TORQUE
        self.assertEqual(should_tx, self._tx(self._acc_msg(torque=torque)))
        self.assertEqual(should_tx, self._tx(self._acc_msg(potential_torque=torque)))

  def test_decel_request(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertEqual(controls_allowed, self._tx(self._acc_msg(decel=-1.0, decel_req=True)))

  def test_standstill_hold(self):
    for speed in (0.0, 0.3, 0.9, 1.1, 10.0):
      for _ in range(6):
        self._rx(self._speed_msg(speed))
      for controls_allowed in (True, False):
        self.safety.set_controls_allowed(controls_allowed)
        should_tx = controls_allowed and speed < 1.0
        self.assertEqual(should_tx, self._tx(self._acc_msg(decel=-10.65, decel_req=True)))

  def test_radar_diagnostics(self):
    for should_tx, dat in ((True, b"\x02\x10\x02\x80\x00\x00\x00\x00"),
                           (True, b"\x02\x3E\x00\x00\x00\x00\x00\x00"),
                           (False, b"\x02\x10\x03\x00\x00\x00\x00\x00"),
                           (False, b"\x02\x11\x01\x00\x00\x00\x00\x00")):
      self.assertEqual(should_tx, self._tx(libsafety_py.make_CANPacket(REQ_DIAG_ARTIV, self.ADAS_BUS, dat)))

  def test_no_actuation_on_gas(self):
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(1))
    self.assertFalse(self._tx(self._acc_msg(torque=500)))
    self.assertFalse(self._tx(self._acc_msg(decel=-1.0, decel_req=True)))
    self.assertTrue(self._tx(self._acc_msg()))


if __name__ == "__main__":
  unittest.main()
