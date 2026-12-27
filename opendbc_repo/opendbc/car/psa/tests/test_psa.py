import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.psa.carcontroller import CarController, get_safety_CP
from opendbc.car.psa.interface import CarInterface
from opendbc.car.psa.values import CAR, CarControllerParams, CautiousSteerParams, PSASafetyFlags
from opendbc.car.vehicle_model import VehicleModel


class TestPsaExpert(unittest.TestCase):
  FINGERPRINT = {0: {}, 1: {}, 2: {}}

  def _interface(self):
    CP = CarInterface.get_params(CAR.PSA_PEUGEOT_EXPERT, self.FINGERPRINT, [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.PSA_PEUGEOT_EXPERT, self.FINGERPRINT, [], False, False, False)
    CI = CarInterface(CP, CP_SP)
    CI.update([(1, [])])  # the parser adds a message when it is first read
    return CI, CANPacker('psa_aee2010_r3')

  def test_steering_pressed(self):
    for torque, pressed in ((-0.2, False), (1.2, False), (-1.6, False), (1.5, True), (-1.8, True)):
      CI, packer = self._interface()
      for i in range(20):
        ret, _ = CI.update([(int((i + 1) * 1e7), [packer.make_can_msg('STEERING', 0, {'DRIVER_TORQUE': torque})])])
      self.assertAlmostEqual(ret.steeringTorque, torque + 0.15, places=3)
      self.assertEqual(ret.steeringPressed, pressed, torque)

  def test_fw_match(self):
    fw = structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.abs, fwVersion=b'11116324109000000000', brand='psa', address=0x6ad, subAddress=0)
    self.assertEqual(match_fw_to_car([fw], '\x00' * 17), (True, {CAR.PSA_PEUGEOT_EXPERT}))

  def test_gas_pressed(self):
    CP = CarInterface.get_params(CAR.PSA_PEUGEOT_EXPERT, self.FINGERPRINT, [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.PSA_PEUGEOT_EXPERT, self.FINGERPRINT, [], False, False, False)
    CI, packer = CarInterface(CP, CP_SP), CANPacker('psa_aee2010_r3')
    for i, pedal in enumerate((0, 0.5, 40, 0)):
      msg = packer.make_can_msg('Dyn5_CMM', 1, {'P334_ACCPed_Position': pedal, 'COUNTER': i})
      ret, _ = CI.update([(int((i + 1) * 1e7), [msg])])
      self.assertEqual(ret.gasPressed, pedal > 0)

  def test_invalid_angle(self):
    CP = CarInterface.get_params(CAR.PSA_PEUGEOT_EXPERT, self.FINGERPRINT, [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.PSA_PEUGEOT_EXPERT, self.FINGERPRINT, [], False, False, False)
    CI, packer = CarInterface(CP, CP_SP), CANPacker('psa_aee2010_r3')
    CI.update([(1, [])])  # the parser adds a message when it is first read
    # invalid at the start of a drive, then valid, then lost again
    for i, (angle, expected, invalid) in enumerate(((3276.7, 0, True), (-21.1, -21.1, False), (3276.7, -21.1, True), (5, 5, False))):
      msg = packer.make_can_msg('STEERING_ALT', 0, {'ANGLE': angle})
      ret, _ = CI.update([(int((i + 1) * 1e7), [msg])])
      self.assertAlmostEqual(ret.steeringAngleDeg, expected, places=3)
      self.assertEqual(ret.vehicleSensorsInvalid, invalid)

  def test_safety_limits_are_lower(self):
    # carcontroller and safety use the 208 limits, they have to stay below the Expert's own
    VM = VehicleModel(CarInterface.get_non_essential_params(CAR.PSA_PEUGEOT_EXPERT))
    VM_safety = VehicleModel(get_safety_CP())
    for speed in range(1, 41):
      self.assertGreater(get_max_angle_vm(speed, VM, CarControllerParams), get_max_angle_vm(speed, VM_safety, CarControllerParams))
      self.assertGreater(get_max_angle_delta_vm(speed, VM, CarControllerParams), get_max_angle_delta_vm(speed, VM_safety, CarControllerParams))

  def test_main_on_mode(self):
    # LIMIT (2) and ASSIST (3) make cruise available for MADS, only ACC enables it
    CI, packer = self._interface()
    for i, (mode, active) in enumerate(((0, 0), (2, 0), (0, 0), (3, 0), (3, 1))):
      msg = packer.make_can_msg('HS2_DAT_MDD_CMD_452', 1, {'LONGITUDINAL_REGULATION_TYPE': mode, 'RVV_ACC_ACTIVATION_REQ': active, 'COUNTER': i})
      ret, _ = CI.update([(int((i + 1) * 5e7), [msg])])
      self.assertEqual(ret.cruiseState.available, mode != 0)
      self.assertEqual(ret.cruiseState.enabled, active == 1)

  def test_steering_output(self):
    # only the LKA message is sent, and only with the flags of the Expert in the panda
    CI, _ = self._interface()
    self.assertEqual([(c.safetyModel, c.safetyParam) for c in CI.CP.safetyConfigs],
                     [(structs.CarParams.SafetyModel.psa, PSASafetyFlags.GAS_CMM | PSASafetyFlags.MAIN_ON_MODE | PSASafetyFlags.CAUTIOUS_STEER)])
    CC = structs.CarControl(enabled=True, latActive=True, longActive=True)
    sent = set()
    for i in range(300):
      _, can_sends = CI.apply(CC.as_reader(), structs.CarControlSP(), int(i * 1e7))
      sent |= {(addr, bus) for addr, _, bus in can_sends}
    self.assertEqual(sent, {(0x3F2, 0)})

  def test_eps_status(self):
    for state, refused, idle in ((0, True, False), (1, False, True), (2, False, True), (3, False, False), (4, True, False)):
      CI, packer = self._interface()
      _, ret_sp = CI.update([(int(1e7), [packer.make_can_msg('IS_DAT_DIRA', 0, {'EPS_STATE_LKA': state})])])
      self.assertEqual((ret_sp.steeringRefused, ret_sp.steeringIdle), (refused, idle), state)

  def test_steer_at_standstill(self):
    CP = self._interface()[0].CP
    self.assertTrue(CP.steerAtStandstill)
    self.assertEqual(CP.minSteerSpeed, 0)

  def test_gear(self):
    G = structs.CarState.GearShifter
    CI, packer = self._interface()
    for i, (raw, gear) in enumerate(((0, G.park), (1, G.reverse), (2, G.neutral), (3, G.drive), (4, G.unknown), (15, G.unknown))):
      ret, _ = CI.update([(int((i + 1) * 1e7), [packer.make_can_msg('Dyn_V2_BVMP', 0, {'P287_Com_stGearRat': raw})])])
      self.assertEqual(ret.gearShifter, gear)

  def test_no_longitudinal(self):
    for alpha_long in (False, True):
      CP = CarInterface.get_params(CAR.PSA_PEUGEOT_EXPERT, self.FINGERPRINT, [], alpha_long, False, False)
      self.assertFalse(CP.alphaLongitudinalAvailable)
      self.assertFalse(CP.openpilotLongitudinalControl)


class TestPsaCautiousSteer(unittest.TestCase):
  D = structs.CarState.GearShifter.drive

  def setUp(self):
    CP = CarInterface.get_params(CAR.PSA_PEUGEOT_EXPERT, {0: {}, 1: {}, 2: {}}, [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.PSA_PEUGEOT_EXPERT, {0: {}, 1: {}, 2: {}}, [], False, False, False)
    self.cc = CarController({Bus.main: 'psa_aee2010_r3', Bus.pt: 'psa_aee2010_r3'}, CP.as_reader(), CP_SP)
    self.parser = CANParser('psa_aee2010_r3', [('LANE_KEEP_ASSIST', float('nan'))], 0)
    self.t = 0

  def _step(self, request=0., angle=0., kph=50., eps_state=3, **kwargs):
    CC = structs.CarControl(enabled=True, latActive=True)
    CC.actuators.steeringAngleDeg = request
    out = structs.CarState(**({'vEgo': kph / 3.6, 'vEgoRaw': kph / 3.6, 'steeringAngleDeg': angle, 'gearShifter': self.D} | kwargs))
    _, sends = self.cc.update(CC.as_reader(), structs.CarControlSP(), SimpleNamespace(out=out, eps_state=eps_state, eps_active=eps_state == 3), self.t)
    self.t += 10_000_000
    self.parser.update([(self.t, sends)])
    return dict(self.parser.vl['LANE_KEEP_ASSIST'])

  def _steers(self, n=1, **kwargs):
    return [self._step(**kwargs)['TORQUE_FACTOR'] == 100 for _ in range(n)]

  def test_only_in_drive_at_any_speed(self):
    G = structs.CarState.GearShifter
    for gear in (G.park, G.reverse, G.neutral, G.unknown):
      for kph in (0, 50):
        self.assertFalse(any(self._steers(300, gearShifter=gear, kph=kph)))
    self.assertTrue(self._steers(300, kph=0)[-1])
    for kph in (0, 5, 10, 30, 10, 0, 0, 5):
      self.assertTrue(all(self._steers(100, kph=kph, brakePressed=kph < 10, standstill=kph == 0)))

  def test_stops_at_once_and_waits(self):
    G = structs.CarState.GearShifter
    for reason in ({'steeringTorque': 2.35}, {'steeringTorque': -2.35}, {'gearShifter': G.neutral},
                   {'vehicleSensorsInvalid': True}, {'angle': 31.}, {'angle': 6.}):
      self.assertTrue(self._steers(300)[-1])
      self.assertFalse(self._steers(1, **reason)[0], reason)
      wait = self._steers(200)
      self.assertEqual(wait.index(True), CautiousSteerParams.RESUME_FRAMES, reason)

  def test_driver_torque(self):
    # openpilot keeps steering with a light grip, lets go of a firm one, and does not start against either
    def after(torque, n=300):
      self.setUp()
      self.assertTrue(self._steers(300)[-1])
      steers = self._steers(n, steeringTorque=torque, steeringPressed=abs(torque) > 1.5)
      return steers.index(False) if False in steers else None
    for sign in (-1, 1):
      for torque in (0.5, 1.5, 1.6, 1.8, 2.0):
        self.assertIsNone(after(sign * torque), torque)
      for torque in (2.1, 2.2):
        self.assertEqual(after(sign * torque), CautiousSteerParams.DRIVER_TORQUE_FRAMES, torque)
      for torque in (2.35, 2.5, 5.):
        self.assertEqual(after(sign * torque), 0, torque)
    # shorter peaks pass
    self.setUp()
    self._steers(300)
    for _ in range(20):
      self.assertTrue(all(self._steers(5, steeringTorque=2.2, steeringPressed=True)))
      self.assertTrue(all(self._steers(10)))

  def test_does_not_start_against_the_driver(self):
    grip = {'steeringTorque': 1.6, 'steeringPressed': True}
    self.assertFalse(any(self._steers(500, eps_state=2, **grip)))
    # after a takeover the light grip that is left keeps it off, 1 s after that it is back
    self.setUp()
    self._steers(300)
    self.assertFalse(self._steers(1, steeringTorque=3., steeringPressed=True)[0])
    self.assertFalse(any(self._steers(500, eps_state=0, **grip)))
    self.assertEqual(self._steers(200, eps_state=0).index(True), CautiousSteerParams.RESUME_FRAMES)
    # the EPS drops out below its minimum speed: from then on the light grip counts
    self.setUp()
    self._steers(300)
    self.assertTrue(all(self._steers(100, **grip)))
    self.assertFalse(self._steers(1, eps_state=0, **grip)[0])

  def test_steers_while_braking(self):
    self.assertTrue(self._steers(300)[-1])
    self.assertTrue(all(self._steers(300, brakePressed=True)))

  def test_command_limits(self):
    # the wheel does not follow: the command stays close to it, and moves slowly
    self._steers(300)
    last = 0.
    for _ in range(300):
      out = self._step(request=90.)
      self.assertEqual(out['TORQUE_FACTOR'], 100)
      self.assertLessEqual(abs(out['SET_ANGLE'] - last), 0.31)
      last = out['SET_ANGLE']
    self.assertAlmostEqual(last, CautiousSteerParams.MAX_ANGLE_ERROR, delta=0.11)

  def _max_angle(self, kph):
    return min(get_max_angle_vm(kph / 3.6, self.cc.VM, CautiousSteerParams), CautiousSteerParams.MAX_ANGLE)

  def test_stays_on_at_the_angle_limit(self):
    # the curve needs more than the limit: the command stops at the limit, steering does not
    for sign in (-1, 1):
      for kph in (40, 61, 70, 104):
        self.setUp()
        self._steers(300, kph=kph)
        limit, angle = self._max_angle(kph), 0.
        for _ in range(1500):
          out = self._step(request=2 * limit * sign, angle=angle, kph=kph)
          self.assertEqual(out['TORQUE_FACTOR'], 100)
          self.assertLessEqual(abs(out['SET_ANGLE']), limit + 0.051)
          angle = out['SET_ANGLE'] + 0.5 * sign  # the wheel overshoots, as on the road
        self.assertGreater(abs(angle), limit)
        self.assertAlmostEqual(out['SET_ANGLE'], limit * sign, delta=0.06)
        # out of the curve again
        for _ in range(1500):
          out = self._step(request=0., angle=out['SET_ANGLE'], kph=kph)
          self.assertEqual(out['TORQUE_FACTOR'], 100)
        self.assertAlmostEqual(out['SET_ANGLE'], 0., delta=0.06)

  def test_no_jump_when_the_angle_limit_drops(self):
    # 27 December: the speed read 59.5, 60.3 and 59.8 km/h within 50 ms, the command jumped with the limit and safety blocked it
    for sign in (-1, 1):
      for kph in (57, 59.5, 80, 110):
        for jump in (0.8, 3.):
          self.setUp()
          self._steers(300, kph=kph)
          angle = 0.
          for _ in range(800):
            angle = self._step(request=60. * sign, angle=angle, kph=kph)['SET_ANGLE']
          self.assertAlmostEqual(abs(angle), self._max_angle(kph), delta=0.06)
          max_delta = min(get_max_angle_delta_vm(kph / 3.6, self.cc.VM, CautiousSteerParams), CautiousSteerParams.ANGLE_LIMITS.MAX_ANGLE_RATE)
          last = self.cc.apply_angle_last
          for speed in [kph + jump] * 2 + [kph] * 4 + [kph + jump] * 100:
            out = self._step(request=60. * sign, angle=angle, kph=speed)
            self.assertEqual(out['TORQUE_FACTOR'], 100)
            self.assertLessEqual(abs(self.cc.apply_angle_last - last), max_delta + 1e-6)
            last, angle = self.cc.apply_angle_last, out['SET_ANGLE']
          # it still comes down to the lower limit
          self.assertAlmostEqual(abs(angle), self._max_angle(kph + jump), delta=0.06)

  def test_reports_the_angle_limit(self):
    CS = SimpleNamespace(eps_state=3, eps_active=True)
    limit = self._max_angle(70)
    for i, (request, active, limited) in enumerate(((0., True, False), (limit - 0.1, True, False), (limit + 0.1, True, True), (-limit - 0.1, True, True),
                                                   (2 * limit, False, False), (0., True, False))):
      for _ in range(150):
        CC = structs.CarControl(enabled=True, latActive=active)
        CC.actuators.steeringAngleDeg = request
        CS.out = structs.CarState(vEgo=70 / 3.6, vEgoRaw=70 / 3.6, gearShifter=self.D)
        self.cc.update(CC.as_reader(), structs.CarControlSP(), CS, 0)
      self.assertEqual(CS.steer_limited, limited, i)

  def test_does_not_start_beyond_the_angle_limit(self):
    angle = self._max_angle(70) + 1.
    self.assertFalse(any(self._steers(300, angle=angle, kph=70)))
    self.assertTrue(self._steers(300, angle=angle - 1.2, kph=70)[-1])
    # the EPS does not steer yet, so the driver turned the wheel there: taking over would pull it back to the limit
    self.assertFalse(self._steers(1, angle=angle, kph=70, eps_state=2)[0])

  def test_driver_still_stops_it_at_the_angle_limit(self):
    limit = self._max_angle(70)
    for reason in ({'steeringTorque': 2.35}, {'angle': limit + CautiousSteerParams.MAX_ANGLE_ERROR_DROP + 0.2}):
      self.setUp()
      self._steers(300, kph=70)
      angle = 0.
      for _ in range(800):
        out = self._step(request=2 * limit, angle=angle, kph=70)
        angle = out['SET_ANGLE'] + 0.5
      self.assertEqual(out['TORQUE_FACTOR'], 100)
      self.assertFalse(self._steers(1, **({'angle': angle, 'kph': 70} | reason))[0], reason)

  def test_no_steering_without_request(self):
    CC = structs.CarControl(enabled=True, latActive=False)
    CS = SimpleNamespace(out=structs.CarState(vEgo=20., vEgoRaw=20., steeringAngleDeg=3., gearShifter=self.D), eps_state=3, eps_active=True)
    for _ in range(300):
      _, sends = self.cc.update(CC.as_reader(), structs.CarControlSP(), CS, self.t)
      self.t += 10_000_000
      self.parser.update([(self.t, sends)])
      self.assertEqual((self.parser.vl['LANE_KEEP_ASSIST']['TORQUE_FACTOR'], self.parser.vl['LANE_KEEP_ASSIST']['STATUS']), (0, 2))


class TestPsaCarController(unittest.TestCase):
  def setUp(self):
    CP = CarInterface.get_params(CAR.PSA_PEUGEOT_508, {0: {}, 1: {}, 2: {}}, [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.PSA_PEUGEOT_508, {0: {}, 1: {}, 2: {}}, [], False, False, False)
    self.cc = CarController({Bus.main: 'psa_aee2010_r3', Bus.pt: 'psa_aee2010_r3'}, CP.as_reader(), CP_SP)
    self.parser = CANParser('psa_aee2010_r3', [('LANE_KEEP_ASSIST', float('nan'))], 0)
    self.t = 0

  def _step(self, request=0., angle=0., v_ego=10., eps_state=2, pressed=False):
    CC = structs.CarControl(enabled=True, latActive=True)
    CC.actuators.steeringAngleDeg = request
    CS = SimpleNamespace(out=structs.CarState(vEgo=v_ego, vEgoRaw=v_ego, steeringAngleDeg=angle, steeringPressed=pressed),
                         eps_state=eps_state, eps_active=eps_state == 3)
    _, sends = self.cc.update(CC.as_reader(), structs.CarControlSP(), CS, self.t)
    self.t += 10_000_000
    self.parser.update([(self.t, [s for s in sends if s[0] == 0x3F2])])
    return self.parser.vl['LANE_KEEP_ASSIST']

  def test_activation_sequence(self):
    # the 508 EPS ignores single frame steps, each step is held
    status = [self._step()['STATUS'] for _ in range(60)]
    runs = [1]
    for a, b in zip(status[:-1], status[1:], strict=True):
      if a == b:
        runs[-1] += 1
      else:
        assert (a, b) in ((2, 3), (3, 4), (4, 2)), (a, b)
        runs.append(1)
    self.assertGreaterEqual(min(runs[1:-1]), CarControllerParams.STATUS_STEP)
    self.assertEqual(set(status), {2, 3, 4})

  def test_hold_active_while_authorized(self):
    for _ in range(50):
      self.assertEqual(self._step(eps_state=1)['STATUS'], 4)

  def test_follow_wheel_until_eps_active(self):
    # ramps to the wheel within the rate limit, then stays there whatever openpilot requests
    for i in range(100):
      out = self._step(request=10., angle=3.)
      if i >= 10:
        self.assertAlmostEqual(out['SET_ANGLE'], 3., delta=0.1)
    for _ in range(100):
      out = self._step(request=10., angle=3., eps_state=3)
    self.assertAlmostEqual(out['SET_ANGLE'], 10., delta=0.1)


if __name__ == '__main__':
  unittest.main()
