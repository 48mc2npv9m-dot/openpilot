"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import random
from types import SimpleNamespace

from openpilot.cereal import custom, log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import EVENTS, Events
from openpilot.selfdrive.ui.soundd import sound_list
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP, EVENTS_SP, ET
from openpilot.sunnypilot.selfdrive.selfdrived.steering_monitor import SteeringMonitor

AudibleAlert = log.SelfdriveState.AudibleAlert
EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
REFUSED, IDLE, STEERING = (True, False), (False, True), (False, False)


class TestSteeringMonitor(OpenpilotTestCase):
  def _start(self, eps=STEERING, kph=70.):
    self.monitor = SteeringMonitor()
    self._run(10, eps, kph, active=False)
    return self._run(300, eps, kph)

  def _run(self, frames, eps, kph=70., pressed=False, active=True, limited=False):
    """returns the frames with a drop chime and a restore chime"""
    dropped, restored = [], []
    for i in range(frames):
      events = EventsSP()
      CS = SimpleNamespace(vEgo=kph / 3.6, steeringPressed=pressed)
      self.monitor.update(CS, SimpleNamespace(steeringRefused=eps[0], steeringIdle=eps[1], steeringLimited=limited), active, events)
      # the message leaves after 1 s of steering, before the chime
      self.message = events.has(EventNameSP.steeringUnavailable)
      assert self.message == (self.monitor.unavailable and self.monitor.steering_frames < 100)
      # grey in the same frame, whatever the driver or MADS do
      assert self.monitor.not_steering or eps == STEERING
      dropped += [i] * events.has(EventNameSP.steeringDropped)
      restored += [i] * events.has(EventNameSP.steeringRestored)
    return dropped, restored

  def test_slowing_down_and_back(self):
    assert self._start() == ([], [])
    assert self._run(500, REFUSED, 54.) == ([199], [])
    assert self.monitor.unavailable
    assert self._run(20, IDLE, 56.) == ([], [])
    assert self._run(500, STEERING, 56.) == ([], [299])
    assert not self.monitor.unavailable

  def test_short_changes_are_silent(self):
    self._start()
    for _ in range(20):
      assert self._run(190, REFUSED, 54.8) == ([], [])
      assert self._run(90, STEERING, 55.2) == ([], [])
    self._run(300, REFUSED, 54.)
    for _ in range(20):
      assert self._run(290, STEERING, 55.2) == ([], [])
      assert self._run(90, REFUSED, 54.8) == ([], [])
    assert self.monitor.unavailable

  def test_one_pair_in_10_seconds(self):
    # refused for 2.5 s, steering for 3.5 s, and so on
    self._start()
    chimes = []
    for i in range(40):
      for start, frames, eps in ((0, 250, REFUSED), (250, 350, STEERING)):
        dropped, restored = self._run(frames, eps, 55.)
        chimes += [(600 * i + start + f, name) for name, x in (("drop", dropped), ("restore", restored)) for f in x]
    assert [c[1] for c in chimes] == ["drop", "restore"] * (len(chimes) // 2)
    drops = [t for t, name in chimes if name == "drop"]
    assert len(drops) == 20 and min(b - a for a, b in zip(drops[:-1], drops[1:], strict=True)) >= 1000

  def test_late_drop_chime(self):
    # the second drop within 10 s: the message comes at once, the chime when the 10 s are over
    self._start()
    assert self._run(250, REFUSED, 54.) == ([199], [])
    assert self._run(310, STEERING, 56.) == ([], [299])
    assert self._run(200, REFUSED, 54.) == ([], [])
    assert self.message
    assert self._run(1000, REFUSED, 54.) == ([439], [])
    assert self._run(500, STEERING, 56.) == ([], [299])

  def test_last_chime_is_right(self):
    # whatever happens: 10 s later the last chime agrees with the car
    rng = random.Random(0)
    self._start()
    for _ in range(100):
      last = "restore"
      for eps, frames in [(rng.choice((REFUSED, IDLE, STEERING)), rng.randrange(1, 600)) for _ in range(10)] + [(rng.choice((REFUSED, STEERING)), 1300)]:
        dropped, restored = self._run(frames, eps, 55.)
        assert len(dropped) + len(restored) <= 1 or frames > 299
        for name, x in (("drop", dropped), ("restore", restored)):
          last = name if x else last
      assert last == ("restore" if eps == STEERING else "drop")
      self._run(1300, STEERING, 60.)

  def test_engaged_while_refused(self):
    # shown at once without a drop chime, one chime when it starts to steer
    self.monitor = SteeringMonitor()
    self._run(10, REFUSED, 0., active=False)
    assert self._run(1, REFUSED, 0.) == ([], [])
    assert self.monitor.unavailable
    assert self._run(1000, REFUSED, 30.) == ([], [])
    assert self._run(500, STEERING, 60.) == ([], [299])

  def test_disengaged(self):
    self._start()
    self._run(300, REFUSED, 50.)
    assert self._run(300, REFUSED, 50., active=False) == ([], [])
    assert not self.monitor.unavailable

  def test_hands(self):
    # the refusal after a firm grip is silent at speed, a lasting one is not
    self._start()
    assert self._run(500, REFUSED, pressed=True) == ([], [])
    assert self._run(170, REFUSED) == ([], [])
    assert self._run(500, STEERING) == ([], [])
    self._run(100, REFUSED, pressed=True)
    assert self._run(500, REFUSED) == ([298], [])
    # hands do not hide the minimum speed
    self._start()
    assert self._run(500, REFUSED, 54., pressed=True) == ([199], [])

  def test_screen(self):
    self._start()
    # hands at speed: grey from the first frame, no chime or message
    for eps in (IDLE, REFUSED):
      assert not self.monitor.not_steering
      assert self._run(1, eps, 90., pressed=True) == ([], [])
      assert self.monitor.not_steering and not self.monitor.unavailable
      # the colour is back after 0.5 s of steering
      assert self._run(50, STEERING, 90.) == ([], [])
      assert self.monitor.not_steering
      self._run(1, STEERING, 90.)
      assert not self.monitor.not_steering
    # an interruption starts the 0.5 s again
    for _ in range(5):
      self._run(1, IDLE, 90., pressed=True)
      self._run(50, STEERING, 90.)
      assert self.monitor.not_steering
    # slowing down: grey at once, the message 2 s later. Back: colour after 0.5 s, the message leaves after 1 s
    self._start()
    self._run(199, REFUSED, 54.)
    assert self.monitor.not_steering and not self.message
    self._run(1, REFUSED, 54.)
    assert self.message
    self._run(51, STEERING, 56.)
    assert not self.monitor.not_steering and self.message
    self._run(50, STEERING, 56.)
    assert not self.message
    # not steering again before the restore chime: the message is back at once
    self._run(1, REFUSED, 55.)
    assert self.message

  def test_not_accepted(self):
    self._start()
    assert self._run(500, IDLE) == ([199], [])

  def test_limited(self):
    self._start()
    self._run(29, STEERING, limited=True)
    assert not self.monitor.limited
    self._run(1, STEERING)
    self._run(29, STEERING, limited=True)
    assert not self.monitor.limited
    self._run(1, STEERING, limited=True)
    assert self.monitor.limited
    self._run(1, STEERING)
    assert not self.monitor.limited
    self._run(100, STEERING, active=False, limited=True)
    assert not self.monitor.limited
    # with its own sound, and it does not end the engagement
    assert set(EVENTS[EventName.steerSaturated]) == {ET.WARNING}
    alert = EVENTS[EventName.steerSaturated][ET.WARNING]
    assert alert.alert_text_2.lower() == "turn exceeds steering limit"
    assert alert.audible_alert == AudibleAlert.promptRepeat

  def test_no_limit_warning_while_refused(self):
    # selfdrived adds steerSaturated by itself: only shown while the EPS does not refuse
    for eps, limited, from_selfdrived, shown in ((REFUSED, False, True, False), (REFUSED, True, True, False), (REFUSED, True, False, False),
                                                (REFUSED, False, False, False), (STEERING, False, True, True), (STEERING, True, True, True),
                                                (STEERING, True, False, True), (STEERING, False, False, False), (IDLE, False, True, True)):
      self._start()
      self._run(50, eps, 40., limited=limited)
      events = Events()
      events.add(EventName.gasPressedOverride)
      if from_selfdrived:
        events.add(EventName.steerSaturated)
      self.monitor.update_saturated(SimpleNamespace(steeringRefused=eps[0], steeringIdle=eps[1], steeringLimited=limited), events)
      assert events.names.count(EventName.steerSaturated) == shown, (eps, limited, from_selfdrived)
      assert events.has(EventName.gasPressedOverride)

  def test_message_in_a_turn_below_the_minimum_speed(self):
    # a sharp turn at 40 km/h, selfdrived wants to warn in every frame: the driver has to see that there is no steering
    self._start()
    AM, args = AlertManager(), [None, SimpleNamespace(vEgo=40 / 3.6), None, True, 0, None]
    for frame in range(600):
      events, events_sp = Events(), EventsSP()
      events.add(EventName.steerSaturated)
      CS_SP = SimpleNamespace(steeringRefused=True, steeringIdle=False, steeringLimited=False)
      self.monitor.update(SimpleNamespace(vEgo=40 / 3.6, steeringPressed=False), CS_SP, True, events_sp)
      self.monitor.update_saturated(CS_SP, events)
      AM.add_many(frame, events.create_alerts([ET.WARNING], args) + events_sp.create_alerts([ET.WARNING], args))
      AM.process_alerts(frame, set())
      assert AM.current_alert.alert_text_1 == ("Steering unavailable below 55 km/h" if frame >= 199 else ""), frame

  def test_other_cars(self):
    # nothing reported, never grey
    self.monitor = SteeringMonitor()
    for _ in range(1000):
      assert self._run(1, STEERING, 0.) == ([], [])
      assert not self.monitor.not_steering
    # and their limit warning stays
    events = Events()
    events.add(EventName.steerSaturated)
    self.monitor.update_saturated(SimpleNamespace(steeringRefused=False, steeringIdle=False, steeringLimited=False), events)
    assert events.has(EventName.steerSaturated)

  def test_message_while_overriding(self):
    # the driver's hands or gas pedal add an empty alert, the message stays
    CS = SimpleNamespace(vEgo=40 / 3.6)
    for name, override in ((EventName.steerOverride, ET.OVERRIDE_LATERAL), (EventName.gasPressedOverride, ET.OVERRIDE_LONGITUDINAL)):
      AM = AlertManager()
      for frame in range(300):
        events, events_sp = Events(), EventsSP()
        events_sp.add(EventNameSP.steeringUnavailable)
        if frame % 100 >= 50:
          events.add(name)
        types, args = [ET.PERMANENT, override, ET.WARNING], [None, CS, None, True, 0, None]
        AM.add_many(frame, events.create_alerts(types, args) + events_sp.create_alerts(types, args))
        AM.process_alerts(frame, set())
        assert AM.current_alert.alert_text_1 == "Steering unavailable below 55 km/h", (name, frame)

  def test_alerts(self):
    def alert(name, kph, metric=True):
      a = EVENTS_SP[name][ET.WARNING]
      return a(None, SimpleNamespace(vEgo=kph / 3.6), None, metric, 0, None) if callable(a) else a
    for name in (EventNameSP.steeringUnavailable, EventNameSP.steeringDropped):
      assert alert(name, 54.).alert_text_1 == "Steering unavailable below 55 km/h"
      assert alert(name, 54., False).alert_text_1 == "Steering unavailable below 35 mph"
      assert alert(name, 90.).alert_text_1 == "Steering unavailable"
    chimes = [sound_list[alert(n, 54.).audible_alert][1] for n in (EventNameSP.steeringDropped, EventNameSP.steeringRestored)]
    assert chimes == [2, 1]
    # none of them may change the engagement
    for name in (EventNameSP.steeringUnavailable, EventNameSP.steeringDropped, EventNameSP.steeringRestored):
      assert set(EVENTS_SP[name]) == {ET.WARNING}
