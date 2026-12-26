"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace

from openpilot.cereal import custom, log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import EVENTS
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
      assert events.has(EventNameSP.steeringUnavailable) == self.monitor.unavailable
      # grey in the same frame, whatever the driver or MADS do
      assert self.monitor.not_steering or eps == STEERING
      dropped += [i] * events.has(EventNameSP.steeringDropped)
      restored += [i] * events.has(EventNameSP.steeringRestored)
    return dropped, restored

  def test_slowing_down_and_back(self):
    assert self._start() == ([], [])
    assert self._run(500, REFUSED, 54.) == ([99], [])
    assert self.monitor.unavailable
    assert self._run(20, IDLE, 56.) == ([], [])
    assert self._run(500, STEERING, 56.) == ([], [99])
    assert not self.monitor.unavailable

  def test_short_changes_are_silent(self):
    self._start()
    for _ in range(20):
      assert self._run(90, REFUSED, 54.8) == ([], [])
      assert self._run(90, STEERING, 55.2) == ([], [])
    self._run(300, REFUSED, 54.)
    for _ in range(20):
      assert self._run(90, STEERING, 55.2) == ([], [])
      assert self._run(90, REFUSED, 54.8) == ([], [])
    assert self.monitor.unavailable

  def test_engaged_while_refused(self):
    # shown at once without a drop chime, one chime when it starts to steer
    self.monitor = SteeringMonitor()
    self._run(10, REFUSED, 0., active=False)
    assert self._run(1, REFUSED, 0.) == ([], [])
    assert self.monitor.unavailable
    assert self._run(1000, REFUSED, 30.) == ([], [])
    assert self._run(500, STEERING, 60.) == ([], [99])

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
    assert self._run(500, REFUSED, 54., pressed=True) == ([99], [])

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
    # slowing down: grey at once, the message 1 s later. Back: colour after 0.5 s, the message leaves after 1 s
    self._start()
    self._run(99, REFUSED, 54.)
    assert self.monitor.not_steering and not self.monitor.unavailable
    self._run(1, REFUSED, 54.)
    assert self.monitor.unavailable
    self._run(51, STEERING, 56.)
    assert not self.monitor.not_steering and self.monitor.unavailable

  def test_not_accepted(self):
    self._start()
    assert self._run(500, IDLE) == ([99], [])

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

  def test_other_cars(self):
    # nothing reported, never grey
    self.monitor = SteeringMonitor()
    for _ in range(1000):
      assert self._run(1, STEERING, 0.) == ([], [])
      assert not self.monitor.not_steering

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
