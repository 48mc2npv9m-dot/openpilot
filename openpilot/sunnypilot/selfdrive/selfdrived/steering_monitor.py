"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL

EventNameSP = custom.OnroadEventSP.EventName

DEBOUNCE_FRAMES = int(1.0 / DT_CTRL)
# a firm grip makes the EPS refuse for ~1.6 s, the driver knows that openpilot let go
HANDS_FRAMES = int(2.0 / DT_CTRL)
# below this a refusal is the EPS's own minimum speed, it lets go at 54-55 km/h and takes over at 55-56 km/h
LOW_SPEED = 57. * CV.KPH_TO_MS


class SteeringMonitor:
  """Tells when the car does not steer: not_steering at once for the screen, the events only after a debounce"""
  def __init__(self):
    self.not_steering = False
    self.unavailable = False
    self.active_prev = False
    self.not_steering_frames = 0
    self.steering_frames = 0
    self.hands_frames = 0

  def update(self, CS, CS_SP, active: bool, events_sp) -> None:
    self.not_steering = not_steering = CS_SP.steeringRefused or CS_SP.steeringIdle
    low_speed = CS_SP.steeringRefused and CS.vEgo < LOW_SPEED

    self.hands_frames = HANDS_FRAMES if CS.steeringPressed else max(self.hands_frames - 1, 0)

    if not active:
      self.unavailable = False
      self.not_steering_frames = 0
      self.steering_frames = 0
    elif not self.active_prev:
      # it did not steer before either, show it without a sound
      self.unavailable = CS_SP.steeringRefused
    else:
      self.steering_frames = 0 if not_steering else self.steering_frames + 1
      waiting = self.hands_frames > 0 and not low_speed
      self.not_steering_frames = self.not_steering_frames + 1 if not_steering and not waiting else 0

      if not self.unavailable and self.not_steering_frames >= DEBOUNCE_FRAMES:
        self.unavailable = True
        events_sp.add(EventNameSP.steeringDropped)
      elif self.unavailable and self.steering_frames >= DEBOUNCE_FRAMES:
        self.unavailable = False
        events_sp.add(EventNameSP.steeringRestored)

    if self.unavailable:
      events_sp.add(EventNameSP.steeringUnavailable)
    self.active_prev = active
