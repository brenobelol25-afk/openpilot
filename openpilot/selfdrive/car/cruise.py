import math
import numpy as np

from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.mads_h6 import uses_h6_mads


# WARNING: this value was determined based on the model's training distribution,
#          model predictions above this speed can be unpredictable
# V_CRUISE's are in kph
V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255
V_CRUISE_INITIAL = 40
IMPERIAL_INCREMENT = round(CV.MPH_TO_KPH, 1)  # round here to avoid rounding errors incrementing set speed

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
CRUISE_LONG_PRESS = 50
CRUISE_NEAREST_FUNC = {
  ButtonType.accelCruise: math.ceil,
  ButtonType.decelCruise: math.floor,
}
CRUISE_INTERVAL_SIGN = {
  ButtonType.accelCruise: +1,
  ButtonType.decelCruise: -1,
}
# MADS-lite: how long a setCruise press stays eligible to be the cause of a longActive rising edge.
# The press reaches card at frame N, selfdrived/controlsd act on it, and longActive comes back on
# carControl a frame or two later; 0.5 s absorbs socket skew without matching an unrelated edge.
LONG_ENGAGE_WINDOW = int(0.5 / DT_CTRL)


class VCruiseHelper:
  def __init__(self, CP):
    self.CP = CP
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.v_cruise_kph_last = 0
    self.button_timers = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0}
    self.button_change_states = {btn: {"standstill": False, "enabled": False} for btn in self.button_timers}
    self.lat_only_engage = uses_h6_mads(CP)
    self.set_press_frames = 0

  def should_initialize(self, CS, enabled: bool, enabled_prev: bool, long_active: bool, long_active_prev: bool) -> bool:
    """Whether to (re)initialize the set speed this frame.

    Upstream: the rising edge of carControl.enabled. MADS-lite adds a second engage: lat-only keeps
    `enabled` true, so a detent press from lat-only arms ACC with no `enabled` edge, and the set
    speed would be whatever it was when steering engaged (plus wheel scrolls since) -- engage lat at
    30 km/h, detent at 100 km/h, and ACC brakes toward 30. Re-initialize on the longActive rising
    edge, but only when a setCruise press caused it: longActive also rises when a gas override ends,
    and resetting the set speed to vEgo there would break the normal "overtake, lift, resume".
    """
    if self.lat_only_engage:
      if not long_active and any(b.type == ButtonType.setCruise and b.pressed for b in CS.buttonEvents):
        self.set_press_frames = LONG_ENGAGE_WINDOW
      elif self.set_press_frames > 0:
        self.set_press_frames -= 1

    long_engage = self.set_press_frames > 0 and enabled_prev and long_active and not long_active_prev
    if long_active or not enabled:
      self.set_press_frames = 0
    return (enabled and not enabled_prev) or long_engage

  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def update_v_cruise(self, CS, enabled, is_metric):
    # Never remember UNSET as "last set speed" — cancel/available-off would otherwise
    # poison resume with 255 after one extra frame.
    if self.v_cruise_kph != V_CRUISE_UNSET:
      self.v_cruise_kph_last = self.v_cruise_kph

    if CS.cruiseState.available:
      if not self.CP.pcmCruise:
        # if stock cruise is completely disabled, then we can use our own set speed logic
        self._update_v_cruise_non_pcm(CS, enabled, is_metric)
        self.v_cruise_cluster_kph = self.v_cruise_kph
        self.update_button_timers(CS, enabled)
      else:
        self.v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
        self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
        if CS.cruiseState.speed == 0:
          self.v_cruise_kph = V_CRUISE_UNSET
          self.v_cruise_cluster_kph = V_CRUISE_UNSET
        elif CS.cruiseState.speed == -1:
          self.v_cruise_kph = -1
          self.v_cruise_cluster_kph = -1
    else:
      # pcmCruise: main switch off → clear. non-pcm (OP_CRUISE): cancel often pulses
      # available off every disengage; wiping here publishes vCruise=255 and loses the
      # previous set speed until initialize runs (and can stick if that edge is missed).
      if self.CP.pcmCruise:
        self.v_cruise_kph = V_CRUISE_UNSET
        self.v_cruise_cluster_kph = V_CRUISE_UNSET

  def _update_v_cruise_non_pcm(self, CS, enabled, is_metric):
    # handle button presses. TODO: this should be in state_control, but a decelCruise press
    # would have the effect of both enabling and changing speed is checked after the state transition
    if not enabled:
      return

    # h6-flex-v5: on the H6 the car keeps its own set speed from the same wheel buttons (5 km/h steps,
    # shown to the driver), even while openpilot drives the ACC. Our own button logic diverged from it
    # (imperial 8 km/h steps: car 50 vs openpilot 64 on route bc618b0ea3, so it kept accelerating).
    # Follow the car's number whenever it has one.
    if uses_h6_mads(self.CP):
      car_set_kph = CS.cruiseState.speed * CV.MS_TO_KPH
      if V_CRUISE_MIN <= car_set_kph <= V_CRUISE_MAX:
        self.v_cruise_kph = float(round(car_set_kph))
        return

    long_press = False
    button_type = None

    v_cruise_delta = 1. if is_metric else IMPERIAL_INCREMENT

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers and not b.pressed:
        if self.button_timers[b.type.raw] > CRUISE_LONG_PRESS:
          return  # end long press
        button_type = b.type.raw
        break
    else:
      for k, timer in self.button_timers.items():
        if timer and timer % CRUISE_LONG_PRESS == 0:
          button_type = k
          long_press = True
          break

    if button_type is None:
      return

    # Don't adjust speed when pressing resume to exit standstill
    cruise_standstill = self.button_change_states[button_type]["standstill"] or CS.cruiseState.standstill
    if button_type == ButtonType.accelCruise and cruise_standstill:
      return

    # Don't adjust speed if we've enabled since the button was depressed (some ports enable on rising edge)
    if not self.button_change_states[button_type]["enabled"]:
      return

    if uses_h6_mads(self.CP):
      # h6-flex-v15: only reached when the car has no set speed of its own (camera ACC in standby). Step like the
      # car does: 5 km/h per press, snapping to the 5 km/h grid (68 -> 70), so the number matches once it resumes.
      v_cruise_delta = 5.
      long_press = True
    else:
      v_cruise_delta = v_cruise_delta * (5 if long_press else 1)
    if long_press and self.v_cruise_kph % v_cruise_delta != 0:  # partial interval
      self.v_cruise_kph = CRUISE_NEAREST_FUNC[button_type](self.v_cruise_kph / v_cruise_delta) * v_cruise_delta
    else:
      self.v_cruise_kph += v_cruise_delta * CRUISE_INTERVAL_SIGN[button_type]

    # If set is pressed while overriding, clip cruise speed to minimum of vEgo
    if CS.gasPressed and button_type in (ButtonType.decelCruise, ButtonType.setCruise):
      self.v_cruise_kph = max(self.v_cruise_kph, CS.vEgo * CV.MS_TO_KPH)

    self.v_cruise_kph = np.clip(round(self.v_cruise_kph, 1), V_CRUISE_MIN, V_CRUISE_MAX)

  def update_button_timers(self, CS, enabled):
    # increment timer for buttons still pressed
    for k in self.button_timers:
      if self.button_timers[k] > 0:
        self.button_timers[k] += 1

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers:
        # Start/end timer and store current state on change of button pressed
        self.button_timers[b.type.raw] = 1 if b.pressed else 0
        self.button_change_states[b.type.raw] = {"standstill": CS.cruiseState.standstill, "enabled": enabled}

  def initialize_v_cruise(self, CS, initial_speed: int) -> None:
    # initializing is handled by the PCM
    if self.CP.pcmCruise:
      return

    if self.CP.brand == "gwm":
      # GWM MK4 (pcmCruise=False): init set-speed from vEgo with a 20 kph floor (OP_CRUISE owns set-speed from the
      # stalk, so the stock initial-speed floor would force every city engage up to it).
      initial = 20

      def _from_vego() -> int:
        return int(round(np.clip(CS.vEgo * CV.MS_TO_KPH, initial, V_CRUISE_MAX)))

      resume = any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents)
      last_ok = self.v_cruise_kph_last != V_CRUISE_UNSET and V_CRUISE_MIN <= self.v_cruise_kph_last <= V_CRUISE_MAX
      self.v_cruise_kph = self.v_cruise_kph_last if (resume and last_ok) else _from_vego()

      # Hard guarantee: never leave engage with UNSET/255 (planner + cluster treat as uninit).
      if not self.v_cruise_initialized or self.v_cruise_kph > V_CRUISE_MAX or self.v_cruise_kph < V_CRUISE_MIN:
        self.v_cruise_kph = _from_vego()
    elif any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents) and self.v_cruise_initialized:
      self.v_cruise_kph = self.v_cruise_kph_last
    else:
      self.v_cruise_kph = int(round(np.clip(max(CS.vEgo * CV.MS_TO_KPH, initial_speed), V_CRUISE_INITIAL, V_CRUISE_MAX)))

    self.v_cruise_cluster_kph = self.v_cruise_kph
