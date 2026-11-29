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
V_CRUISE_INITIAL_EXPERIMENTAL_MODE = 105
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
# GWM: releasing the gas at least this much above the set speed makes the release speed the new set speed.
GAS_SET_SPEED_MARGIN = 2  # kph
GAS_SET_SPEED_STEP = 5  # kph, the GWM camera's set-speed grid
# GWM MK4: the camera (whose set speed the cluster shows) never goes under 30 km/h. Engaging under ~30 km/h set 20 here
# while the cluster showed 30, and every wheel step after kept the 10 km/h gap (routes 1f7/1f9).
GWM_V_CRUISE_MIN = 30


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
    self.gas_set_speed = CP.brand == "gwm" and not CP.pcmCruise
    self.v_cruise_min = GWM_V_CRUISE_MIN if self.gas_set_speed else V_CRUISE_MIN
    self.gas_override = False

  def should_initialize(self, CS, enabled: bool, enabled_prev: bool, long_active: bool, long_active_prev: bool) -> bool:
    """Whether to (re)initialize the set speed this frame.

    Upstream: the rising edge of carControl.enabled. MADS-lite adds a second engage: lat-only keeps
    `enabled` true, so a detent press from lat-only arms ACC with no `enabled` edge, and the set
    speed would be whatever it was when steering engaged (plus wheel scrolls since) -- engage lat at
    30 km/h, detent at 100 km/h, and ACC brakes toward 30. Re-initialize on the longActive rising
    edge, but only when a setCruise press caused it: longActive also rises when a gas override ends,
    and resetting the set speed to vEgo there would break the normal "overtake, lift, resume".
    A detent pulled with the gas pedal down arms ACC only when the pedal comes up (gasPressedOverride holds
    longActive off), so the window does not run down while the pedal is held: lifting 1 s after the detent
    kept the old set speed (lat-only at 30, detent at 100 -> ACC braked toward 30; full review 2026-11-22).
    """
    if self.lat_only_engage:
      if not long_active and any(b.type == ButtonType.setCruise and b.pressed for b in CS.buttonEvents):
        self.set_press_frames = LONG_ENGAGE_WINDOW
      elif self.set_press_frames > 0 and not CS.gasPressed:
        self.set_press_frames -= 1

    long_engage = self.set_press_frames > 0 and enabled_prev and long_active and not long_active_prev
    if long_active or not enabled:
      self.set_press_frames = 0
    return (enabled and not enabled_prev) or long_engage

  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def update_v_cruise(self, CS, enabled, is_metric):
    # GWM: never remember UNSET as "last set speed" — cancel/available-off would otherwise
    # poison resume with 255 after one extra frame. Other brands: upstream.
    if self.v_cruise_kph != V_CRUISE_UNSET or not self.lat_only_engage:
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
      # Main switch off → clear (upstream). GWM OP_CRUISE: cancel often pulses available off every
      # disengage; wiping here publishes vCruise=255 and loses the previous set speed until initialize
      # runs (and can stick if that edge is missed). Other non-pcm brands keep upstream's clear.
      if not self.lat_only_engage:
        self.v_cruise_kph = V_CRUISE_UNSET
        self.v_cruise_cluster_kph = V_CRUISE_UNSET

  def update_gas_set_speed(self, CS, enabled: bool, long_active: bool, long_active_prev: bool) -> None:
    """Set the max speed with the gas pedal: release it above the set speed and that speed becomes the
    new set speed (never lowered). Only for a press that overrode engaged ACC, not lat-only steering."""
    if not self.gas_set_speed:
      return
    if not enabled or not CS.cruiseState.available:
      self.gas_override = False
      return
    if CS.gasPressed:
      # carControl lags carState by a frame, so the first pressed frame can still show longActive
      if long_active or long_active_prev:
        self.gas_override = True
      return
    if self.gas_override:
      self.gas_override = False
      v_release = round(CS.vEgo * CV.MS_TO_KPH)
      # GWM MK4: the cluster shows the camera's set speed, which only moves in 5 km/h clicks (the carcontroller clicks
      # it up to ours), so land on the camera's grid: nearest multiple of 5.
      v_set = int(v_release / GAS_SET_SPEED_STEP + 0.5) * GAS_SET_SPEED_STEP
      if self.v_cruise_initialized and v_release > self.v_cruise_kph + GAS_SET_SPEED_MARGIN and v_set > self.v_cruise_kph:
        self.v_cruise_kph = float(np.clip(v_set, self.v_cruise_min, V_CRUISE_MAX))
        self.v_cruise_cluster_kph = self.v_cruise_kph

  def _update_v_cruise_non_pcm(self, CS, enabled, is_metric):
    # handle button presses. TODO: this should be in state_control, but a decelCruise press
    # would have the effect of both enabling and changing speed is checked after the state transition
    if not enabled:
      return

    long_press = False
    button_type = None

    v_cruise_delta = 1. if is_metric else IMPERIAL_INCREMENT

    long_released = set()
    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers and not b.pressed:
        if self.button_timers[b.type.raw] > CRUISE_LONG_PRESS:
          long_released.add(b.type.raw)  # end long press; the other button may still be due this frame
          continue
        button_type = b.type.raw
        break
    if button_type is None:
      for k, timer in self.button_timers.items():
        if k not in long_released and timer and timer % CRUISE_LONG_PRESS == 0:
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

    v_cruise_delta = v_cruise_delta * (5 if long_press else 1)
    if long_press and self.v_cruise_kph % v_cruise_delta != 0:  # partial interval
      self.v_cruise_kph = CRUISE_NEAREST_FUNC[button_type](self.v_cruise_kph / v_cruise_delta) * v_cruise_delta
    else:
      self.v_cruise_kph += v_cruise_delta * CRUISE_INTERVAL_SIGN[button_type]

    # If set is pressed while overriding, clip cruise speed to minimum of vEgo
    # Not on GWM: there the wheel DOWN is the camera's -5 step even on the gas, and jumping to vEgo split them (Neon S3)
    if CS.gasPressed and button_type in (ButtonType.decelCruise, ButtonType.setCruise) and not self.gas_set_speed:
      self.v_cruise_kph = max(self.v_cruise_kph, CS.vEgo * CV.MS_TO_KPH)

    self.v_cruise_kph = np.clip(round(self.v_cruise_kph, 1), self.v_cruise_min, V_CRUISE_MAX)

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

  def initialize_v_cruise(self, CS, experimental_mode: bool) -> None:
    # initializing is handled by the PCM
    if self.CP.pcmCruise:
      return

    # GWM MK4 (pcmCruise=False): always init set-speed from vEgo with the camera's 30 kph floor (GWM_V_CRUISE_MIN).
    # Stock openpilot uses 40 (chill) or 105 (experimental) as the *minimum* on engage —
    # with experimental mode that force-floors every city engage to 105 kph. OP_CRUISE
    # owns set-speed from the stalk, so neither floor is appropriate for GWM.
    if self.CP.brand == "gwm":
      initial = self.v_cruise_min
    else:
      initial = V_CRUISE_INITIAL_EXPERIMENTAL_MODE if experimental_mode else V_CRUISE_INITIAL

    def _from_vego() -> int:
      return int(round(np.clip(CS.vEgo * CV.MS_TO_KPH, initial, V_CRUISE_MAX)))

    # GWM engages only on the detent (setCruise): a wheel UP that happens to sit in the engage frame is not a resume,
    # and resuming an old set speed while the camera engaged at the current one split them (Neon S2)
    resume = any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents) and not self.gas_set_speed
    last_ok = (
      self.v_cruise_kph_last != V_CRUISE_UNSET
      and self.v_cruise_min <= self.v_cruise_kph_last <= V_CRUISE_MAX
    )
    if resume and last_ok:
      self.v_cruise_kph = self.v_cruise_kph_last
    else:
      self.v_cruise_kph = _from_vego()

    # Hard guarantee: never leave engage with UNSET/255 (planner + cluster treat as uninit).
    if (not self.v_cruise_initialized or self.v_cruise_kph > V_CRUISE_MAX
        or self.v_cruise_kph < self.v_cruise_min):
      self.v_cruise_kph = _from_vego()

    if self.gas_set_speed:
      # a wheel step still in flight (lat-only scroll right before the detent) must not move the fresh set speed: the
      # camera engages at the current speed and never sees it (Neon S2)
      for state in self.button_change_states.values():
        state["enabled"] = False

    self.v_cruise_cluster_kph = self.v_cruise_kph
