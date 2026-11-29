"""Set the max speed with the gas pedal (GWM, openpilot long): release the pedal above the set speed and
the set speed becomes the speed you released at, rounded to the nearest 5 km/h (the GWM camera grid). Drives VCruiseHelper the way card.py does."""
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import VCruiseHelper, GAS_SET_SPEED_MARGIN, V_CRUISE_MAX, V_CRUISE_MIN

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type


def _cp(brand="gwm", pcm_cruise=False):
  return car.CarParams(brand=brand, pcmCruise=pcm_cruise)


class CardSim:
  def __init__(self, CP):
    self.h = VCruiseHelper(CP)
    self.enabled_prev = False
    self.long_prev = False
    self.CS_prev = car.CarState()

  def step(self, kph, enabled, long_active, gas=False, n=1, buttons=()):
    for _ in range(n):
      CS = car.CarState(vEgo=kph * CV.KPH_TO_MS, gasPressed=gas, cruiseState={"available": True})
      CS.buttonEvents = [ButtonEvent(type=t, pressed=p) for t, p in buttons]
      self.h.update_v_cruise(CS, enabled, is_metric=True)
      self.h.update_gas_set_speed(CS, enabled, long_active, self.long_prev)
      if self.h.should_initialize(CS, enabled, self.enabled_prev, long_active, self.long_prev):
        self.h.initialize_v_cruise(self.CS_prev, False)
      self.enabled_prev, self.long_prev, self.CS_prev = enabled, long_active, CS
    return self.h.v_cruise_kph


def _engaged_at(sim, kph):
  sim.step(kph, False, False)
  return sim.step(kph, True, True, n=10)


def _press_gas(sim, kph):
  sim.step(kph, True, True, gas=True)  # first frame: carControl still has longActive
  return sim.step(kph, True, False, gas=True, n=50)


def test_release_above_set_speed_raises_it():
  sim = CardSim(_cp())
  assert _engaged_at(sim, 80) == 80
  _press_gas(sim, 97.4)
  assert sim.step(97.4, True, False) == 95  # pedal up: nearest 5 (the camera's set-speed grid)
  assert sim.step(97.4, True, True, n=10) == 95


def test_release_lands_on_the_camera_grid():
  for v_release, v_set in ((83, 85), (88, 90), (91.4, 90), (103, 105)):
    sim = CardSim(_cp())
    _engaged_at(sim, 80)
    _press_gas(sim, v_release)
    assert sim.step(v_release, True, False) == v_set, v_release


def test_set_speed_unchanged_while_the_pedal_is_down():
  sim = CardSim(_cp())
  _engaged_at(sim, 80)
  assert _press_gas(sim, 110) == 80


def test_small_overshoot_keeps_the_set_speed():
  sim = CardSim(_cp())
  _engaged_at(sim, 80)
  _press_gas(sim, 80 + GAS_SET_SPEED_MARGIN)
  assert sim.step(80 + GAS_SET_SPEED_MARGIN, True, False) == 80


def test_never_lowers_the_set_speed():
  sim = CardSim(_cp())
  _engaged_at(sim, 100)
  sim.step(100, True, True, buttons=[(ButtonType.accelCruise, True)])
  sim.step(100, True, True, buttons=[(ButtonType.accelCruise, False)])
  _press_gas(sim, 60)
  assert sim.step(60, True, False) == 101


def test_clipped_to_max():
  sim = CardSim(_cp())
  _engaged_at(sim, 120)
  _press_gas(sim, 170)
  assert sim.step(170, True, False) == V_CRUISE_MAX


def test_gas_in_lat_only_does_nothing():
  # MADS lat-only: no ACC to override, the set speed waits for the detent
  sim = CardSim(_cp())
  _engaged_at(sim, 80)
  sim.step(80, True, False, n=50)  # brake: ACC off, lateral stays
  sim.step(110, True, False, gas=True, n=50)
  assert sim.step(110, True, False) == 80


def test_disengage_on_the_gas_does_nothing():
  sim = CardSim(_cp())
  _engaged_at(sim, 80)
  _press_gas(sim, 110)
  sim.step(110, False, False, gas=True)
  assert sim.step(110, False, False) == 80


def test_other_brands_unchanged():
  sim = CardSim(_cp(brand="toyota"))
  _engaged_at(sim, 80)
  _press_gas(sim, 110)
  assert sim.step(110, True, False) == 80


def test_long_press_release_does_not_eat_the_other_buttons_step():
  # GWM MK4 stretches each wheel click into a 54-frame long press. UP then DOWN: the UP press ends on the same frame
  # the DOWN press reaches CRUISE_LONG_PRESS; both steps must apply (was: the release returned early, DOWN lost).
  sim = CardSim(_cp())
  assert _engaged_at(sim, 60) == 60
  sim.step(60, True, True, buttons=((ButtonType.accelCruise, True),))
  sim.step(60, True, True, n=3)
  sim.step(60, True, True, buttons=((ButtonType.decelCruise, True),))
  sim.step(60, True, True, n=47)  # UP stepped +5 at timer 50
  sim.step(60, True, True, n=2)
  assert sim.step(60, True, True, buttons=((ButtonType.accelCruise, False),)) == 60  # UP ends (timer 54), DOWN due (timer 50): 65 - 5


def _wheel_down(sim, kph):
  # one wheel click: carstate stretches it into a 54-frame long press (one 5 km/h step)
  sim.step(kph, True, True, buttons=[(ButtonType.decelCruise, True)])
  sim.step(kph, True, True, n=53)
  return sim.step(kph, True, True, buttons=[(ButtonType.decelCruise, False)])


def test_engage_under_30_sets_the_camera_floor():
  # routes 1f7/1f9: engaging at 14 km/h set 20 while the camera and the cluster showed 30
  sim = CardSim(_cp())
  assert _engaged_at(sim, 14) == 30


def test_wheel_down_stops_at_the_camera_floor():
  sim = CardSim(_cp())
  assert _engaged_at(sim, 35) == 35
  assert _wheel_down(sim, 35) == 30
  assert _wheel_down(sim, 35) == 30


def test_other_brands_keep_the_upstream_floor():
  sim = CardSim(_cp(brand="toyota"))
  assert _engaged_at(sim, 50) == 50
  for _ in range(10):
    _wheel_down(sim, 50)
  assert sim.h.v_cruise_kph == V_CRUISE_MIN


def test_mk3_stock_cruise_keeps_the_upstream_floor():
  assert VCruiseHelper(_cp(pcm_cruise=True)).v_cruise_min == V_CRUISE_MIN


def test_wheel_up_on_the_engage_frame_is_not_a_resume():
  # Neon S2: the camera engages at the current speed; resuming the last session's 100 split them
  sim = CardSim(_cp())
  _engaged_at(sim, 100)
  sim.step(40, False, False, n=5)
  sim.step(40, False, False, buttons=[(ButtonType.accelCruise, True)])
  assert sim.step(40, True, True) == 40


def test_wheel_step_in_flight_at_the_detent_does_not_move_the_new_set_speed():
  # Neon S2: lat-only scroll, detent 0.1 s later; the long press crossing after the engage stepped 50 -> 45
  sim = CardSim(_cp())
  sim.step(50, True, False, n=5)
  sim.step(50, True, False, buttons=[(ButtonType.decelCruise, True)])
  sim.step(50, True, False, n=10)
  sim.step(50, True, False, buttons=[(ButtonType.setCruise, True)])
  sim.step(50, True, True, n=60)
  assert sim.step(50, True, True, buttons=[(ButtonType.decelCruise, False)]) == 50


def test_wheel_down_on_the_gas_steps_down_like_the_camera():
  # Neon S3: upstream's SET/- on the gas jumps to vEgo (73); the camera steps 60 -> 55
  sim = CardSim(_cp())
  _engaged_at(sim, 60)
  sim.step(73, True, True, gas=True, buttons=[(ButtonType.decelCruise, True)])
  assert sim.step(73, True, False, gas=True, n=53) == 55
