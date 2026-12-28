"""h6-flex-v19: gentle lane-centering trim for the Haval H6 port.

With openpilot steering, the car sat 11-18 cm left of the lane centre in town (route e081295ed7, 11-61 km/h,
both lane lines confident) while the same camera read ~0 cm when the driver drove -- so it is not the mount,
it is where the 1.0 model + EPS settle. This adds a small curvature trim that pulls the car back towards the
middle: a proportional part on the filtered offset plus a slow integral, capped to a lateral accel the driver
can't feel (|curvature| <= 0.0012 rad/m, ~0.12 m/s2 at 36 km/h). It only acts on clear, straight-ish lanes,
never during lane changes or with a blinker on, and bleeds off when the lines are lost.

h6-flex-v23: SIGN FIX (see update()). Route 00000011 (v22): the trim sat at its cap pushing the wrong way, car up to
+59 cm left at 77 km/h (min 37-44, on the left line) and -30 cm right in town (min 33-36).

h6-flex-v22: routes 0000000c/0000000d (v21) still sat +12 cm left on straights with openpilot vs +2 cm with the
driver: the model steers back to its own spot against the trim, so the integral ran out. More integral room and
a quicker correction; the curvature cap (what the driver could feel) is unchanged.
"""
import numpy as np

DT = 0.01                 # controlsd runs at 100 Hz
T_CORRECT = 3.0           # s: time to close the offset (v22: 4.0 -> 3.0)
KP = 0.5                  # share of the filtered offset applied directly
KI = 0.15                 # 1/s: integral build-up (v22: 0.10 -> 0.15)
I_MAX = 0.50              # m: max integral (v22 0.60, v23 0.50)
LEAK_TAU = 5.0            # s: integral bleed when the lanes are not usable
FILTER_TAU = 1.0          # s
MAX_CURV = 0.0012         # rad/m
MIN_V, MAX_V = 3.0, 35.0  # m/s
MIN_PROB = 0.7
LANE_W = (2.6, 4.2)       # m
MAX_PLAN_CURV = 0.02      # rad/m: leave real turns to the model


class H6LaneCenter:
  def __init__(self):
    self.e_f = 0.0
    self.i = 0.0
    self.offset = 0.0  # last raw offset, for logging/tests (m, + = car left of centre)

  def reset(self):
    self.e_f = 0.0
    self.i = 0.0

  def _usable(self, lane_lines, probs, v_ego, plan_curv, lane_change, blinker):
    if lane_change or blinker or not (MIN_V <= v_ego <= MAX_V) or abs(plan_curv) > MAX_PLAN_CURV:
      return None
    if len(lane_lines) < 3 or len(probs) < 3 or min(probs[1], probs[2]) < MIN_PROB:
      return None
    if len(lane_lines[1].y) == 0 or len(lane_lines[2].y) == 0:
      return None
    yl, yr = float(lane_lines[1].y[0]), float(lane_lines[2].y[0])
    if not (LANE_W[0] <= yr - yl <= LANE_W[1]):
      return None
    return (yl + yr) / 2.0  # model y is + to the right: > 0 means the lane centre is right of the car

  def update(self, lat_active, v_ego, lane_lines, probs, plan_curv, lane_change, blinker):
    if not lat_active:
      self.reset()
      return 0.0
    e = self._usable(lane_lines, probs, v_ego, plan_curv, lane_change, blinker)
    if e is None:
      self.e_f *= 1.0 - DT / FILTER_TAU
      self.i *= 1.0 - DT / LEAK_TAU
    else:
      self.offset = e
      self.e_f += (e - self.e_f) * DT / FILTER_TAU
      self.i = float(np.clip(self.i + KI * self.e_f * DT, -I_MAX, I_MAX))
    u = KP * self.e_f + self.i                      # metres to move right
    v = max(v_ego, MIN_V)
    # openpilot's curvature is + to the RIGHT (latcontrol_angle steers with -desired_curvature; on a left lane change
    # with steeringAngleDeg > 0, model and actuator curvature are < 0 in 99% of samples). v19-v22 had this negated, so
    # the trim pushed the car away from the centre and its integral ran to the cap -- the v22 left/right wander.
    curv = 2.0 * u / (T_CORRECT ** 2 * v ** 2)
    return float(np.clip(curv, -MAX_CURV, MAX_CURV))
