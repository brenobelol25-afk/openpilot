import numpy as np

from opendbc.car.interfaces import ACCEL_MAX
from openpilot.common.constants import CV

# h6-flex-v21: softer resumes at speed (lead pulls away, or catching up to the set speed), every personality.
# Route ac05687abc: the plan asked up to 2.0 m/s2 at 60-100 km/h (87:53 resume 77->90 km/h at 0.6-0.9).
# Upper bound only -- braking is never touched. Stock-ACC-like at highway speed, unchanged in town launches.
H6_ACCEL_MAX_BP = [0., 40. * CV.KPH_TO_MS, 60. * CV.KPH_TO_MS, 80. * CV.KPH_TO_MS, 100. * CV.KPH_TO_MS]
H6_ACCEL_MAX_V = [ACCEL_MAX, 1.4, 1.0, 0.7, 0.55]


def h6_max_accel(v_ego: float) -> float:
  return float(np.interp(v_ego, H6_ACCEL_MAX_BP, H6_ACCEL_MAX_V))
