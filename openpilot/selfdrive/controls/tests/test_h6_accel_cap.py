from openpilot.common.constants import CV
from opendbc.car.interfaces import ACCEL_MAX
from openpilot.selfdrive.controls.lib.h6_accel_cap import h6_max_accel


def test_town_launch_unchanged():
  assert h6_max_accel(0.) == ACCEL_MAX


def test_softer_at_speed():
  # h6-flex-v21: route ac05687abc asked 2.0 m/s2 at 60-100 km/h when a lead pulled away
  assert h6_max_accel(60 * CV.KPH_TO_MS) <= 1.0
  assert h6_max_accel(80 * CV.KPH_TO_MS) <= 0.7
  assert h6_max_accel(120 * CV.KPH_TO_MS) <= 0.55


def test_monotonic_and_positive():
  vals = [h6_max_accel(v * CV.KPH_TO_MS) for v in range(0, 140, 5)]
  assert all(a >= b for a, b in zip(vals, vals[1:]))
  assert min(vals) > 0.3
