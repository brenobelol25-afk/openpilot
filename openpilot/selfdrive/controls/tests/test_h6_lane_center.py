from types import SimpleNamespace as NS
from openpilot.selfdrive.controls.lib.h6_lane_center import H6LaneCenter, MAX_CURV


def lines(yl, yr):
  return [NS(y=[-5.0]), NS(y=[yl]), NS(y=[yr]), NS(y=[5.0])]


def run(h, n, yl, yr, v=10., probs=(0.9, 0.9, 0.9, 0.9), **kw):
  c = 0.
  for _ in range(n):
    c = h.update(kw.get('lat', True), v, lines(yl, yr), list(probs), kw.get('plan', 0.), kw.get('lc', False), kw.get('blk', False))
  return c


def test_car_left_of_centre_steers_right():
  h = H6LaneCenter()
  c = run(h, 500, -1.35, 1.65)   # lane centre 15 cm right of the car
  assert c > 0                    # openpilot curvature + = to the right (v23 sign fix)
  assert abs(c) <= MAX_CURV


def test_centred_does_nothing():
  h = H6LaneCenter()
  assert abs(run(h, 500, -1.5, 1.5)) < 1e-9


def test_capped_and_symmetric():
  h = H6LaneCenter()
  assert run(h, 5000, -2.0, 1.0, v=3.) == -MAX_CURV  # lane centre 50 cm left: max push left (curvature < 0)


def test_inactive_cases():
  for kw in ({'lat': False}, {'lc': True}, {'blk': True}, {'plan': 0.05}):
    h = H6LaneCenter()
    assert abs(run(h, 300, -1.35, 1.65, **kw)) < 1e-9
  h = H6LaneCenter()
  assert abs(run(h, 300, -1.35, 1.65, probs=(0.9, 0.3, 0.9, 0.9))) < 1e-9
  h = H6LaneCenter()
  assert abs(run(h, 300, -0.5, 0.5)) < 1e-9   # 1 m "lane": not a lane


def test_bleeds_off_without_lines():
  h = H6LaneCenter()
  c1 = run(h, 2000, -1.35, 1.65)
  c2 = run(h, 1500, -1.35, 1.65, probs=(0.9, 0.2, 0.2, 0.9))
  assert abs(c2) < abs(c1) * 0.2


def test_sign_matches_openpilot_steering():
  # latcontrol_angle steers get_steer_from_curvature(-desired_curvature): + curvature -> negative (right) wheel angle.
  # Car left of centre (lines at -1.35/+1.65: centre 15 cm to the right) must therefore get + curvature.
  import math
  from opendbc.car.vehicle_model import VehicleModel
  from opendbc.car.honda.values import CAR
  from opendbc.car.honda.interface import CarInterface
  VM = VehicleModel(CarInterface.get_non_essential_params(CAR.HONDA_CIVIC))
  h = H6LaneCenter()
  c = run(h, 500, -1.35, 1.65)
  assert math.degrees(VM.get_steer_from_curvature(-c, 15., 0.)) < 0  # wheel turns right
