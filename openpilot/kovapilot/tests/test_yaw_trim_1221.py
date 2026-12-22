"""KOVA kova_yawtrim_1221: the model's yaw trim and calibrationd (kovapilot/lateral/yaw_trim.py). KOVA: yaw 보정 시험."""
import numpy as np
import pytest

from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.kovapilot.lateral import yaw_trim
from openpilot.selfdrive.locationd import calibrationd

TRUE_YAW = np.radians(1.07)
TRIM_DEG = 0.2  # the trim these tests run with
TRIM = np.radians(TRIM_DEG)


def test_off_is_the_official_path():
  assert yaw_trim.YAW_TRIM_DEG == 0.0
  rpy = [0.001, 0.02, float(TRUE_YAW)]
  assert np.array_equal(yaw_trim.trimmed(rpy), np.array(rpy, dtype=np.float32))
  trans = [25.123, -0.4567, 0.089]
  assert yaw_trim.untrim_odometry(trans) == trans


@pytest.fixture
def trim(monkeypatch):
  monkeypatch.setattr(yaw_trim, "YAW_TRIM_DEG", TRIM_DEG)


def test_only_yaw_changes_and_the_input_is_kept(trim):
  rpy = np.array([0.001, 0.02, TRUE_YAW], dtype=np.float32)
  out = yaw_trim.trimmed(rpy)
  assert out[:2] == pytest.approx(rpy[:2]) and out[2] - rpy[2] == pytest.approx(TRIM, abs=1e-7)
  assert rpy[2] == pytest.approx(TRUE_YAW)


def test_the_trim_looks_further_right(trim):
  # the middle of the model's picture moves right in the camera picture: the road seems turned left, the model steers left
  K = DEVICE_CAMERAS[("mici", "os04c10")].narrow_road.intrinsics
  def middle(rpy):
    p = get_warp_matrix(rpy, K, False) @ np.array([256., 47.6, 1.])
    return p[0] / p[2]
  rpy = np.array([0., 0., TRUE_YAW], dtype=np.float32)
  assert middle(yaw_trim.trimmed(rpy)) - middle(rpy) == pytest.approx(K[0, 0] * TRIM, rel=0.05)


@pytest.fixture(autouse=True)
def short_blocks(monkeypatch):
  monkeypatch.setattr(calibrationd, "BLOCK_SIZE", 4)  # the same learning in fewer frames


def drive(true_gain, compensate, blocks=1500):
  """calibrationd fed by a model whose motion output shows true_gain of a yaw error; the yaw it ends with, in deg."""
  c = calibrationd.Calibrator(param_put=False)
  c.reset(np.array([0., 0., TRUE_YAW]), 50)
  c.old_rpy_weight = 0.
  for _ in range(blocks * calibrationd.BLOCK_SIZE):
    seen = -true_gain * (c.get_smooth_rpy()[2] + TRIM - TRUE_YAW)
    trans = [25. * np.cos(seen), 25. * np.sin(seen), 0.]
    c.handle_v_ego(25.)
    c.handle_cam_odom(yaw_trim.untrim_odometry(trans) if compensate else trans, [0.] * 3, [0.] * 3, [0.01] * 3, [0., 0., 1.22], [0.01] * 3)
  return np.degrees(c.rpy[2])


def test_calibration_would_take_the_trim_back(trim):
  assert drive(yaw_trim.ODOMETRY_GAIN, False, 800) < 1.07 - 0.5 * yaw_trim.YAW_TRIM_DEG


@pytest.mark.parametrize("true_gain", [0.1, yaw_trim.ODOMETRY_GAIN, 0.3])
def test_the_trim_lasts_and_stays_small(trim, true_gain):
  lasting = drive(true_gain, True) + yaw_trim.YAW_TRIM_DEG - 1.07
  assert lasting == pytest.approx(yaw_trim.YAW_TRIM_DEG * yaw_trim.ODOMETRY_GAIN / true_gain, abs=0.03)
  assert 0. < lasting < 0.35
