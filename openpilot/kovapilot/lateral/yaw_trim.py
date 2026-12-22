"""KOVA kova_yawtrim_1221 (geniu 2026-12-21 '약간 센터로 갈 수 있게 yaw 보정'): a small fixed yaw added to the calibration the model
looks through, so it drives a little further left. / 모델이 보는 yaw에 작은 고정값을 더해 차를 조금 왼쪽(센터)으로.

Drive 000001c2 (2026-12-21): the car sat 6 cm right of the lane centre (14 cm at worst) with lane centering pulling left all along.
Replaying that drive's cameras with +0.2 deg moved the model's curvature by -0.055..-0.064 m/s2 (left) at 92 km/h and the lane lines by
-3 cm at 5 m; -0.2 deg did the opposite.

Only modeld's warp gets the trim. calibrationd learns the yaw from the model's own motion output (cameraOdometry), which sees the trim as
a calibration error and would take it back out over a few drives, so that share (ODOMETRY_GAIN of the trim, from the same replay) is
added back to the published motion. A wrong gain only makes the lasting trim YAW_TRIM_DEG * ODOMETRY_GAIN / (true gain).
"""
import numpy as np

# geniu 2026-12-22 '조향도 공식과 동일하게 바꿔줘': 0.0 = comma 1.0's calibration and odometry unchanged (0.2 from 2026-12-21, measured with
# the open loop MEB steering). KOVA: 0 = 공식과 같음, 0.2 가 전날 값.
YAW_TRIM_DEG = 0.0  # + is left
ODOMETRY_GAIN = 0.15  # 0.11, 0.12, 0.12 and 0.22 in four parts of the drive


def trimmed(device_from_calib_euler: np.ndarray) -> np.ndarray:
  """The calibration (roll, pitch, yaw in rad) for the model's warp."""
  euler = np.array(device_from_calib_euler, dtype=np.float32)
  euler[2] += np.radians(YAW_TRIM_DEG)
  return euler


def untrim_odometry(trans: list[float]) -> list[float]:
  """cameraOdometry.trans as the model would have given it without the trim."""
  a = np.radians(YAW_TRIM_DEG * ODOMETRY_GAIN)
  x, y, z = trans
  return [float(x * np.cos(a) - y * np.sin(a)), float(x * np.sin(a) + y * np.cos(a)), z]
