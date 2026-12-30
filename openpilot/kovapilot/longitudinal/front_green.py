"""KOVA kova_tlgreen_1230 (janpoo 12/30 07:36:09 'master-jh 에 반영해줘 실제로 반영된 코드를 근거로 주행해볼께'): the front green light
start - which cars, the setting, the frontgreend process switch, and the launch's part in plannerd:
- the cars: FRONT_GREEN_CARS (the one list) with the Hyundai / Kia CAN-FD go cap (stop_go_available: radar, openpilot longitudinal).
- the setting FRONT_GREEN_KEY 'Front green light start', on by default; off: frontgreend sends nothing and the launch is as before.
- FrontGreenPath: the frozen mc4.py mc_one()'s 'path + color' at the model's 20 Hz: while the detector's green start (frontgreend,
  kovaFrontGreen, not older than FRESH_NS) is on, the model's 10 s path (modelV2.position.x[-1]) over PATH_M for PATH_S, counted
  from PATH_EARLY_S before the green start came on at the earliest, standing.
launch_runtime gives the launch (launch_profile.LaunchProfile._lead_go_inputs) front_green = that and first in line (meb_lead_go.first_in_line)
and not just after the model switched (NEW_MODEL_NS); the launch starts the car on it where it starts following a departing lead.
KOVA: 맨 앞 초록불 출발 — 대상 차(아이오닉 9 · 현대·기아 CAN-FD 출발 묶음), 설정(기본 켬), frontgreend 를 띄우는 문, plannerd 의 길+색(얼린 mc4 mc_one 꼴).
"""
from collections import deque
from math import isfinite

from openpilot.kovapilot.longitudinal.stop_go import stop_go_available

FRONT_GREEN_SERVICE = "kovaFrontGreen"
FRONT_GREEN_PROCESS = "frontgreend"
FRONT_GREEN_KEY = "cruise.front_green_go"
FRONT_GREEN_CARS = ("HYUNDAI_IONIQ_9",)   # janpoo's plan 12/30 07:49 ① A (no answer: A) - the one place to change. KOVA: 대상 차 한 곳
FRESH_NS = 200_000_000                    # the detector's message older than this: no green start
PATH_M = 25.0                             # mc4.py mc_one(): x10 > 25.0
PATH_S = 0.5                              # for 0.5 s
PATH_EARLY_S = 0.5                        # counted from 0.5 s before the green start came on
SETTING_READ_NS = 1_000_000_000           # the setting read every second


def front_green_car(CP) -> bool:
  """the car the front green light start is for (CarParams; None: no)."""
  try:
    return CP is not None and CP.carFingerprint in FRONT_GREEN_CARS and stop_go_available(CP)
  except Exception:
    return False


def front_green_process(started: bool, params, CP) -> bool:
  """process_config: frontgreend runs onroad on the cars it is for (the setting is read inside)."""
  return started and front_green_car(CP)


def read_front_green_saved(params) -> int:
  """the saved FRONT_GREEN_KEY (0 off, 1 on, the default when not saved); never raises: the error value 0 then."""
  try:
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[FRONT_GREEN_KEY]
    return value if type(value) is int and value in (0, 1) else 0
  except Exception:
    return 0


def read_front_green(params, CP) -> bool:
  """the setting as the car runs it (car_effective - off on other cars or when not saved on); never raises: off then."""
  try:
    from openpilot.kovapilot.config.kova_params import bundled_setting
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    from openpilot.kovapilot.config.setting_conditions import car_effective
    return car_effective(bundled_setting(FRONT_GREEN_KEY), kova_values(params), CP, params) == 1
  except Exception:
    return False


class FrontGreenSetting:
  """read_front_green on the first call, then every SETTING_READ_NS."""
  def __init__(self, params, CP):
    self.params, self.CP = params, CP
    self.read_ns: int | None = None
    self.on = False

  def update(self, now_ns: int) -> bool:
    if self.read_ns is None or now_ns - self.read_ns >= SETTING_READ_NS:
      self.read_ns = now_ns
      self.on = read_front_green(self.params, self.CP)
    return self.on


class FrontGreenPath:
  """mc4.py mc_one()'s path + color one model frame at a time (update), on the standing model frames: ok = x10 > PATH_M and the frame
  at or after (the green start's on - PATH_EARLY_S); a run of ok frames held PATH_S at a frame from the on, while that green start is
  on, is the start."""
  def __init__(self):
    self.frames: deque = deque(maxlen=100)  # (t s, x10 > PATH_M) of the standing model frames, oldest first

  def reset(self) -> None:
    self.frames.clear()

  def update(self, t_s: float, x10: float, standing: bool, go: bool, go_on_s: float | None) -> bool:
    if not standing:
      self.frames.clear()
      return False
    self.frames.append((t_s, isfinite(x10) and x10 > PATH_M))
    if not go or go_on_s is None or t_s < go_on_s:
      return False
    start = None
    for t, ok in reversed(self.frames):
      if not ok or t < go_on_s - PATH_EARLY_S - 1e-6:
        break
      start = t
    return start is not None and self.frames[-1][1] and t_s - start >= PATH_S - 1e-6


class FrontGreenInput:
  """plannerd: the detector's latest message (conflated socket outside the SubMaster - its checks stay as they are) while the setting is
  on. poll(now_ns) -> (KovaFrontGreen, logMonoTime) or None (setting off, nothing yet, or a broken message)."""
  def __init__(self, params, CP, sock=None):
    import openpilot.cereal.messaging as messaging
    self.setting = FrontGreenSetting(params, CP)
    self.sock = sock if sock is not None else messaging.sub_sock(FRONT_GREEN_SERVICE, conflate=True)
    self.last = None

  def poll(self, now_ns: int):
    import openpilot.cereal.messaging as messaging
    try:
      msg = messaging.recv_one_or_none(self.sock)
      if msg is not None:
        self.last = (msg.kovaFrontGreen, msg.logMonoTime)
    except Exception:
      self.last = None
    return self.last if self.setting.update(now_ns) else None


def green_message(front_green, now_ns: int):
  """(go on, its on time s) of a fresh detector message; (False, None) when none, older than FRESH_NS or not decoded."""
  if front_green is None:
    return False, None
  msg, mono = front_green
  try:
    if not 0 <= now_ns - mono <= FRESH_NS or not msg.go:
      return False, None
    return True, msg.goOnNanos * 1e-9 if msg.goOnNanos else None
  except Exception:
    return False, None
