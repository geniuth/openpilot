import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

from opendbc.car.kova_auto_cruise_speed import DEFAULT_KPH, no_lead_min_kph  # KOVA kova_lowspeedlead_1220
from openpilot.kovapilot.config.kova_params import AUTO_CRUISE_KEY, KovaParamsError
from openpilot.kovapilot.config.kova_params_cache import cached_values

# KOVA kova_lowspeedlead_1220 (janpoo 2026-12-20 16:48:27 글 1584115250754617357 'B로 하고 이부분은 현대기아에도
# 동일하게 적용해줘', 17:00:02 글 1584118165875458091 '시속 몇 이상부터 켤지는 사용자 설정으로 빼자', 17:16:39 'B 가 좋을것
# 같은데?', 17:26:50 글 1584124912447127553 '승인'):
# '앞차 없이 켜는 속도' (km/h) under the automatic cruise: the one rule of opendbc/car/kova_auto_cruise_speed.py.
# KOVA kova_lowspeedlead_1220: 자동 크루즈 아래 '앞차 없이 켜는 속도'(기본 25, 0~40 5 단위).
AUTO_CRUISE_NO_LEAD_SPEED_KEY = "engagement.auto_cruise_no_lead_speed"


def read_auto_cruise(params, store=None) -> bool:
  """engagement.auto_cruise (automatic cruise, formerly the automatic engagement).

  card asks every 0.1 s and selfdrived every second: the catalog and the saved values are read again only when their
  files changed (kova_params_cache.py, kova_cpu50_1202). store (kova_cpuopt4_1207): values already read for this pass
  (OnceValues), else this Params' cache."""
  try:
    return (cached_values(params) if store is None else store).values()[AUTO_CRUISE_KEY] == 1
  except (KovaParamsError, RuntimeError, OSError):
    return False


def read_auto_cruise_no_lead_speed(params, store=None) -> float:
  """KOVA kova_lowspeedlead_1220: engagement.auto_cruise_no_lead_speed (km/h) - below it comma turns the automatic cruise on by
  itself only while it sees a lead (0: whatever the speed and the lead). Read like read_auto_cruise (card every 0.1 s, the
  runtime with it); DEFAULT_KPH (25) when it cannot be read or is not one of the choices, never 0.
  KOVA: 못 읽거나 고를 값이 아니면 25."""
  try:
    value = (cached_values(params) if store is None else store).values()[AUTO_CRUISE_NO_LEAD_SPEED_KEY]
  except (KovaParamsError, RuntimeError, KeyError, OSError):
    return DEFAULT_KPH
  return no_lead_min_kph(value)


def status_path() -> Path:
  from openpilot.common.hardware.hw import Paths
  return Path(Paths.shm_path()) / f"kova-auto-cruise{os.getenv('OPENPILOT_PREFIX', '')}.json"


def read_auto_engage_status() -> dict | None:
  try:
    value = json.loads(status_path().read_text())
  except FileNotFoundError:
    return None
  if not isinstance(value, dict) or type(value.get("session")) is not int:
    raise ValueError("invalid auto-cruise session")
  return value


def applied_auto_engage(pid: int | None, now_ns: int) -> dict | None:
  if pid is None:
    return None
  try:
    status = read_auto_engage_status()
  except (OSError, ValueError):
    return None
  if (status is None or status.get("pid") != pid or type(status.get("time")) is not int or
      not 0 <= now_ns - status["time"] <= 2_000_000_000 or type(status.get("value")) is not int or status["value"] not in (0, 1)):
    return None
  allowed = ("preparing", "waiting", "awaitingAuthority", "active", "paused", "manualRequired", "unsupported", "off")
  if any(status.get(key) not in allowed for key in ("lateral", "longitudinal")):
    return None
  return {key: status[key] for key in ("value", "lateral", "longitudinal")}


def publish_auto_engage_status(session: int, now_ns: int, requested: bool, lateral: str, longitudinal: str) -> None:
  path = status_path()
  with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as stream:
    temporary = Path(stream.name)
    try:
      json.dump({"session": session, "pid": os.getpid(), "time": now_ns, "value": int(requested),
                 "lateral": lateral, "longitudinal": longitudinal}, stream)
      stream.flush()
      temporary.replace(path)
    finally:
      temporary.unlink(missing_ok=True)
