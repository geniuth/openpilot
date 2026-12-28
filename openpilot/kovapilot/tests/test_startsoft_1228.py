"""KOVA kova_startsoft_1228 (janpoo 2026-12-28 14:39:27 message 1586981891133808651 '1. A', the parent's 14:36 message
1586981173047861379 1.): the creep after a stand in one go even when the car jumps (ⓒ), the start from a stand in two steps (ⓐ) and
the creep's 'lead moves' by the same number's place (ⓑ) - Hyundai / Kia CAN-FD with openpilot longitudinal and a radar only.
The car of these closed loops (log 00000869, kova_stopsmooth_1228 RESULT 0-2, kova_stopcarrot_1228 RESULT 2-2): a first order lag on
the plan, off a stand only `hold_s` after the plan asks over `hill` with the stop off, then the jump - 0 -> `jump_kmh` in 0.2 s (the log:
1.9 km/h, aEgo +1.6 to +2.3), the plan again after it. It cannot tell how big the jump of a real car is (the car's own, unknown).
KOVA: 튀어도 한 번에 목표 ±0.3 m(ⓒ)·서 있는 동안 +0.15 두 단 출발(ⓐ)·다가감 끝 앞차 움직임은 같은 번호 자리 0.5 m(ⓑ) 새 시험 — 옛 시험 손 0.
"""
from math import exp
from pathlib import Path

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.tests import test_jamfix_1223 as jf
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.kovapilot.tests.model_leads import model_lead, no_model_leads
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
JUMP_S, JUMP_KMH = 0.2, 1.9  # the log's jump: 0 -> 1.9 km/h in 0.2 s (KOVA: 기록 튐)
OP = Path(__file__).resolve().parents[2]


def drive(level=P.moreRelaxed, *, stand=9.0, seconds=20.0, jump_kmh=4.2, tau=0.3, k=0.0, hill=0.0, hold_s=1.0, lead=None, CP=None,
          model=None):
  """Closed loop, 20 Hz: the planner with LaunchRuntime on a Hyundai CAN-FD car with a radar (jf.car_params), standing `stand` m
  behind a standing radar lead the model sees (track 7001, the model saying stop; model(t, v) -> (stop, accel, speed 10 s ahead)).
  The car as the module text; radar k: vLead off by aEgo x k. Rows per frame: t, v, acar, d, a, stop, why, creep, end, fcw."""
  CP = jf.car_params() if CP is None else CP
  model = (lambda t, v: (True, 0.02, 2.0)) if model is None else model
  planner, runtime = LongitudinalPlanner(CP), LaunchRuntime(CP)
  lead = (lambda t: {"track": 7001, "x": stand, "v": 0.0}) if lead is None else lead
  sm = lg.Inputs(planner_inputs(vEgo=0.0, vCruise=60.0, standstill=True, gearShifter="drive"))
  sm["carControl"].enabled = True
  sm["selfdriveState"].active = True
  sm["carState"].cruiseState.enabled = True
  sm["carControl"].cruiseControl.cancel = True
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  v = x = a_plan = a_car = go_for = 0.0
  jump_t = None
  a_p = jump_kmh / 3.6 / JUMP_S  # the jump: 0 -> jump_kmh in JUMP_S, then the plan again (KOVA: 0.2초에 그 속도로 튀 뒤 계획대로)
  alpha = 1.0 - exp(-DT_MDL / tau)
  rows = []
  for i in range(int(round(seconds / DT_MDL))):
    t = i * DT_MDL
    now = lg.T0 + i * lg.DT_NS
    sm.logMonoTime.update(dict.fromkeys(sm, now))
    sm["selfdriveState"].personality = level
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.standstill = v, a_car, v < 0.01
    cs.gasPressed = cs.brakePressed = False
    cs.gearShifter = "drive"
    cs.buttonEvents = []
    ld = lead(t)
    lg.set_lead(sm, ld, x, v)
    if ld is not None and k:
      sm["radarState"].leadOne.vLead = sm["radarState"].leadOne.vLeadK = ld["v"] + a_car * k
    lg.set_model(sm, *model(t, v), v=v)
    d = None if ld is None else ld["x"] - x
    if d is not None and ld.get("radar", True):
      model_lead(sm["modelV2"], d=d + sc.RADAR_TO_CAMERA, v=ld["v"], a=0.0, prob=0.9)
    else:
      no_model_leads(sm["modelV2"])
    runtime.select(level)
    planner.update(sm, launch=runtime, now_ns=now)
    a, stop = float(planner.output_a_target), bool(planner.output_should_stop)
    creep = planner.kova_stand_creep
    rows.append({"t": round(t, 3), "v": v, "acar": a_car, "d": d, "a": a, "stop": stop, "why": creep.reason, "creep": creep.active,
                 "end": creep.ending, "fcw": bool(planner.fcw)})
    cmd = (min(a, -0.5) if v > 0.0 else min(a, 0.0)) if stop else a
    if v <= 0.0:
      go_for = go_for + DT_MDL if (cmd > hill and not stop) else 0.0
      if go_for < hold_s - 1e-9:
        cmd = min(cmd, 0.0)
      elif jump_kmh > 0.0 and jump_t is None:
        jump_t = 0.0
    a_plan += alpha * (cmd - a_plan)
    extra = 0.0
    if jump_t is not None:
      extra = a_p if jump_t < JUMP_S - 1e-9 else 0.0
      jump_t += DT_MDL
    a_car = a_plan + extra
    if v <= 0.0 and a_car < 0.0:
      a_car = a_plan = 0.0
    v = max(0.0, v + a_car * DT_MDL)
    if v == 0.0:
      a_plan = a_car = max(a_car, 0.0) if cmd > 0.0 else 0.0
      if cmd <= 0.0:
        jump_t = None
    x += v * DT_MDL
  return rows


def starts(rows):
  return sum(1 for i, r in enumerate(rows) if r["why"] == "start" and (i == 0 or rows[i - 1]["why"] != "start"))


def stand_of(level):
  return sc.creep_target(level) + 5.5  # the log's 07:58:47: 9.0 m on 'more relaxed' (3.5 m) - 5.5 m to go


# --- ⓒ ------------------------------------------------------------------------------------------------------------------

def test_c_the_numbers():
  """The safe door 6 km/h, the old door 3 km/h as it is, the end ramp's distance: 4.2 km/h 1.65 m, 6 km/h 3.19 m (from 0); from -0.5
  at 1 m/s 1.0 m; standing 0. KOVA: 안전 문 시속 6 km·옛 문 3 km 그대로·끝 램프로 서는 거리."""
  assert sc.CREEP_SAFE_SPEED == pytest.approx(6.0 / 3.6) and sc.CREEP_SPEED == pytest.approx(3.0 / 3.6)
  assert sc.creep_stop_m(4.2 / 3.6, 0.0) == pytest.approx(1.65, abs=0.01)
  assert sc.creep_stop_m(6.0 / 3.6, 0.0) == pytest.approx(3.19, abs=0.01)
  assert sc.creep_stop_m(1.0, -0.5) == pytest.approx(1.0) and sc.creep_stop_m(0.0, -0.2) == 0.0
  assert sc.creep_stop_m(0.75, 0.3) == pytest.approx(sc.creep_stop_m(0.75, 0.0))
  assert sc.creep_stop_m(0.1, 0.0) == pytest.approx(2.0 / 3.0 * 0.1 * (2.0 * 0.1) ** 0.5, rel=1e-6)  # stands on the ramp: 2/3 v t
  src = (OP / "kovapilot/longitudinal/stand_creep.py").read_text()
  assert "kova_startsoft_1228" in src and "14:39:27" in src


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("jump_kmh", [1.9, 4.2])
@pytest.mark.parametrize("tau", [0.15, 0.3, 0.45])
@pytest.mark.parametrize("over", [2.5, 5.5])
def test_c_a_jump_creeps_in_one_go(level, jump_kmh, tau, over):
  """Standing 2.5 / 5.5 m over the target (the log's #14 08:01:41 / #12 07:58:47), the car jumping to 1.9 / 4.2 km/h: one creep,
  standing at the target +-0.3 m, never nearer than the target - 0.3 m, under 6 km/h, no FCW (before: the 3 km/h door ended it and it
  went again). KOVA: 튀어도 한 번."""
  target = sc.creep_target(level)
  rows = drive(level, stand=target + over, jump_kmh=jump_kmh, tau=tau)
  ds = [r["d"] for r in rows if r["d"] is not None]
  assert starts(rows) == 1, [(r["t"], r["why"]) for r in rows if r["why"].startswith(("start", "end"))][:8]
  assert abs(rows[-1]["d"] - target) <= 0.3 and min(ds) >= target - 0.3, (rows[-1]["d"], min(ds))
  assert max(r["v"] for r in rows) < sc.CREEP_SAFE_SPEED and not any(r["fcw"] for r in rows)


@pytest.mark.parametrize("level", [P.standard, P.moreRelaxed])
def test_c_under_3_kmh_as_before(level, monkeypatch):
  """No jump (the creep stays under 3 km/h): the same frames as with the old door (CREEP_SAFE_SPEED at CREEP_SPEED - the stop distance
  door then never comes first). KOVA: 시속 3 km 밑은 옛 문과 장마다 같음."""
  rows = drive(level, stand=stand_of(level), jump_kmh=0.0)
  monkeypatch.setattr(sc, "CREEP_SAFE_SPEED", sc.CREEP_SPEED)
  old = drive(level, stand=stand_of(level), jump_kmh=0.0)
  assert [(r["a"], r["v"], r["why"]) for r in rows] == [(r["a"], r["v"], r["why"]) for r in old]
  assert max(r["v"] for r in rows) < sc.CREEP_SPEED


@pytest.mark.parametrize("level", [P.standard, P.moreRelaxed])
def test_c_no_room_at_the_old_door_as_before(level, monkeypatch):
  """Standing 1.5 m over the target, the car jumping to 4.2 km/h: at 3 km/h there is no room to ramp in (the end ramp's distance + 0.5 s
  of our speed + 0.3 m) - the same frames as the old door. KOVA: 옛 문에서 여유가 없으면 장마다 지금과 같음."""
  stand = sc.creep_target(level) + 1.5
  rows = drive(level, stand=stand, jump_kmh=4.2)
  monkeypatch.setattr(sc, "CREEP_SAFE_SPEED", sc.CREEP_SPEED)
  old = drive(level, stand=stand, jump_kmh=4.2)
  assert [(r["a"], r["v"], r["why"]) for r in rows] == [(r["a"], r["v"], r["why"]) for r in old]
  assert any(r["why"] == "end: speed" for r in rows)


def test_c_a_hard_jump_ends_as_before(monkeypatch):
  """A jump to 7 km/h (past 6 km/h within 0.1 s at its acceleration): the creep ends by speed at the old door, the same frames as
  before. KOVA: 0.1초 안에 6 km 를 넘을 튐은 옛 문에서 지금과 장마다 같이 끝."""
  rows = drive(P.moreRelaxed, stand=9.0, jump_kmh=7.0)
  monkeypatch.setattr(sc, "CREEP_SAFE_SPEED", sc.CREEP_SPEED)
  old = drive(P.moreRelaxed, stand=9.0, jump_kmh=7.0)
  assert [(r["a"], r["v"], r["why"]) for r in rows] == [(r["a"], r["v"], r["why"]) for r in old]
  k = next(i for i, r in enumerate(rows) if r["v"] >= sc.CREEP_SPEED)
  assert rows[k - 1]["creep"] and rows[k]["why"] == "end: speed" and rows[k]["end"]
