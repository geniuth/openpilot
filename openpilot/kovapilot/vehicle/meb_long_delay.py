"""KOVA geniu 2026-12-21: VW MEB longitudinal actuator delay 0.3 s, the comma 1.0 value (official opendbc VW 0.3).

The carrot MEB tuning in opendbc_repo (volkswagen/interface.py) sets 0.5 s. The owner drove this branch with 0.5 and asked for
0.3 like comma 1.0. It is set here, once per session in card (_kova_start, before CarParams is written for modeld and the
planner), because this branch's opendbc submodule is the maintainer's repository and its pinned commit stays unchanged.
Only longitudinalActuatorDelay changes; radarDelay (0.8) and every other MEB value stay as opendbc sets them.
Users: modeld (the model's action_t input), the longitudinal planner (action_t) and KOVA plannerd (camera reserve).
To go back to 0.5, set MEB_LONGITUDINAL_ACTUATOR_DELAY to None.
KOVA: 폭스바겐 MEB 종방향 지연 0.3초(콤마 1.0 값). opendbc(carrot 0.5) 대신 card 에서 시동마다 한 번 덮어씀. None 이면 opendbc 값 그대로.
"""
from opendbc.car.volkswagen.values import VolkswagenFlags

MEB_LONGITUDINAL_ACTUATOR_DELAY: float | None = 0.3


def meb_long_delay_applies(CP) -> bool:
  return CP.brand == "volkswagen" and bool(CP.flags & VolkswagenFlags.MEB)


def apply_meb_long_delay(CP) -> bool:
  """Set the delay on a VW MEB CarParams builder; returns whether it was changed."""
  if MEB_LONGITUDINAL_ACTUATOR_DELAY is None or not meb_long_delay_applies(CP):
    return False
  CP.longitudinalActuatorDelay = MEB_LONGITUDINAL_ACTUATOR_DELAY
  return True
