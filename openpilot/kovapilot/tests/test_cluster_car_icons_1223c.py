"""KOVA kova_caricons_1223c (janpoo 12/23 17:59:13 글 1585220225354178623 '주변 차량이 아예 안나온다 … 사용자 설정으로 네모상자인 경우에만
보여주고 어떤 모양으로 표시할건지 선택해서 반영되게 … 운전자가 바꿔서 적용하고 나오는걸로', 18:11:40 글 1585223357798813769 '주변 차량이
나오긴하는데 네모다. 우선 수정해줘 A' = applied while driving; white box default 4, gray box default 0): the two app settings
engagement.cluster_white_box_icon / engagement.cluster_gray_box_icon - their definitions (11 choices = DBC VAL_ 354), the condition
clusterCarIcons (one judgement, config/setting_conditions.py), the off value row, the reader, card handing them to the controller
that has them every 0.1 s (a change while driving reaches it at the next pass), the panda flag still every start whatever the
settings, other cars and controllers untouched, the app help and the docs. New tests only.
KOVA kova_caricons_1223c: 계기판 네모 그림 설정 둘 새 시험(정의·DBC 번호·조건·끔 값 줄·읽기·card → 컨트롤러·주행 중 다음 읽기·다른 차 손 0)."""
import re
from pathlib import Path
from types import SimpleNamespace

import opendbc
from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai  # the module, not its classes (pytest would collect them here)
from opendbc.car.hyundai.values import CAR
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import KovaParamsError, load_bundled_catalog
from openpilot.kovapilot.vehicle.cluster_car_icons import (FLAG, GRAY_BOX_ICON_DEFAULT, GRAY_BOX_ICON_KEY, WHITE_BOX_ICON_DEFAULT,
                                                           WHITE_BOX_ICON_KEY, apply_cluster_car_icons, cluster_car_icons_available,
                                                           read_cluster_car_icons)
from openpilot.selfdrive.car import card

REPO = Path(__file__).parents[3]
KEYS = (WHITE_BOX_ICON_KEY, GRAY_BOX_ICON_KEY)
OPTIONS = [0, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]


class Store:
  def __init__(self, values=None, error=None):
    self._values, self._error = values, error

  def values(self):
    if self._error is not None:
      raise self._error
    return dict(self._values)


def _settings():
  return {s["key"]: s for s in load_bundled_catalog()["settings"]}


def _ioniq9_cp(side_cells=True):
  fingerprint = test_hyundai.TestHyundaiFingerprint._ioniq9_fingerprint()
  cam = CanBus(None, fingerprint).CAM
  if side_cells:
    fingerprint[cam][0x162] = 32
  else:
    fingerprint[cam].pop(0x162, None)
  return CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, test_hyundai.TestHyundaiFingerprint._ioniq9_fw(), False, False, False)


def _sorento_cp():
  return CarInterface.get_params(CAR.KIA_SORENTO, gen_empty_fingerprint(), [], False, False, False)


def test_definitions():
  settings = _settings()
  # KOVA kova_caricons_1223c: 126 and 127 - engagement.hill_rollback_hold (kova_stopgo3_1223, pushed first) is at 125
  for key, order, default in ((WHITE_BOX_ICON_KEY, 126, 4), (GRAY_BOX_ICON_KEY, 127, 0)):
    s = settings[key]
    assert (s["groupId"], s["order"], s["type"], s["options"], s["defaultValue"], s["offValue"], s["errorValue"]) == (
      "engagement", order, "enum", OPTIONS, default, 0, 0), key
    assert (s["applyPolicy"], s["applyTiming"], s["savePolicy"], s["access"], s["risk"]) == (
      "immediate", "immediate", "anytime", "readWrite", "display"), key
    assert s["readers"] == ["openpilot.kovapilot.vehicle.cluster_car_icons"], key
    assert [d["condition"] for d in s["dependencies"]] == ["clusterCarIcons"], key
    assert sorted(s["optionTitles"], key=int) == [str(o) for o in OPTIONS], key
    assert all(set(t) == {"ko", "en"} for t in s["optionTitles"].values()), key
    assert s["optionTitles"]["0"]["ko"].startswith("네모 그대로"), key
    for words in ("네모", "바로 적용", "주행 중", "차마다 다를 수", "네모 그대로", "CAN FD 각도 조향"):
      assert words in s["description"]["ko"], (key, words)
  # KOVA kova_caricons_1223c: the names janpoo 12/23 19:22:45 글 1585241244572061909 → 19:31 (white = lead car, gray = surrounding cars)
  assert settings[WHITE_BOX_ICON_KEY]["statusTitle"]["ko"] == "계기판 차량 표시 모양 (앞차)"
  assert settings[GRAY_BOX_ICON_KEY]["statusTitle"]["ko"] == "계기판 차량 표시 모양 (주변 차)"
  assert (WHITE_BOX_ICON_DEFAULT, GRAY_BOX_ICON_DEFAULT) == (4, 0)
  assert "clusterCarIcons" in {c["id"] for c in load_bundled_catalog()["conditions"]}
  orders = [s["order"] for s in settings.values() if s["groupId"] == "engagement"]
  assert len(orders) == len(set(orders))


def test_choices_are_the_dbc_pictures():
  # the numbers are the DBC VAL_ 354 LEAD names (3 gray car ... 12 white motorcycle); 1-2 boxes and 13-14 cones are not offered
  dbc = (Path(opendbc.__file__).parent / "dbc/generator/hyundai/hyundai_canfd.dbc").read_text()
  line = next(x for x in dbc.splitlines() if x.startswith("VAL_ 354 LEAD "))
  names = {int(n): t for n, t in re.findall(r'(\d+) "([^"]+)"', line)}
  assert (names[0], names[1], names[2], names[13], names[14]) == ("HIDDEN", "GRAY BOX", "WHITE BOX", "DARK CONE", "ORANGE CONE")
  for key in KEYS:
    titles = _settings()[key]["optionTitles"]
    for number in OPTIONS[1:]:
      assert titles[str(number)]["en"].replace(" (default)", "").upper() == names[number], (key, number)


def test_condition_one_judgement():
  ioniq9 = _ioniq9_cp()
  facts = sc.car_facts(ioniq9)
  assert facts.cluster_car_icons is True and sc.cluster_car_icons_capable(ioniq9) == cluster_car_icons_available(ioniq9)
  states = sc.condition_states(facts, release_branch=False, longitudinal_saved=False, disengage_on_accelerator=False)
  assert states["clusterCarIcons"] == sc.MET
  for cp in (_sorento_cp(), _ioniq9_cp(side_cells=False)):
    states = sc.condition_states(sc.car_facts(cp), release_branch=False, longitudinal_saved=False, disengage_on_accelerator=False)
    assert states["clusterCarIcons"] == sc.UNSUPPORTED, cp.carFingerprint
  assert sc.condition_states(None, release_branch=False, longitudinal_saved=False,
                             disengage_on_accelerator=False)["clusterCarIcons"] == sc.UNKNOWN


def test_off_value_row_is_off():
  from openpilot.kovapilot.gateway import runtime_states
  for key in KEYS:
    setting = _settings()[key]
    row = {**setting, "availability": "available", "applyStatus": "available", "applyState": "applied",
           "dependencies": [{**d, "state": "met"} for d in setting["dependencies"]]}
    assert runtime_states.row_state({**row, "value": 0, "appliedValue": 0}) == "off", key
    for value in OPTIONS[1:]:
      assert runtime_states.row_state({**row, "value": value, "appliedValue": value}) == "active", (key, value)
    rows = [{**row, "value": 0}]
    runtime_states.add_runtime_states(rows)
    assert rows[0]["runtimeStates"] == [{"title": setting["statusTitle"], "state": "off"}], key


def test_reader():
  assert read_cluster_car_icons(Store({})) == (4, 0)  # not saved yet: the defaults
  assert read_cluster_car_icons(Store({WHITE_BOX_ICON_KEY: 6, GRAY_BOX_ICON_KEY: 3})) == (6, 3)
  for odd in (1, 2, 13, 14, 30, -1, True, None, "4", 4.0):
    assert read_cluster_car_icons(Store({WHITE_BOX_ICON_KEY: odd, GRAY_BOX_ICON_KEY: odd})) == (0, 0), odd
  for error in (KovaParamsError("x"), RuntimeError("x"), OSError("x")):
    assert read_cluster_car_icons(Store(error=error)) == (0, 0)


def test_card_sets_the_controller_that_has_them():
  c = object.__new__(card.Car)
  controller, _, _ = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(0)  # the Hyundai controller: both, default 0
  assert (controller.cluster_white_icon, controller.cluster_gray_icon) == (0, 0)
  c.CI = SimpleNamespace(CC=controller)
  for values, got in (({}, (4, 0)), ({WHITE_BOX_ICON_KEY: 12, GRAY_BOX_ICON_KEY: 11}, (12, 11)),
                      ({WHITE_BOX_ICON_KEY: 0, GRAY_BOX_ICON_KEY: 0}, (0, 0)), ({WHITE_BOX_ICON_KEY: 13, GRAY_BOX_ICON_KEY: 5}, (0, 5))):
    c._update_cluster_car_icons(Store(values))
    assert (controller.cluster_white_icon, controller.cluster_gray_icon) == got, values
  for other in (SimpleNamespace(), SimpleNamespace(cluster_white_icon=7)):  # other brands (or half of it): untouched
    before = dict(vars(other))
    c.CI = SimpleNamespace(CC=other)
    c._update_cluster_car_icons(Store({WHITE_BOX_ICON_KEY: 4}))
    assert vars(other) == before
  c.CI = SimpleNamespace()  # no controller
  c._update_cluster_car_icons(Store({}))


def test_change_while_driving_reaches_the_controller_at_the_next_pass(monkeypatch):
  # the real params_thread loop (one pass, then 0.1 s): a change saved between two passes reaches the controller at the next one
  c = object.__new__(card.Car)
  controller = SimpleNamespace(cluster_white_icon=0, cluster_gray_icon=0)
  c.CI = SimpleNamespace(CC=controller)
  c.params = SimpleNamespace(get_bool=lambda key: False, get=lambda key, return_default=False: None)
  store = Store({WHITE_BOX_ICON_KEY: 4, GRAY_BOX_ICON_KEY: 0})
  c._kova_params_pass = lambda: c._update_cluster_car_icons(store)
  clock, seen = [0.0], []

  class Evt:
    def is_set(self):
      return len(seen) >= 6

  def fake_sleep(seconds):
    clock[0] = round(clock[0] + seconds, 3)
    seen.append((clock[0], controller.cluster_white_icon, controller.cluster_gray_icon))
    if len(seen) == 3:
      store._values = {WHITE_BOX_ICON_KEY: 6, GRAY_BOX_ICON_KEY: 5}  # the driver picks the truck while driving

  monkeypatch.setattr(card, "time", SimpleNamespace(sleep=fake_sleep))
  c.params_thread(Evt())
  assert seen == [(0.1, 4, 0), (0.2, 4, 0), (0.3, 4, 0), (0.4, 6, 5), (0.5, 6, 5), (0.6, 6, 5)]


def test_card_line_in_the_params_pass():
  text = (REPO / "openpilot/kovapilot/addon/card.py").read_text()
  body = text[text.index("  def _kova_params_pass(self) -> None:"):text.index("  def _update_auto_cruise_entry(self):")]
  assert body.index("self._update_stock_auto_cruise(store)") < body.index("self._update_cluster_car_icons(store)")
  assert text.count("_update_cluster_car_icons(") == 2  # the call and the method


def test_flag_every_start_whatever_the_settings():
  # the panda flag does not read the settings: a supported car gets it every start, other cars never
  cp = _ioniq9_cp()
  before = int(cp.safetyConfigs[-1].safetyParam)
  assert apply_cluster_car_icons(cp) and int(cp.safetyConfigs[-1].safetyParam) == before | FLAG
  for cp in (_sorento_cp(), _ioniq9_cp(side_cells=False)):
    params = [int(x.safetyParam) for x in cp.safetyConfigs]
    assert not apply_cluster_car_icons(cp), cp.carFingerprint
    assert [int(x.safetyParam) for x in cp.safetyConfigs] == params
  source = (REPO / "openpilot/kovapilot/vehicle/cluster_car_icons.py").read_text()
  body = source[source.index("def apply_cluster_car_icons"):source.index("def read_cluster_car_icons")]
  assert "store" not in body and "read_" not in body


def test_docs_and_app_help():
  docs = (REPO / "docs/kovapilot/KOVA_PARAMS.md").read_text(encoding="utf-8")
  web = (REPO / "openpilot/kovapilot/gateway/kovaweb/static/kovaweb.js").read_text(encoding="utf-8")
  for key in KEYS:
    assert f"`{key}`" in docs and f'"{key}":' in web, key
  assert "`clusterCarIcons`" in docs
