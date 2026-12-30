"""Kia EV5 (KIA_EV5, the car carrot registers) as kovapilot sees it.

The car's CAN is handled in opendbc: the buttons are in 0x10B instead of 0x1CF, the rest is the IONIQ 9 angle steering profile.
kovapilot has no EV5 code: the feature table follows CarParams. The features that press 0x1CF towards the camera are off, and
an EV5 that the profile does not take is dashcam only. No EV5 has been driven with this: synthetic fingerprints.
EV5: 버튼만 0x10B, 나머지는 아이오닉 9 와 같은 표. 0x1CF 를 누르는 기능은 없음. 프로필이 안 맞으면 대시캠. 합성 지문 시험.
"""
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, HyundaiKovaFlags, HyundaiSafetyFlags
from opendbc.car.structs import CarParams

from openpilot.kovapilot.config.setting_conditions import facts
from openpilot.kovapilot.gateway.native_longitudinal import vehicle_capability
from openpilot.kovapilot.tests.test_ev9_vehicle import (DASHCAM_FACTS, IONIQ9, FakeParams, angle_fingerprint, as_card_publishes,
                                                        car_params, kova_view)
from openpilot.kovapilot.vehicle.always_lateral import always_on_lateral_supported, lfa_button_engages
from openpilot.kovapilot.vehicle.cluster_car_icons import FLAG as CAR_ICONS_FLAG, apply_cluster_car_icons
from openpilot.kovapilot.vehicle.pedal_resume import pedal_resume_supported

EV5 = "KIA_EV5"
# what needs a 0x1CF press to the camera
BUTTON_PRESS_FACTS = {"autoCruiseCapable"}


def ev5_fingerprint(**kwargs):
  fingerprint = angle_fingerprint(**kwargs)
  CAN = CanBus(None, fingerprint)
  del fingerprint[CAN.ECAN][0x1CF]
  fingerprint[CAN.ECAN][0x10B] = 16
  return fingerprint


def test_ev5_is_seen_like_the_ioniq9_without_the_button_presses():
  for extras in ({}, {"bsm": True, "side_cells": True, "group3": True}):
    for alpha_long in (False, True):
      ev5 = car_params(EV5, ev5_fingerprint(**extras), alpha_long)
      ioniq9 = car_params(IONIQ9, angle_fingerprint(**extras), alpha_long)
      case = (extras, alpha_long)
      assert not ev5.dashcamOnly, case
      assert ev5.steerControlType == CarParams.SteerControlType.angle, case
      assert int(ev5.flags) == int(ioniq9.flags) | HyundaiFlags.CANFD_ALT_BUTTONS, case
      assert ev5.kovaFlags == ioniq9.kovaFlags | HyundaiKovaFlags.CANFD_ALT2_BUTTONS, case
      assert ev5.openpilotLongitudinalControl == alpha_long, case
      _, ev5_facts, ev5_capability, _ = kova_view(ev5, alpha_long)
      _, ioniq9_facts, ioniq9_capability, _ = kova_view(ioniq9, alpha_long)
      differs = {key for key in ioniq9_facts if ev5_facts[key] != ioniq9_facts[key]}
      assert differs <= BUTTON_PRESS_FACTS, (case, differs)
      assert ev5_facts["autoCruiseCapable"] == ("unsupported" if not alpha_long else ioniq9_facts["autoCruiseCapable"]), case
      assert ev5_capability == ioniq9_capability, case
      for supported in (always_on_lateral_supported, lfa_button_engages, pedal_resume_supported):
        assert supported(ev5) == supported(ioniq9), (case, supported.__name__)


def test_the_cluster_car_icons_do_not_turn_a_car_into_an_ev5():
  # card sets the icons bit on both cars every start: only the EV5 has the 0x10B buttons bit. 계기판 차 그림 비트와 EV5 버튼 비트는 따로.
  alt2 = int(HyundaiSafetyFlags.CANFD_ALT2_BUTTONS)
  for platform, fingerprint, buttons in ((EV5, ev5_fingerprint(side_cells=True), alt2), (IONIQ9, angle_fingerprint(side_cells=True), 0)):
    CP = car_params(platform, fingerprint, True)
    assert apply_cluster_car_icons(CP), platform
    param = CP.safetyConfigs[-1].safetyParam
    assert param & CAR_ICONS_FLAG and param & alt2 == buttons, (platform, param)


def test_ev5_without_the_known_buttons_is_dashcam():
  CAN = CanBus(None, ev5_fingerprint())
  no_buttons, other_length = ev5_fingerprint(bsm=True), ev5_fingerprint(bsm=True)
  del no_buttons[CAN.ECAN][0x10B]
  other_length[CAN.ECAN][0x10B] = 8
  for fingerprint in (no_buttons, other_length):
    for alpha_long in (False, True):
      CP = car_params(EV5, fingerprint, alpha_long)
      assert CP.dashcamOnly
      for seen in (CP, as_card_publishes(CP)):
        params = FakeParams({"CarParams": seen.to_bytes(), "AlphaLongitudinalEnabled": alpha_long})
        assert facts(seen, params) == DASHCAM_FACTS
        assert vehicle_capability(params) == (False, False)
