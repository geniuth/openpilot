"""KOVA kova_caricons_1223b (janpoo 12/23 14:14:25 글 1585163651411615745 '앞차·옆 앞뒤 차가 네모로만 보임 → 최소 승용 형태',
14:55:38 글 1585174023539789946 'D', 15:56:39 글 1585189378257461290 '사용자 설정없이 카메라에서 전달되는 데이터가 흰색 네모인 경우는
바꿔서 보내게'): the cluster shows the car the stock camera follows, drawn as a white box, as a white passenger car in the same
place; gray boxes stay gray boxes. No setting (no KovaParams key, no condition, no switch): always on a supported car.

- The panda flag HyundaiSafetyFlags.CANFD_CCNC_CAR_ICONS (8192) is set once per vehicle session (card, apply_cluster_car_icons)
  on a Hyundai/Kia CAN FD angle steering car whose camera sends CCNC_0x162 - the Hyundai line of the lane departure haptic
  judgement (opendbc hyundaicanfd.lane_departure_haptic_supported; not the Tesla line). Only the Hyundai CAN FD safety config is
  touched; on any other car or safety model nothing is changed (other safety models use the bit for their own flags).
- Panda alone does the change (opendbc safety/modes/hyundai_canfd.h hyundai_canfd_ccnc_162_car_icons): the camera frame it forwards
  to the car gets the object type 2 (white box) -> 4 (white car) in its five cells, every other value (the gray box 1 too) and byte
  as the camera sent it. openpilot sends no frame and no value for it; carstate still reads the camera frame itself (sideCells
  unchanged).
KOVA kova_caricons_1223b: 계기판 흰 네모 → 흰 승용 — 설정 없음, 지원 차(현대·기아 CAN FD 각도 조향 + 카메라 0x162)면 시동마다 판다
비트 8192, 판다가 차로 넘기는 카메라 0x162 다섯 칸 2→4 만(회색 1 그대로). 호스트가 보내는 값 0, 다른 안전 모델·다른 차는 손 0.
"""
from opendbc.car.hyundai.values import HyundaiSafetyFlags

FLAG = HyundaiSafetyFlags.CANFD_CCNC_CAR_ICONS.value


def cluster_car_icons_available(CP) -> bool:
  """This car and start take the flag: Hyundai/Kia CAN FD angle steering with the camera CCNC_0x162 (card apply_cluster_car_icons)."""
  from opendbc.car.hyundai.hyundaicanfd import lane_departure_haptic_supported
  from openpilot.kovapilot.vehicle.stock_hda_road import _session_supported
  return _session_supported(CP) and lane_departure_haptic_supported(CP)


def apply_cluster_car_icons(CP) -> bool:
  """Set the flag on a CarParams builder of a supported car (its Hyundai CAN FD safety config); returns whether it is set.
  On any other car or safety config nothing is changed."""
  if not cluster_car_icons_available(CP):
    return False
  if not (len(CP.safetyConfigs) and CP.safetyConfigs[-1].safetyModel == "hyundaiCanfd"):
    return False
  config = CP.safetyConfigs[-1]
  config.safetyParam = config.safetyParam | FLAG
  return True
