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
# KOVA kova_caricons_1223c (janpoo 12/23 17:59:13 글 1585220225354178623 '사용자 설정으로 네모상자인 경우에만 … 어떤 모양으로 표시할건지
# 선택해서 반영되게 … 운전자가 바꿔서 적용하고 나오는걸로', 18:11:40 글 1585223357798813769 '주변 차량이 나오긴하는데 네모다. 우선
# 수정해줘 A' = applied while driving, white box default 4 and gray box default 0): the driver picks the picture of each box in
# the app. The flag above stays set every start on a supported car whatever the settings (so a change from 0 applies while driving);
# card hands the two settings to the Hyundai CAN FD controller every 0.1 s (addon/card.py _update_cluster_car_icons), the controller
# writes them into the CCNC_0x162 copy of each new camera frame (opendbc carcontroller.py vibrate_copies) and panda shows a white box
# (2) as the white box picture and a gray box (1) as the gray box picture while that copy is fresh (no copy: the boxes stay).
# 0 = keep the box; the pictures are 3-12 (DBC VAL_ 354: 3/4 car, 5/6 truck, 7/8 person, 9/10 bicycle, 11/12 motorcycle).
# KOVA kova_caricons_1223c: 앱 설정 '계기판 차량 표시 모양 (앞차)'(흰 네모, 기본 4)·'계기판 차량 표시 모양 (주변 차)'(회색 네모, 기본 0,
# 이름 장푸님 12/23 19:22:45 글 1585241244572061909 → 19:31) — 주행 중 바로 반영, 비트는 설정과 상관없이 시동마다.
WHITE_BOX_ICON_KEY = "engagement.cluster_white_box_icon"
GRAY_BOX_ICON_KEY = "engagement.cluster_gray_box_icon"
WHITE_BOX_ICON_DEFAULT = 4
GRAY_BOX_ICON_DEFAULT = 0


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


def read_cluster_car_icons(store) -> tuple[int, int]:
  """KOVA kova_caricons_1223c: (white box picture, gray box picture) from the saved settings (card every 0.1 s, the values of this
  pass): each 0 or 3-12, any other value 0 (keep the box), a missing one its default (4, 0), unreadable settings (0, 0).
  KOVA kova_caricons_1223c: 고른 그림 둘 — 0·3~12 밖은 0, 없으면 기본(4·0), 못 읽으면 (0, 0)."""
  from opendbc.car.hyundai.hyundaicanfd import ccnc_162_picture
  from openpilot.kovapilot.config.kova_params import KovaParamsError
  try:
    values = store.values()
  except (KovaParamsError, RuntimeError, OSError):
    return 0, 0
  return (ccnc_162_picture(values.get(WHITE_BOX_ICON_KEY, WHITE_BOX_ICON_DEFAULT)),
          ccnc_162_picture(values.get(GRAY_BOX_ICON_KEY, GRAY_BOX_ICON_DEFAULT)))
