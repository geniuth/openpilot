"""Radar rewiring check (kova_sorentolongimpl_1207), once per start, in card.

janpoo 2026-12-07 12:08:32 / 12:59:21 (a Kia Sorento rewired so the radar cruise messages come on bus 2 can take openpilot
longitudinal, the user turns it on in KovaLink), 14:04:50 '1. A 2. A 3. A' (only the CAN cars comma keeps from
longitudinal; the first drive with longitudinal off), 15:11:13 '나' (the automatic cruise after the first logs).

A Hyundai/Kia CAN car comma keeps from longitudinal, whose radar was moved to the camera side of the harness, sends its
cruise messages on bus 2 (opendbc car/hyundai/radar_scc_moved.py). While pandad fingerprints (elm327) the two buses are
joined and tell nothing (8ed5 12/05: every radar frame on both), so this counts only after panda took the car safety mode
(the relay connects the harness in it), for the first 10 s: the frames received on bus 0 and bus 2 (not the copies panda
forwarded, src 128 / 130) of SCC11 0x420, SCC12 0x421 and FCA11 0x38D. Over the last 2 s, decided more than 2 s after the
start:
- moved: SCC11 and SCC12 each at least 40 Hz on bus 2 and under 1 Hz on bus 0, and FCA11 at least 40 Hz on bus 2
- stock: SCC11 and SCC12 each at least 40 Hz on bus 0 and under 1 Hz on bus 2
- otherwise (both buses: the relay did not connect, as 8ed5; neither; a move without FCA11) the saved result stays.
Without the car safety mode for 120 s of CAN it gives up (the saved result stays).
The result is kept (KovaRadarSccCheck, PERSISTENT) when it changes; card passes 'moved' to get_car at the next start, where
the interface turns on the camera SCC path and offers openpilot longitudinal (the existing setting turns it on). The check
never changes anything in the drive it runs in. A decision is logged (cloudlog radar_scc_check).

KOVA kova_seltos_engage_1220 (janpoo 2026-12-20 14:25 A, 14:41 A): the Kia Seltos too (opendbc radar_scc_moved.py
BOUND_CARS), at every CAN start of it. Its record also keeps the VIN it was measured on (a change of VIN is a change), and
card passes it to get_car as it is, moved or stock (RadarSccKept): get_car keeps it only at a start of that car with that
VIN, and the Seltos rests openpilot longitudinal until it has one (no accel commands, no radar disable). The 12/07 cars'
records and what card passes for them are as before.
KOVA kova_seltos_engage_1220: 셀토스도 CAN 시동마다 확인, 기록에 잰 차 VIN 도 둠. card 는 그 기록을 그대로 넘기고 get_car 가 그 차·
그 VIN 시동에만 씀, 그 전엔 셀토스 콤마 종방향 쉼(가감속·레이더 끄기 0). 12/07 차 기록·넘기는 값은 그대로.

KOVA kova_seltos_buscache_1220 (janpoo 2026-12-20 17:22, 17:54 '확인되면 저장하고 다음 시동때도 써서 오류없이 시동되게'): the record card
passes also tells get_car whether its own decision window was a clean bus 2 pattern (RadarSccKept.rx_clean,
clean_moved_window); with that a moved record of the Seltos goes on as the receive path only at a start whose VIN does not show
the vehicle (opendbc radar_scc_moved.py SccRxHint). The check itself, what it writes and when, is as before.
KOVA kova_seltos_buscache_1220: 기록의 2초 창이 깨끗한 버스 2 꼴이면 그 표시도 넘김(VIN 모를 때 수신 경로만). 확인·저장은 그대로.

KOVA: 레이더 개조 확인. 판다가 차 모드로 바뀐 뒤 10초 동안 버스 0·2에서 받은 SCC11·SCC12·FCA11 장 수(판다가 넘긴 사본 128·130 뺌)를
세어, 마지막 2초가 '버스 2만'(FCA11도)이면 개조됨, '버스 0만'이면 개조 안 됨, 그 밖은 그대로 둠. 바뀔 때만 저장하고 다음 시동에
card가 get_car에 넘김. 이번 주행의 제어는 바꾸지 않음.
"""
from collections import deque

from opendbc.car.hyundai.radar_scc_moved import FCA11_ADDR, SCC11_ADDR, SCC12_ADDR, radar_scc_check_candidate
from opendbc.car.hyundai.radar_scc_moved import BOUND_CARS, RadarSccKept  # KOVA kova_seltos_engage_1220
from openpilot.common.swaglog import cloudlog

PARAM = "KovaRadarSccCheck"
VERSION = 1
WINDOW_NS = 10_000_000_000   # counts for the first 10 s after panda took the car safety mode
SPAN_NS = 2_000_000_000      # rates over the last 2 s, decided more than 2 s after the start
NO_CAR_MODE_NS = 120_000_000_000  # gives up when panda did not take the car safety mode in 120 s of CAN
HIGH_HZ = 40.0
LOW_HZ = 1.0
HIGH = HIGH_HZ * SPAN_NS / 1e9   # frames in the last 2 s: at least 80
LOW = LOW_HZ * SPAN_NS / 1e9     # under 2
NAMES = {SCC11_ADDR: "scc11", SCC12_ADDR: "scc12", FCA11_ADDR: "fca11"}
# KOVA kova_seltos_buscache_1220: the radar's rate band in a clean decision window (80-120 frames in 2 s, the offline observer)
RX_CLEAN_HZ = (HIGH_HZ, 60.0)
# a frame's counter slot: (address, received bus) -> index; the copies panda forwarded (src 128 / 130) are not counted
SLOTS = {(addr, bus): i for i, (addr, bus) in enumerate((a, b) for a in (SCC11_ADDR, SCC12_ADDR, FCA11_ADDR) for b in (0, 2))}
ADDRS = frozenset(NAMES)


def read_saved(params) -> dict | None:
  """The kept result, or None (never checked, or not one this version wrote)."""
  try:
    data = params.get(PARAM)
  except Exception:  # a params library without the key: as never checked
    return None
  return data if isinstance(data, dict) and data.get("version") == VERSION and isinstance(data.get("moved"), bool) else None


def read_radar_scc_moved(params) -> bool | RadarSccKept:
  """For card before get_car: the radar was found on bus 2 at an earlier start. KOVA kova_seltos_engage_1220: a bound car's
  record (the Seltos) goes as it is, moved or stock, with the car and the VIN it was measured on; get_car keeps it only at a
  start of that vehicle. KOVA: 셀토스 기록은 차종·VIN 과 함께 그대로 넘김(get_car 가 그 차 시동에만 씀).
  KOVA kova_seltos_buscache_1220: with rx_clean (clean_moved_window) for the receive path of a start whose VIN is unknown."""
  saved = read_saved(params)
  if saved is not None and isinstance(saved.get("car"), str) and saved["car"] in BOUND_CARS:
    vin = saved.get("vin")
    return RadarSccKept(saved["car"], vin if isinstance(vin, str) else "", saved["moved"], rx_clean=clean_moved_window(saved))
  return bool(saved is not None and saved["moved"])


def clean_moved_window(saved) -> bool:
  """KOVA kova_seltos_buscache_1220: a moved record whose own decision window (hz: [bus 0, bus 2] over its last 2 s) was a
  clean bus 2 pattern, the count rule of the 12/20 offline observer (kova_seltos_livebus_1220): SCC11 and SCC12
  40-60 Hz on bus 2 and none on bus 0, FCA11 40-60 Hz on bus 2. A stock record, a malformed or missing hz: False.
  KOVA: 개조 기록의 판정 창이 SCC11·SCC12 버스2 40~60 Hz·버스0 0장, FCA11 버스2 40~60 Hz 일 때만."""
  hz = saved.get("hz") if isinstance(saved, dict) and saved.get("moved") is True else None
  if not isinstance(hz, dict):
    return False
  rates = {}
  for name in NAMES.values():
    pair = hz.get(name)
    if not (isinstance(pair, (list, tuple)) and len(pair) == 2 and
            all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in pair)):
      return False
    rates[name] = (float(pair[0]), float(pair[1]))

  def band(x: float) -> bool:
    return RX_CLEAN_HZ[0] <= x <= RX_CLEAN_HZ[1]
  return all(rates[n][0] == 0.0 and band(rates[n][1]) for n in ("scc11", "scc12")) and band(rates["fca11"][1])


def radar_scc_check_supported(CP) -> bool:
  """Decision 1 A: a Hyundai/Kia CAN car comma keeps from longitudinal, not LEGACY, with FCA11 (radar_scc_moved.py), that
  runs panda's hyundai mode this start (not passive, dashcam or noOutput)."""
  if CP.brand != "hyundai" or CP.passive or CP.dashcamOnly or CP.notCar or len(CP.safetyConfigs) == 0:
    return False
  # KOVA kova_seltos_engage_1220: with the car (the Seltos at every CAN start). KOVA: 셀토스는 CAN 시동마다.
  return str(CP.safetyConfigs[-1].safetyModel) == "hyundai" and radar_scc_check_candidate(CP.flags, CP.carFingerprint)


class RadarSccCheck:
  def __init__(self, CP, params):
    self.CP = CP
    self.params = params
    self.saved = read_saved(params)
    self.start_ns: int | None = None
    self.first_ns: int | None = None
    self.window: deque = deque()   # (packet time, counts) of the packets in the last 2 s that had a counted frame
    self.sums = [0] * len(SLOTS)
    self.done = False
    self.result: str | None = None  # "moved", "stock", "unchanged"
    self.writes = 0

  def car_mode(self, pandas) -> bool:
    """panda runs the car safety mode of these CarParams (pandad set it after the fingerprint; the relay connects then)."""
    index = len(self.CP.safetyConfigs) - 1
    return len(pandas) > index and str(pandas[index].safetyModel) == str(self.CP.safetyConfigs[index].safetyModel)

  def update(self, can_list, pandas) -> bool:
    """One card step: its CAN packets [(nanos, [(address, dat, src), ...]), ...] and pandaStates. True once the check is
    over (card drops it)."""
    if self.done:
      return True
    if self.start_ns is None:
      if not can_list:
        return False
      if self.first_ns is None:
        self.first_ns = can_list[0][0]
      if not self.car_mode(pandas):
        if can_list[-1][0] - self.first_ns > NO_CAR_MODE_NS:
          self.done = True
          self.result = "noCarMode"
          cloudlog.event("radar_scc_check", result=self.result, changed=False)
          return True
        return False
      self.start_ns = can_list[0][0]
    for t, frames in can_list:
      counts = None
      for address, _, src in frames:
        if address in ADDRS:
          slot = SLOTS.get((address, src))
          if slot is not None:
            if counts is None:
              counts = [0] * len(SLOTS)
            counts[slot] += 1
      if counts is not None:
        self.window.append((t, counts))
        for i, n in enumerate(counts):
          self.sums[i] += n
      while self.window and self.window[0][0] <= t - SPAN_NS:
        _, old = self.window.popleft()
        for i, n in enumerate(old):
          self.sums[i] -= n
      if t - self.start_ns > SPAN_NS:
        result = self.decide()
        if result is not None:
          return self.finish(result, t)
      if t - self.start_ns >= WINDOW_NS:
        return self.finish("unchanged", t)
    return False

  def count(self, addr: int, bus: int) -> int:
    return self.sums[SLOTS[(addr, bus)]]

  def decide(self) -> str | None:
    scc = (SCC11_ADDR, SCC12_ADDR)
    if all(self.count(a, 2) >= HIGH and self.count(a, 0) < LOW for a in scc) and self.count(FCA11_ADDR, 2) >= HIGH:
      return "moved"
    if all(self.count(a, 0) >= HIGH and self.count(a, 2) < LOW for a in scc):
      return "stock"
    return None

  def rates(self) -> dict:
    hz = SPAN_NS / 1e9
    return {NAMES[a]: [round(self.count(a, 0) / hz, 1), round(self.count(a, 2) / hz, 1)] for a in NAMES}

  def finish(self, result: str, t: int) -> bool:
    self.done = True
    self.result = result
    rates = self.rates()
    changed = False
    if result != "unchanged":
      moved = result == "moved"
      record = {"version": VERSION, "car": str(self.CP.carFingerprint), "moved": moved, "hz": rates}
      changed = self.saved is None or self.saved["moved"] != moved or self.saved.get("car") != record["car"]
      # KOVA kova_seltos_engage_1220: a bound car's record keeps the VIN it was measured on; another VIN is a change.
      # KOVA: 셀토스 기록엔 잰 차 VIN 도, VIN 이 다르면 바뀜.
      if record["car"] in BOUND_CARS:
        record["vin"] = str(self.CP.carVin)
        changed = changed or self.saved.get("vin") != record["vin"]
      if changed:
        self.params.put(PARAM, record)
        self.writes += 1
        self.saved = record
    cloudlog.event("radar_scc_check", result=result, changed=changed, seconds=round((t - self.start_ns) / 1e9, 2), hz=rates)
    return True
