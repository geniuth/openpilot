from dataclasses import dataclass


STABLE_STOP_NS = 500_000_000
DEPARTURE_CONFIRM_NS = 250_000_000
MIN_DEPARTURE_M = 0.8
MIN_DEPARTURE_MPS = 0.35
MAX_STOPPED_LEAD_SPEED_MPS = 0.25
# KOVA kova_leadgo_1207 (janpoo 2026-12-07 21:03:20 'D', 21:15:15 approved): the lead that leaves while the driving model still
# says stop (launch_profile.py, following the lead off) counts from this far beyond where it stood at this speed or more, for
# DEPARTURE_CONFIRM_NS, in its own LeadDeparture; MIN_DEPARTURE_M and MIN_DEPARTURE_MPS stay for the former use.
LEAD_GO_DEPARTURE_M = 3.0
LEAD_GO_DEPARTURE_MPS = 1.0
# KOVA kova_drive10_1216 (janpoo 12/16 21:35:54 '2. A'): the 'lead departed' alert only (launch_profile LeadGoState.departed) also
# counts a slower departure (LEAD_GO_DEPARTURE_M at this speed or more), sees the lead further and wider (launch_runtime, the alert
# observation) and keeps its evidence over a new radar track number at or beyond the last one (LeadDeparture follow_farther: at most
# LEAD_GO_ALERT_SAME_LEAD_M nearer; log 00000828 12/16 19:19, the lead left at 0.6-0.9 m/s 1.0-1.9 m aside as 6340 -> 6781 -> 6787).
# Following the lead off and the launch keep the values above (the car moves as before). KOVA: '앞차 출발' 알림만 0.5 m/s·옆 1.8 m·
# 30 m·같은 줄 더 먼 새 번호는 이어 봄 — 따라 출발·출발 기다림은 옛 값 그대로(차 움직임 바뀜 0).
LEAD_GO_ALERT_DEPARTURE_MPS = 0.5
LEAD_GO_ALERT_MAX_DISTANCE_M = 30.0
LEAD_GO_ALERT_MAX_LATERAL_M = 1.8
LEAD_GO_ALERT_SAME_LEAD_M = 0.5
# KOVA kova_id4impalago_1223 (geniu 2026-12-23 'impala 모델 기준으로 출발 로직 수정해줘'): a crawling queue - the lead was already rolling
# when we stopped and never stood LEAD_GO's 0.5 s (13 of the 32 stops of log 000001cf, 12/22 17:55-19:20). With LeadDeparture `crawl` a
# lead first seen at this speed or less within this distance counts as one that stood: it left from its nearest point since then.
# KOVA: 우리가 설 때 이미 기어가던 앞차(2 m/s 이하·15 m 안)도 '서 있던 앞차'로 봄 — 가장 가까웠던 거리에서 멀어진 만큼으로 판단.
LEAD_GO_CRAWL_MAX_MPS = 2.0
LEAD_GO_CRAWL_MAX_DISTANCE_M = 15.0



@dataclass(frozen=True)
class LeadObservation:
  track_id: int
  distance_m: float
  speed_mps: float
  sample_ns: int


class LeadDeparture:
  """Evidence that the stopped lead ahead drove away: the same continuously tracked, radar-matched lead stood still
  for STABLE_STOP_NS while we stood (armed), then moved MIN_DEPARTURE_M away at MIN_DEPARTURE_MPS or more for
  DEPARTURE_CONFIRM_NS (confirmed). A lost or replaced lead never confirms. The launch from a standstill waits on it
  (kovapilot/longitudinal/launch_profile.py); it was the evidence of the former lead restart response.
  The distance and speed are arguments (kova_leadgo_1207): MIN_DEPARTURE_M and MIN_DEPARTURE_MPS unless given, so the former
  use is as it was; following the lead off takes LEAD_GO_DEPARTURE_M and LEAD_GO_DEPARTURE_MPS.
  follow_farther (kova_drive10_1216, the 'lead departed' alert only): a new track number at most LEAD_GO_ALERT_SAME_LEAD_M nearer than
  the last one seen (the radar renumbers the same car as it pulls away) keeps the evidence; False (every other use): from the start.
  crawl (kova_id4impalago_1223, VW MEB following the lead off): the distance counts from the nearest the same lead was while we stand,
  once it stood (at any time) or was first seen crawling (LEAD_GO_CRAWL_MAX_MPS, LEAD_GO_CRAWL_MAX_DISTANCE_M); False: as above."""
  def __init__(self, min_departure_m: float = MIN_DEPARTURE_M, min_departure_mps: float = MIN_DEPARTURE_MPS, follow_farther: bool = False,
               crawl: bool = False):
    self.min_departure_m = min_departure_m
    self.min_departure_mps = min_departure_mps
    self.follow_farther = follow_farther
    self.crawl = crawl
    self.reset()

  def reset(self) -> None:
    self.track: LeadObservation | None = None
    self.stopped_since: int | None = None
    self.moving_since: int | None = None
    self.baseline_distance: float | None = None
    self.armed = False

  def observe(self, lead: LeadObservation | None, standing: bool) -> None:
    if lead is None:
      self.track = None
      self.stopped_since = self.moving_since = self.baseline_distance = None
      return
    if self.track is None or lead.track_id != self.track.track_id:
      # KOVA kova_drive10_1216: with follow_farther a new number at or beyond the last one is the same lead (its evidence goes on)
      if not (self.follow_farther and self.track is not None and lead.distance_m >= self.track.distance_m - LEAD_GO_ALERT_SAME_LEAD_M):
        self.stopped_since = self.moving_since = None
        self.baseline_distance = None
    elif lead.sample_ns <= self.track.sample_ns:
      return
    first_seen = self.track is None or lead.track_id != self.track.track_id
    self.track = lead
    if self.crawl:
      self._observe_crawl(lead, first_seen)
      return
    if standing and abs(lead.speed_mps) <= MAX_STOPPED_LEAD_SPEED_MPS:
      if self.stopped_since is None:
        self.stopped_since = lead.sample_ns
      if lead.sample_ns - self.stopped_since >= STABLE_STOP_NS:
        self.armed = True
        self.baseline_distance = lead.distance_m
      self.moving_since = None
    else:
      self.stopped_since = None
      if (self.baseline_distance is not None and lead.distance_m - self.baseline_distance >= self.min_departure_m and
          lead.speed_mps >= self.min_departure_mps):
        if self.moving_since is None:
          self.moving_since = lead.sample_ns
      else:
        self.moving_since = None

  def _observe_crawl(self, lead: LeadObservation, first_seen: bool) -> None:
    """kova_id4impalago_1223: baseline_distance is the nearest it was; None: a lead that came by fast or far has not stood yet."""
    if self.baseline_distance is not None:
      self.baseline_distance = min(self.baseline_distance, lead.distance_m)
    elif (abs(lead.speed_mps) <= MAX_STOPPED_LEAD_SPEED_MPS or
          (first_seen and lead.speed_mps <= LEAD_GO_CRAWL_MAX_MPS and lead.distance_m <= LEAD_GO_CRAWL_MAX_DISTANCE_M)):
      self.baseline_distance = lead.distance_m
      self.armed = True
    left = (self.baseline_distance is not None and lead.distance_m - self.baseline_distance >= self.min_departure_m and
            lead.speed_mps >= self.min_departure_mps)
    if not left:
      self.moving_since = None
    elif self.moving_since is None:
      self.moving_since = lead.sample_ns

  def restart(self) -> None:
    """kova_id4impalago_1223: the lead seen now has to leave again, from where it is; it still counts as one that stood (crawl)."""
    self.moving_since = None
    if self.baseline_distance is not None and self.track is not None:
      self.baseline_distance = self.track.distance_m

  @property
  def moving(self) -> bool:
    return self.track is not None and self.moving_since is not None

  @property
  def confirmed(self) -> bool:
    return self.moving and self.track.sample_ns - self.moving_since >= DEPARTURE_CONFIRM_NS
