"""KOVA kova_tlgreen_1230 (janpoo 12/30 07:36:09 'master-jh 에 반영해줘 실제로 반영된 코드를 근거로 주행해볼께'): frontgreend - the
front green light start's detector process (front_green_detect.py), onroad on the cars it is for (front_green.front_green_process).
For each qcamera frame (qNarrowRoadEncodeData, none missed: an unconflated socket) it sends kovaFrontGreen while the setting is on:
standing (carState standstill and |vEgo| < 0.1, the launch's `standing`) it decodes from the last keyframe on (the packets since it are
kept), finds the candidates, steps the state and the turn signal gate (carState leftBlinker/rightBlinker, every record up to the frame);
moving, not decoded yet or an error: state none and nothing remembered. A normal (not realtime) process like the other kova ones; any
error of a frame is that frame's 'none' (it never stops itself), and selfdrived does not watch it (kovapilot/addon/selfdrived.py).
KOVA: 맨 앞 초록불 출발 감지 프로세스 — qcamera 장마다 kovaFrontGreen(설정 켬일 때만) · 서 있을 때만 풀기(마지막 키프레임부터) · 오류는 그 장 '없음'.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.longitudinal import front_green_detect as fgd
from openpilot.kovapilot.longitudinal.front_green import FRONT_GREEN_SERVICE, FrontGreenSetting

ENCODE_SERVICE = "qNarrowRoadEncodeData"
KEYFRAME_FLAG = 0x8          # V4L2_BUF_FLAG_KEYFRAME (system/loggerd/encoder/encoder.cc: the header comes with it)
GOP_MAX = 64                 # packets kept since the last keyframe (the qcamera GOP is 15)
STATE_NAMES = {fgd.NONE: "none", fgd.RED_SEEN: "red", fgd.GO: "go", fgd.BLINKER_HELD: "blinkerHeld"}
NONE_OUT = {"go": False, "state": fgd.NONE, "decoded": False, "red": 0, "go_on_ns": 0}


_ERRORS = [0]


def safe_frame(det, encode_id: int, flags: int, t_sof_ns: int, header: bytes, data: bytes) -> dict:
  """det.frame(); any error is that frame's 'none' and the stop forgotten (the process goes on; logged once per 100)."""
  try:
    return det.frame(encode_id, flags, t_sof_ns, header, data)
  except Exception:
    _ERRORS[0] += 1
    if _ERRORS[0] % 100 == 1:
      cloudlog.exception("frontgreend: frame")
    try:
      det.forget()
    except Exception:
      det.stop, det.ready = None, False
    return dict(NONE_OUT)


class FrontGreenDetector:
  """frame(): one qcamera frame -> the message fields. standing(): the stop state from carState; blinker(): a carState record."""
  def __init__(self, decoder_factory=None):
    self.decoder_factory = decoder_factory or fgd.H264Decoder
    self.decoder = None
    self.gop: list[bytes] = []      # the packets (header + data on a keyframe) from the last keyframe on, the newest last
    self.gop_ok = False             # gop starts at a keyframe with nothing missing since
    self.gop_failed = False         # decoding from that keyframe failed: wait for the next one
    self.ready = False              # the decoder is fed from a keyframe on with nothing missing
    self.last_encode_id: int | None = None
    self.last_t: float | None = None
    self.stop: fgd.GreenStart | None = None
    self.gate = fgd.BlinkerGate()
    self.is_standing = False

  def blinker(self, t: float, left: bool, right: bool) -> None:
    self.gate.record(t, left, right)

  def standing(self, standing: bool) -> None:
    if standing == self.is_standing:
      return
    self.is_standing = standing
    if not standing:
      self.forget()

  def forget(self) -> None:
    """the stop is over (or an error): nothing remembered, the decoder fed anew from a keyframe."""
    if self.stop is not None:
      self.stop.end()
    self.stop = None
    self.ready = False
    self.gate.step(0.0, fgd.NONE, None)

  def _decoder(self):
    if self.decoder is None:
      self.decoder = self.decoder_factory()
    return self.decoder

  def frame(self, encode_id: int, flags: int, t_sof_ns: int, header: bytes, data: bytes) -> dict:
    t = t_sof_ns * 1e-9
    key = bool(flags & KEYFRAME_FLAG)
    missing = 0 if self.last_encode_id is None else max(0, encode_id - self.last_encode_id - 1)
    self.last_encode_id = encode_id
    packet = (header + data) if key else data
    if key:
      self.gop, self.gop_ok, self.gop_failed = [packet], True, False
    elif missing or not self.gop_ok:
      self.gop, self.gop_ok = [], False
    else:
      self.gop.append(packet)
      if len(self.gop) > GOP_MAX:
        self.gop, self.gop_ok = [], False
    out = dict(NONE_OUT)
    if not self.is_standing:
      self.last_t = t
      return out
    if self.stop is None:
      self.stop = fgd.GreenStart()
      self.ready = False
    t_prev = self.last_t if self.last_t is not None else t
    self.last_t = t
    # frames that never came (encodeId gap): not seen, at times between the two; the decoder waits for a keyframe
    if missing:
      self.ready = False
      for k in range(missing):
        tk = t_prev + (t - t_prev) * (k + 1) / (missing + 1)
        st = self.stop.step(tk, False, None)
        ev = self.stop.events[-1] if self.stop.go_on is not None else None
        self.gate.step(tk, st, ev)
    pic = None
    dec = self._decoder()
    if not self.ready and self.gop_ok and self.gop and not self.gop_failed:
      dec.reset()                    # a new decoder from the kept keyframe: catch up to this frame
      for p in self.gop[:-1]:
        dec.decode(p)
      self.ready = True
    if self.ready:
      pic = dec.decode(packet)
      if pic is None:
        self.ready = False
        self.gop_failed = True       # not again before the next keyframe
    if pic is not None:
      c = fgd.candidates(fgd.yuv420_to_rgb24(*pic))
      st = self.stop.step(t, True, c)
    else:
      st = self.stop.step(t, False, None)
    ev = self.stop.events[-1] if self.stop.go_on is not None else None
    go = self.gate.step(t, st, ev)
    state = fgd.BLINKER_HELD if st == fgd.GO and not go else st
    return {"go": bool(go), "state": state, "decoded": pic is not None, "red": min(255, self.stop.established()),
            "go_on_ns": int(round(ev[0] * 1e9)) if ev is not None else 0}


def main():
  from opendbc.car.structs import car
  from openpilot.common.params import Params
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  setting = FrontGreenSetting(params, CP)
  encode = messaging.sub_sock(ENCODE_SERVICE, conflate=False)
  car_state = messaging.sub_sock("carState", conflate=False)
  pm = messaging.PubMaster([FRONT_GREEN_SERVICE])
  det = FrontGreenDetector()
  errors = 0
  while True:
    frames = messaging.drain_sock(encode, wait_for_one=True)
    try:
      for cs in messaging.drain_sock(car_state):
        s = cs.carState
        det.blinker(cs.logMonoTime * 1e-9, s.leftBlinker, s.rightBlinker)
        det.standing(bool(s.standstill and abs(s.vEgo) < 0.1))
      on = setting.update(time.monotonic_ns())
    except Exception:
      on = False
      errors += 1
      if errors % 100 == 1:
        cloudlog.exception("frontgreend: carState")
    if not on:
      det.forget()
      det.standing(False)
      continue
    for m in frames:
      t0 = time.perf_counter()
      try:
        e = m.qNarrowRoadEncodeData
        idx = (int(e.idx.encodeId), int(e.idx.flags), int(e.idx.timestampSof), bytes(e.header), bytes(e.data))
      except Exception:
        idx = None
      out = safe_frame(det, *idx) if idx is not None else dict(NONE_OUT)
      t_sof = idx[2] if idx is not None else 0
      msg = messaging.new_message(FRONT_GREEN_SERVICE, valid=True)
      fg = msg.kovaFrontGreen
      fg.go = out["go"]
      fg.state = STATE_NAMES[out["state"]]
      fg.frameTimestampSof = t_sof
      fg.decoded = out["decoded"]
      fg.computeMs = 1000 * (time.perf_counter() - t0)
      fg.redCount = out["red"]
      fg.goOnNanos = out["go_on_ns"]
      pm.send(FRONT_GREEN_SERVICE, msg)


if __name__ == "__main__":
  main()
