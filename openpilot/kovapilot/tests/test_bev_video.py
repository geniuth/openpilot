"""KOVA VW MEB: road camera video for the BEV app's reality view (kovapilot/hud/bev_video.py). KOVA: 리얼리티뷰 영상 송신 시험."""
import json
import socket
import time
from types import SimpleNamespace

from openpilot.kovapilot.hud import bev_video as bv

LOCAL = lambda: (0x7f000001, 0xff000000)   # 127.0.0.0/8 stands in for the Wi-Fi subnet


def _server(net=LOCAL):
  server = bv.VideoServer(0, net)
  return server, server.sock.getsockname()[1]


def _connect(server, port):
  phone = socket.create_connection(("127.0.0.1", port), timeout=2)
  end = time.monotonic() + 2
  while not server.clients and time.monotonic() < end:
    server.accept(time.monotonic())
  return phone


def _read(phone, n):
  out = b""
  while len(out) < n:
    part = phone.recv(n - len(out))
    assert part, "closed"
    out += part
  return out


def _packet(phone):
  magic, kind, _, frame_id, size = bv.HEADER.unpack(_read(phone, bv.HEADER.size))
  assert magic == bv.MAGIC
  return kind, frame_id, _read(phone, size)


def test_phone_gets_settings_then_starts_at_a_keyframe():
  server, port = _server()
  phone = _connect(server, port)
  server.offer(b"{}", bv.KIND_PICTURE, 10, b"old")
  server.offer(b"{}", bv.KIND_KEYFRAME, 11, b"key")
  server.offer(b"{}", bv.KIND_PICTURE, 12, b"next")
  server.flush(time.monotonic())
  assert _packet(phone) == (bv.KIND_SETTINGS, 10, b"{}")
  assert _packet(phone) == (bv.KIND_KEYFRAME, 11, b"key")
  assert _packet(phone) == (bv.KIND_PICTURE, 12, b"next")
  server.offer(b"{1}", bv.KIND_PICTURE, 13, b"x")   # new calibration
  server.flush(time.monotonic())
  assert _packet(phone)[0] == bv.KIND_SETTINGS
  assert _packet(phone) == (bv.KIND_PICTURE, 13, b"x")
  phone.close()
  server.close()


def test_wide_camera_only_for_a_phone_that_asks():
  server, port = _server()
  phone = _connect(server, port)
  server.offer(b"{}", bv.KIND_KEYFRAME, 20, b"n")
  server.offer(b"{}", bv.KIND_WIDE_KEYFRAME, 20, b"unasked")
  phone.sendall(b"W")
  end = time.monotonic() + 2
  while not server.clients[0].wide and time.monotonic() < end:
    server.flush(time.monotonic())
  server.offer(b"{}", bv.KIND_WIDE_PICTURE, 21, b"no key yet")
  server.offer(b"{}", bv.KIND_PICTURE, 21, b"n1")
  server.offer(b"{}", bv.KIND_WIDE_KEYFRAME, 22, b"w")
  server.offer(b"{}", bv.KIND_WIDE_PICTURE, 23, b"w1")
  server.flush(time.monotonic())
  got = [_packet(phone) for _ in range(5)]
  assert got == [(0, 20, b"{}"), (bv.KIND_KEYFRAME, 20, b"n"), (bv.KIND_PICTURE, 21, b"n1"), (bv.KIND_WIDE_KEYFRAME, 22, b"w"), (bv.KIND_WIDE_PICTURE, 23, b"w1")]
  phone.close()
  server.close()


def test_slow_phone_skips_to_a_keyframe_and_the_stream_stays_whole():
  server, port = _server()
  phone = _connect(server, port)
  for i in range(400):   # 20 s of 40 kB pictures nobody reads
    server.offer(b"{}", bv.KIND_KEYFRAME if i % 20 == 0 else bv.KIND_PICTURE, i, bytes([i % 251]) * 40000)
    server.flush(time.monotonic())
  assert server.clients[0].dropped > 0
  assert server.clients[0].queued <= bv.MAX_QUEUED + 45000
  phone.settimeout(0.2)
  seen, expect_key = [], True
  while True:
    server.flush(time.monotonic())
    try:
      kind, frame_id, payload = _packet(phone)
    except TimeoutError:
      break
    if kind == bv.KIND_SETTINGS:
      continue
    assert payload == bytes([frame_id % 251]) * 40000
    if expect_key or frame_id != seen[-1] + 1:
      assert kind == bv.KIND_KEYFRAME   # after any gap the next picture can be decoded on its own
    expect_key = False
    seen.append(frame_id)
  assert len(seen) > 5
  phone.close()
  server.close()


def test_stuck_and_closed_phones_are_dropped():
  server, port = _server()
  phone = _connect(server, port)
  for i in range(60):
    server.offer(b"{}", bv.KIND_KEYFRAME, i, bytes(40000))
    server.flush(100.0)
  server.flush(100.0 + bv.STALL_S + 1)
  assert not server.clients
  phone.close()
  phone = _connect(server, port)
  assert server.clients
  phone.close()
  end = time.monotonic() + 2
  while server.clients and time.monotonic() < end:
    server.flush(time.monotonic())
  assert not server.clients
  server.close()


def test_only_the_wifi_subnet_connects():
  net = (0xc0a80005, 0xffffff00)   # 192.168.0.5/24
  assert bv.on_subnet("192.168.0.20", net)
  assert not bv.on_subnet("10.0.0.2", net)
  assert not bv.on_subnet("192.168.0.20", None)
  server, port = _server(lambda: net)
  phone = socket.create_connection(("127.0.0.1", port), timeout=2)
  time.sleep(0.05)
  server.accept(time.monotonic())
  assert not server.clients
  assert phone.recv(10) == b""
  phone.close()
  server.close()


def test_settings_carry_the_calibration():
  calib = SimpleNamespace(rpyCalib=[0.0, 0.012, -0.02], height=[1.31], calStatus="calibrated")
  got = json.loads(bv.settings_json(1344, 760, 1141.5, calib))
  assert (got["w"], got["h"], got["f"], got["rpy"], got["cam_h"], got["cal"]) == (1344, 760, 1141.5, [0.0, 0.012, -0.02], 1.31, 1)
  assert json.loads(bv.settings_json(1344, 760, 1141.5))["cal"] == 0


def test_video_can_be_turned_off():
  import os
  import tempfile
  with tempfile.TemporaryDirectory() as d:
    path = os.path.join(d, "bev_udp.json")
    assert bv.read_config(path) == {"enabled": True, "port": bv.DEFAULT_PORT}
    for text, on in (('{"video": false}', False), ('{"enabled": false}', False), ('{"video_port": 6000}', True), ("broken", True)):
      with open(path, "w") as fh:
        fh.write(text)
      assert bv.read_config(path)["enabled"] is on
