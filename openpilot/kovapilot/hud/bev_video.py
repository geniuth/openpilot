"""Road camera video (narrow, and wide when the phone asks) for the ID.4 BEV app's reality view (kr.geniu.id4bev), over TCP on the Wi-Fi.

encoderd already encodes the narrow road camera for the drive log (HEVC, 1344x760, 20 fps, 5 Mbit/s, a keyframe every
second). This process only copies those packets (narrowRoadEncodeData) to the phone, so it adds no camera or encoder work.
The phone finds cars, people and what stands beside the road in it and measures distances while driving; bev_udp carries
the same camera frame ids. A phone that sends b"W" also gets the wide camera (wideRoadEncodeData, encoded for the log too).
Display only: it reads, never sends CAN or changes control. The cabin camera is never read.

Packets, little-endian: b"RV", kind (0 settings JSON, 1 picture, 2 keyframe, 3 wide picture,
4 wide keyframe), 0, camera frame id u32, payload size u32,
payload. Settings: {"codec", "w", "h", "f" focal length [px], "rpy" device from calibrated frame [rad], "cam_h" camera
height [m], "cal" calibrated}. They come first and again whenever they change. A phone that cannot keep up loses pictures
up to the next keyframe, so the picture stays current instead of falling behind.

Only a phone on the comma's Wi-Fi subnet can connect. Without a phone nothing is read.
Settings in /data/bev_udp.json (optional): {"video": true, "video_port": 5773}; "enabled": false turns this off too.
"""
import json
import socket
import struct
import time
from collections import deque

from openpilot.kovapilot.hud import bev_udp

DEFAULT_PORT = 5773
SERVICE, WIDE_SERVICE = "narrowRoadEncodeData", "wideRoadEncodeData"
MAGIC = b"RV"
KIND_SETTINGS, KIND_PICTURE, KIND_KEYFRAME, KIND_WIDE_PICTURE, KIND_WIDE_KEYFRAME = range(5)
HEADER = struct.Struct("<2sBBII")
V4L2_BUF_FLAG_KEYFRAME = 0x8
MAX_CLIENTS = 2
MAX_QUEUED = 400 * 1024   # per camera, about 0.6 s of video; more than this waiting means the phone is behind
STALL_S = 5.0             # a phone that takes nothing for this long is dropped
IDLE_S = 0.2
CONFIG_REFRESH_S = 5.0


def packet(kind, frame_id, payload):
  return HEADER.pack(MAGIC, kind, 0, frame_id & 0xffffffff, len(payload)) + payload


def read_config(path=None):
  config = {"enabled": True, "port": DEFAULT_PORT}
  try:
    with open(path or bev_udp.CONFIG_PATH, encoding="utf-8") as fh:
      loaded = json.load(fh)
    if isinstance(loaded, dict):
      config["enabled"] = bool(loaded.get("enabled", True)) and bool(loaded.get("video", True))
      config["port"] = int(loaded.get("video_port", DEFAULT_PORT))
  except (OSError, ValueError, TypeError):
    pass
  return config


def on_subnet(ip, net):
  """ip is in the (address, netmask) subnet from bev_udp.wifi_net()."""
  if net is None:
    return False
  addr, mask = net
  try:
    return (struct.unpack("!L", socket.inet_aton(ip))[0] & mask) == (addr & mask)
  except OSError:
    return False


class Client:
  """One phone: what is still to be sent, and whether it waits for a keyframe."""

  def __init__(self, sock, now):
    self.sock = sock
    self.queue = deque()
    self.queued = 0
    self.partial = False     # the first packet is already half sent, so it must be finished
    self.started = set()     # cameras whose keyframe was sent (0 narrow, 1 wide); the others wait for one
    self.wide = False
    self.settings = None
    self.progress = now
    self.dropped = 0

  def _push(self, data):
    self.queue.append(memoryview(data))
    self.queued += len(data)

  def offer(self, settings, kind, frame_id, payload):
    cam, key, limit = (kind - 1) // 2, kind % 2 == 0, MAX_QUEUED * (2 if self.wide else 1)
    if cam == 1 and not self.wide:
      return
    if settings != self.settings:
      self._push(packet(KIND_SETTINGS, frame_id, settings))
      self.settings = settings
    if self.queued + len(payload) > limit and self.started:
      head = self.queue[0] if self.partial else None
      self.queue.clear()
      self.queued = 0
      if head is not None:
        self.queue.append(head)
        self.queued = len(head)
      self.started.clear()
      self.settings = None   # it may have been in the dropped part
    if cam not in self.started and (not key or self.queued > limit):
      self.dropped += 1
      return
    if self.settings is None:
      self._push(packet(KIND_SETTINGS, frame_id, settings))
      self.settings = settings
    self.started.add(cam)
    self._push(packet(kind, frame_id, payload))

  def flush(self, now):
    """Send what the socket takes. False when the phone is gone or stuck."""
    if not self.queue:
      self.progress = now
      return True
    while self.queue:
      head = self.queue[0]
      try:
        n = self.sock.send(head)
      except (BlockingIOError, InterruptedError):
        break
      except OSError:
        return False
      self.progress = now
      self.queued -= n
      if n < len(head):
        self.queue[0] = head[n:]
        self.partial = True
        break
      self.queue.popleft()
      self.partial = False
    return now - self.progress < STALL_S

  def gone(self):
    """The phone closed the connection. All it ever sends is b"W": it wants the wide camera too."""
    try:
      data = self.sock.recv(256)
      self.wide = self.wide or b"W" in data
      return data == b""
    except (BlockingIOError, InterruptedError):
      return False
    except OSError:
      return True


class VideoServer:
  def __init__(self, port=DEFAULT_PORT, net=bev_udp.wifi_net):
    self.net = net
    self.clients = []
    self.port = port
    self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    self.sock.bind(("0.0.0.0", port))
    self.sock.listen(2)
    self.sock.setblocking(False)

  def accept(self, now):
    while True:
      try:
        conn, (ip, _port) = self.sock.accept()
      except OSError:
        return
      if not on_subnet(ip, self.net()):
        conn.close()
        continue
      conn.setblocking(False)
      conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
      conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 128 * 1024)
      while len(self.clients) >= MAX_CLIENTS:   # the newest phone wins (an old connection may be a dead one)
        self._drop(self.clients[0])
      self.clients.append(Client(conn, now))

  def _drop(self, client):
    self.clients.remove(client)
    client.sock.close()

  def offer(self, settings, kind, frame_id, payload):
    for client in self.clients:
      client.offer(settings, kind, frame_id, payload)

  def flush(self, now):
    for client in list(self.clients):
      if client.gone() or not client.flush(now):
        self._drop(client)

  def close(self):
    for client in list(self.clients):
      self._drop(client)
    self.sock.close()


def settings_json(width, height, focal, calib=None):
  """Camera settings for the phone's projection. calib: an extrinsicsCalibration message, or None."""
  out = {"codec": "hevc", "w": int(width), "h": int(height), "f": round(float(focal), 2), "rpy": [0.0, 0.0, 0.0], "cam_h": 1.22, "cal": 0}
  rpy = list(bev_udp._get(calib, "rpyCalib", []) or []) if calib is not None else []
  if len(rpy) == 3:
    out["rpy"] = [round(bev_udp._f(x), 4) for x in rpy]
    out["cal"] = int(str(bev_udp._get(calib, "calStatus", "")) == "calibrated")
    cam_h = list(bev_udp._get(calib, "height", []) or [])
    if cam_h and 0.5 < bev_udp._f(cam_h[0]) < 3.0:
      out["cam_h"] = round(bev_udp._f(cam_h[0]), 3)
  return json.dumps(out, separators=(",", ":")).encode()


def main():
  import openpilot.cereal.messaging as messaging
  from openpilot.common.swaglog import cloudlog
  from openpilot.common.transformations.camera import DEVICE_CAMERAS

  config = read_config()
  next_config = 0.0
  server = None
  # opened when a phone first wants them and then kept: msgq never gives reader slots back, loggerd reads these too
  video = wide = None
  sm = messaging.SubMaster(["extrinsicsCalibration", "deviceState", "narrowRoadCameraState"])
  errors = 0
  wide_was = False
  while True:
    now = time.monotonic()
    try:
      if now >= next_config:
        config = read_config()
        next_config = now + CONFIG_REFRESH_S
        if server is not None and (not config["enabled"] or server.port != config["port"]):
          server.close()
          server = None
        if server is None and config["enabled"]:
          server = VideoServer(config["port"])
      if server is None:
        time.sleep(1.0)
        continue
      was_idle = not server.clients
      server.accept(now)
      if not server.clients:
        time.sleep(IDLE_S)
        continue
      if video is None:
        video = messaging.sub_sock(SERVICE, conflate=False, timeout=50)
      elif was_idle:
        messaging.drain_sock_raw(video)   # what piled up without a phone is old
      events = [(e, 0) for e in messaging.drain_sock(video, wait_for_one=True)]
      wanted = any(c.wide for c in server.clients)
      if wanted and wide is None:
        wide = messaging.sub_sock(WIDE_SERVICE, conflate=False, timeout=0)
      elif wide is not None:
        if wanted and wide_was:
          events += [(e, 1) for e in messaging.drain_sock(wide)]
        else:
          messaging.drain_sock_raw(wide)
      wide_was = wanted
      sm.update(0)
      for event, cam in events:
        data = getattr(event, WIDE_SERVICE if cam else SERVICE)
        camera = DEVICE_CAMERAS.get((str(sm["deviceState"].deviceType), str(sm["narrowRoadCameraState"].sensor)))
        if camera is None:
          continue
        road = camera.narrow_road
        calib = sm["extrinsicsCalibration"] if sm.seen["extrinsicsCalibration"] else None
        settings = settings_json(data.width, data.height, road.focal_length * data.width / road.width, calib)   # the narrow camera's; the phone knows the wide lens
        key = bool(data.idx.flags & V4L2_BUF_FLAG_KEYFRAME)
        payload = bytes(data.header) + bytes(data.data) if key else bytes(data.data)
        server.offer(settings, 2 * cam + (KIND_KEYFRAME if key else KIND_PICTURE), data.idx.frameId, payload)
      server.flush(time.monotonic())
      errors = 0
    except Exception as e:
      errors += 1
      if errors == 1 or errors % 200 == 0:
        cloudlog.exception(f"bev_video: failed ({errors}): {e}")
      time.sleep(0.5)


if __name__ == "__main__":
  main()
