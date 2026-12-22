"""KOVA kova_egpufix_1222 (janpoo 12/22 21:04:41 '순정이라면 살려야지 1.A'): the stock chestnutState monitor keeps going after the
eGPU drops off USB and comes back with a new device number.

12/22 drive 0000084f: 18:19:07 'usb 4-1.1: USB disconnect, device number 3', 18:19:08 'new SuperSpeed USB device number 4'; hardwared
(17:51:54) never opened it again and the drive logged no chestnutState. The fake libusb here keeps the device list it made at the
start, as the comma's libusb most likely does with no udevd (its uevent socket is on the udev group only).
- re-attach 3 -> 4: the stock code (the KOVA line made a no-op = the stock lines only) never opens it again and sends nothing; the
  fixed code opens the new node within one round (1 s) and the messages go on.
- no re-attach: the stock and the fixed code send the same chestnutState values (all fields, the log time aside) in the same rounds.
- lines: a failed open at most every 30 s, one line when it opens again, one line at the first open and nothing else otherwise.
- fds: 1,000 rounds of failed and good opens leave no fd open; nothing found (0, 2, another name, the ROM loader) = the stock code.
- an error raised in the KOVA block does not stop the monitor; a libusb without wrap_sys_device uses the stock list open.
- the stock file: the stock lines byte for byte (comma master / v1.0 blob 3a8b21f6, 12/22) plus two KOVA lines.
No real USB and no real waiting: fake sysfs, fake /dev nodes (files), a fake libusb context, a fake clock.
KOVA: 다시 붙어 번호가 바뀌어도 감시가 이어짐(순정은 못 엶), 평소엔 보내는 값과 차례가 순정과 같음, 글은 30초에 한 줄.
"""
import errno
import hashlib
import os
import struct
import types
from pathlib import Path

import pytest
import usb1

import openpilot.cereal.messaging as messaging
from openpilot.common.hardware import usb as hw_usb
from openpilot.kovapilot.addon import chestnut_monitoring as cm
from openpilot.system.hardware.chestnut import monitoring

STOCK_BLOB = "3a8b21f61b71bea89415c9a8d01725d66049b55f"  # comma master and v1.0 monitoring.py, the same as our base f3928203b (12/22)
KOVA_MARK = "# KOVA kova_egpufix_1222"
EGPU = "4-1.1"
T0 = 1000.0


class World:
  """sysfs (USB_DEVICES_PATH), /dev/bus/usb nodes, the eGPU's answers, the clock and the scripted events, all in one folder."""

  def __init__(self, path: Path):
    self.sys = path / "sys"
    self.dev = path / "dev"
    self.sys.mkdir()
    self.dev.mkdir()
    self.now = T0
    self.round = 0
    self.present: dict[tuple[int, int], tuple[int, int]] = {}  # (bus, dev) -> (vid, pid)
    self.events: list[tuple[float, object]] = []
    self.sent: list[tuple[int, float, bool, dict]] = []
    self.calls: list[str] = []
    self.lines: list[tuple[str, str]] = []
    self.reads = 0
    self.read_fail_at: set[int] = set()
    self.wrap_error: BaseException | None = None
    self.gpu_seen = False
    self.gpu_alive = False
    self.os_opens = 0
    self.os_closes = 0

  def plug(self, devnum=3, busnum=4, name=EGPU, vid=0x3801, pid=0x0001, product=hw_usb.CHESTNUT_USB_PRODUCT, node=True):
    d = self.sys / name
    d.mkdir()
    for f, v in (("idVendor", f"{vid:04x}"), ("idProduct", f"{pid:04x}"), ("product", product), ("busnum", busnum),
                 ("devnum", devnum), ("speed", 5000), ("manufacturer", "comma.ai")):
      (d / f).write_text(f"{v}\n")
    if node:
      self.make_node(busnum, devnum)
    self.present[(busnum, devnum)] = (vid, pid)

  def make_node(self, busnum, devnum):
    p = self.dev / f"{busnum:03d}" / f"{devnum:03d}"
    p.parent.mkdir(exist_ok=True)
    p.write_bytes(b"")

  def unplug(self, name=EGPU):
    d = self.sys / name
    key = (int((d / "busnum").read_text()), int((d / "devnum").read_text()))
    for f in d.iterdir():
      f.unlink()
    d.rmdir()
    node = self.dev / f"{key[0]:03d}" / f"{key[1]:03d}"
    if node.exists():
      node.unlink()
    self.present.pop(key, None)

  def at(self, t, fn):
    self.events.append((T0 + t, fn))

  def tick(self, dt):
    self.now += dt
    self.round += 1
    for ev in [e for e in self.events if e[0] <= self.now]:
      self.events.remove(ev)
      ev[1]()

  def answer(self, request, value, length):
    self.reads += 1
    if self.reads in self.read_fail_at:
      raise usb1.USBErrorTimeout()
    n = self.reads
    if request == 0xC0:
      return struct.pack('<Hh?', 13400 + (n * 37) % 600, 900 + (n * 13) % 400 - 200, n % 17 == 0)
    assert (request, value, length) == (0xE4, 0xB450, 1)
    return bytes([0x78 if n % 23 else 0x11])


class FakeHandle:
  def __init__(self, world: World, key, via):
    self.world, self.key, self.via, self.closed = world, key, via, False

  def controlRead(self, request_type, request, value, index, length, timeout=0):
    assert not self.closed
    if self.key not in self.world.present:
      raise usb1.USBErrorNoDevice()  # the kernel marks the old fd's device gone: every request ENODEV
    return self.world.answer(request, value, length)

  def close(self):
    assert not self.closed
    self.closed = True
    self.world.calls.append(f"close {self.via} {self.key}")


class FakeListContext:
  """libusb whose device list is made once, at the context's start (no hotplug event ever reaches it)."""

  def __init__(self, world: World):
    self.world = world
    self.listed = dict(world.present)

  def __enter__(self):
    return self

  def __exit__(self, *exc):
    return False

  def openByVendorIDAndProductID(self, vid, pid, skip_on_error=False):
    self.world.calls.append("list open")
    for key, ids in self.listed.items():
      if ids == (vid, pid):
        if key not in self.world.present:
          raise usb1.USBErrorNoDevice()
        return FakeHandle(self.world, key, "list")
    return None


class FakeContext(FakeListContext):
  def wrapSysDevice(self, fd):
    self.world.calls.append("wrap")
    os.fstat(fd)
    if self.world.wrap_error is not None:
      raise self.world.wrap_error
    bus_s, dev_s = os.readlink(f"/proc/self/fd/{fd}").split("/")[-2:]
    key = (int(bus_s), int(dev_s))
    if key not in self.world.present:
      raise usb1.USBErrorNoDevice()
    return FakeHandle(self.world, key, "wrap")


class Rounds:
  def __init__(self, world: World, n: int):
    self.world, self.n, self.i = world, n, 0

  def is_set(self):
    return self.i >= self.n

  def wait(self, timeout):
    self.i += 1
    self.world.tick(timeout)


def make_world(path: Path, mp) -> World:
  w = World(path)
  mp.setattr(hw_usb, "USB_DEVICES_PATH", w.sys)
  mp.setattr(hw_usb, "TYPEC_CC_ORIENTATION_PATH", path / "no_typec")
  mp.setattr(cm, "cloudlog", types.SimpleNamespace(info=lambda s: w.lines.append(("info", s)),
                                                   warning=lambda s: w.lines.append(("warning", s))))
  mp.setattr(cm, "OPENER", cm.ChestnutOpener(clock=lambda: w.now, dev_root=str(w.dev)))

  def counted_open(p, flags):
    fd = os.open(p, flags)
    w.os_opens += 1
    return fd

  def counted_close(fd):
    os.close(fd)
    w.os_closes += 1
  mp.setattr(cm, "os", types.SimpleNamespace(open=counted_open, close=counted_close, path=os.path, O_RDWR=os.O_RDWR))

  class SM:
    def __init__(self, services):
      self.alive, self.valid, self.seen = {}, {}, {}
      self.msg = None

    def update(self, timeout=0):
      self.seen['chestnutGpuState'] = w.gpu_seen
      self.alive['chestnutGpuState'] = w.gpu_alive
      self.valid['chestnutGpuState'] = w.gpu_alive and w.round % 11 != 0
      m = messaging.new_message('chestnutGpuState')
      m.chestnutGpuState.tempC = 40. + w.round % 7
      m.chestnutGpuState.gpuClockMhz = 1200 + w.round % 5
      self.msg = m.chestnutGpuState.as_reader()

    def __getitem__(self, k):
      return self.msg

  class PM:
    def __init__(self, services):
      pass

    def send(self, name, msg):
      assert name == 'chestnutState'
      w.sent.append((w.round, round(w.now, 3), msg.valid, msg.chestnutState.to_dict()))

  mp.setattr(monitoring, "messaging", types.SimpleNamespace(new_message=messaging.new_message, PubMaster=PM, SubMaster=SM))
  return w


def run(w: World, mp, rounds: int, stock: bool, wrap=True):
  mp.setattr(monitoring.usb1, "USBContext", lambda: (FakeContext if wrap else FakeListContext)(w))
  if stock:
    mp.setattr(monitoring, "open_chestnut", lambda context, devices: (None, devices))  # the KOVA line as nothing = the stock lines
  else:
    mp.setattr(monitoring, "open_chestnut", cm.open_chestnut)
  monitoring.chestnut_state_thread(Rounds(w, rounds))


def two_worlds(tmp_path, monkeypatch, setup, rounds, wrap=True):
  """Run the stock and the fixed code on the same scripted world; returns (stock world, fixed world)."""
  out = []
  for stock in (True, False):
    p = tmp_path / ("stock" if stock else "fixed")
    p.mkdir()
    with monkeypatch.context() as mp:
      w = make_world(p, mp)
      setup(w)
      run(w, mp, rounds, stock, wrap=wrap)
      out.append(w)
  return out


def test_reattach_stock_stays_closed_fixed_opens_within_one_round(tmp_path, monkeypatch):
  def setup(w):
    w.plug(devnum=3)
    w.at(5.0, w.unplug)                    # 18:19:07 'USB disconnect, device number 3'
    w.at(6.0, lambda: w.plug(devnum=4))    # 18:19:08 'new SuperSpeed USB device number 4'
  stock, fixed = two_worlds(tmp_path, monkeypatch, setup, 400)
  cut = T0 + 5.0 + 0.1
  pre_s = [s for s in stock.sent if s[1] <= cut]
  pre_f = [s for s in fixed.sent if s[1] <= cut]
  # before it drops both send the same; the read on the gone device fails once (valid False) in both
  assert pre_s == pre_f and len(pre_s) >= 45
  assert pre_s[-1][2] is False and all(s[2] for s in pre_s[:-1])
  # the stock code: never again (as the car on 12/22), it keeps aiming at the gone device 3 of its list
  assert [s for s in stock.sent if s[1] > cut] == []
  assert stock.calls.count("list open") >= 300 and "wrap" not in stock.calls
  # the fixed code: the new device 4 within one round (1 s) of its plug, then 10 Hz again
  after = [s for s in fixed.sent if s[1] > cut]
  assert after and after[0][1] - (T0 + 6.0) <= 1.0 + 1e-6
  assert all(s[2] for s in after) and len(after) >= 300
  assert "list open" not in fixed.calls
  assert fixed.calls.count("wrap") == 2 and "close wrap (4, 3)" in fixed.calls
  assert fixed.lines[0] == ("info", "kova chestnut: opened bus 4 dev 3 by devnum")
  assert fixed.lines[1][0] == "warning" and "opened again bus 4 dev 4 after" in fixed.lines[1][1]
  assert "(0 failed opens, was bus 4 dev 3)" in fixed.lines[1][1]
  assert len(fixed.lines) == 2
  assert fixed.os_opens == fixed.os_closes == 2  # the one open at the end is closed by the stock finally


def test_reattach_same_number_back(tmp_path, monkeypatch):
  def setup(w):
    w.plug(devnum=3)
    w.at(2.0, w.unplug)
    w.at(2.05, lambda: w.plug(devnum=3))  # back before the next round, the same number: both open it again
  stock, fixed = two_worlds(tmp_path, monkeypatch, setup, 120)
  assert stock.sent == fixed.sent
  assert len([s for s in fixed.sent if s[1] > T0 + 3.5]) >= 50


@pytest.mark.parametrize("fails", [(), (7, 8, 40, 41, 42, 133, 300, 301)])
def test_no_reattach_same_values_and_rounds_as_stock(tmp_path, monkeypatch, fails):
  def setup(w):
    w.plug(devnum=3)
    w.read_fail_at = set(fails)
    w.gpu_seen = True
    w.at(3.0, lambda: setattr(w, "gpu_alive", True))
    w.at(9.0, lambda: setattr(w, "gpu_alive", False))
    w.at(12.0, lambda: setattr(w, "gpu_alive", True))
  stock, fixed = two_worlds(tmp_path, monkeypatch, setup, 300)
  assert stock.sent == fixed.sent
  assert len(stock.sent) >= 250
  assert any(not s[2] for s in stock.sent) and any(s[2] for s in stock.sent)
  assert stock.sent[0][3]["supplyVoltage"] >= 13400
  if not fails:
    assert fixed.lines == [("info", "kova chestnut: opened bus 4 dev 3 by devnum")]
  else:
    assert len(fixed.lines) >= 2 and all("opened again" in s or "opened bus 4 dev 3" in s for _, s in fixed.lines)


def test_failed_open_one_line_per_30_s_then_one_line_when_it_opens(tmp_path, monkeypatch):
  def setup(w):
    w.plug(devnum=4, node=False)  # in sysfs, no node yet: ENOENT
    w.at(100.5, lambda: w.make_node(4, 4))
  _, fixed = two_worlds(tmp_path, monkeypatch, setup, 200)
  fails = [s for lvl, s in fixed.lines if "open failed" in s]
  assert len(fails) == 4  # t = 0, 30, 60, 90 of the 101 s
  assert all(lvl == "warning" for lvl, s in fixed.lines if "open failed" in s)
  assert "open failed ENOENT bus 4 dev 4, 1 in a row over 0.0 s" in fails[0] and "31 in a row over 30.0 s" in fails[1]
  opened = [s for lvl, s in fixed.lines if "opened again" in s]
  assert len(opened) == 1 and "after 101.0 s (101 failed opens, was none)" in opened[0]
  assert len(fixed.lines) == 5
  assert fixed.sent and fixed.sent[0][1] == pytest.approx(T0 + 101.0)


def test_open_then_read_fail_loop_lines_held_to_one_per_30_s(tmp_path, monkeypatch):
  def setup(w):
    w.plug(devnum=3)
    w.read_fail_at = set(range(1, 100000, 2))  # a read fails every round: open, fail, close, open ...
  _, fixed = two_worlds(tmp_path, monkeypatch, setup, 120)
  assert len(fixed.sent) == 120 and not any(s[2] for s in fixed.sent)
  again = [s for _, s in fixed.lines if "opened again" in s]
  assert len(fixed.lines) == 1 + len(again) and len(again) == 4  # 120 s: the first open, then t = 1, 31, 61, 91
  assert "29 more opens since the last line" in again[1]


def test_no_fd_left_after_1000_rounds_of_failed_and_good_opens(tmp_path, monkeypatch):
  def setup(w):
    w.plug(devnum=3)

    def churn():
      k = w.round % 4
      if k == 0:
        w.read_fail_at.add(w.reads + 1)
      elif k == 1:
        w.wrap_error = usb1.USBErrorIO()
      elif k == 2:
        w.wrap_error = None
        node = w.dev / "004" / "003"
        if node.exists():
          node.unlink()
      else:
        w.make_node(4, 3)
      w.events.append((w.now + 0.01, churn))
    w.events.append((w.now + 0.01, churn))

  def our_fds():
    out = []
    for f in os.listdir("/proc/self/fd"):
      try:
        if str(tmp_path) in os.readlink(f"/proc/self/fd/{f}"):
          out.append(f)
      except OSError:
        pass
    return out
  _, fixed = two_worlds(tmp_path, monkeypatch, setup, 1000)
  assert our_fds() == []
  assert fixed.os_opens == fixed.os_closes >= 450
  assert fixed.calls.count("wrap") >= 400
  assert sum(1 for c in fixed.calls if c.startswith("close wrap")) >= 200


@pytest.mark.parametrize("case", ["none", "two", "another_name", "rom_loader"])
def test_nothing_found_is_the_stock_code(tmp_path, monkeypatch, case):
  def setup(w):
    if case == "two":
      w.plug(devnum=3)
      w.plug(devnum=5, name="4-1.2")
    elif case == "another_name":
      w.plug(devnum=3, product="custom deadbeef-CLEAN")
    elif case == "rom_loader":
      w.plug(devnum=3, vid=0x174C, pid=0x2464, product="USB 3.2 PCIe TinyEnclosure")
  stock, fixed = two_worlds(tmp_path, monkeypatch, setup, 60)
  assert stock.sent == fixed.sent == []
  assert stock.calls == fixed.calls == []
  assert fixed.lines == [] and fixed.os_opens == 0


@pytest.mark.parametrize("error", [ValueError("bad"), RuntimeError("x"), OSError(errno.EIO, "io"), TypeError("t"), KeyError("k"),
                                   usb1.USBErrorAccess(), usb1.USBErrorBusy()], ids=lambda e: type(e).__name__)
def test_errors_in_the_kova_block_do_not_stop_the_monitor(tmp_path, monkeypatch, error):
  def setup(w):
    w.plug(devnum=3)
    w.wrap_error = error
    w.at(20.5, lambda: setattr(w, "wrap_error", None))
  _, fixed = two_worlds(tmp_path, monkeypatch, setup, 100)
  assert fixed.sent and fixed.sent[0][1] == pytest.approx(T0 + 21.0)
  assert len(fixed.sent) == 100 - 21
  assert [lvl for lvl, s in fixed.lines] == ["warning", "warning"]
  assert type(error).__name__ in fixed.lines[0][1] and "opened again" in fixed.lines[1][1]
  assert fixed.os_opens == fixed.os_closes == 22  # 21 failed (each fd closed at once) + the good one, closed by the stock finally


def test_odd_sysfs_numbers_and_unopenable_nodes_do_not_raise(tmp_path, monkeypatch):
  lines = []
  monkeypatch.setattr(cm, "cloudlog", types.SimpleNamespace(info=lines.append, warning=lines.append))
  opener = cm.ChestnutOpener(clock=lambda: 0.0, dev_root=str(tmp_path))
  ctx = types.SimpleNamespace(wrapSysDevice=lambda fd: pytest.fail("no wrap expected"))
  for dev in ({"busnum": "4", "devnum": 3}, {"busnum": 4, "devnum": None}, {"busnum": 0, "devnum": 0}, {"busnum": -1, "devnum": 2}, {}):
    assert opener.open(ctx, [dev]) == (None, [dev])  # the stock list open, as before
  assert opener.open(ctx, [{"busnum": 4, "devnum": 3}]) == (None, [])  # no node: failed (the stock open would aim at the same node)
  node = tmp_path / "004" / "003"
  node.parent.mkdir()
  node.write_bytes(b"")
  node.chmod(0)
  if os.geteuid() != 0:
    assert opener.open(ctx, [{"busnum": 4, "devnum": 3}]) == (None, [])  # EACCES
  assert opener.fails >= 1
  assert opener.open(ctx, []) == (None, []) and opener.open(ctx, [{}, {}]) == (None, [{}, {}])
  assert opener.open(ctx, [None]) == (None, [])  # not a sysfs dict: caught, nothing raised
  assert len(lines) == 2  # the one 'stock list open is used' line + the first failed-open line (the rest within 30 s)


def test_a_line_that_cannot_be_written_does_not_lose_the_handle(tmp_path, monkeypatch):
  node = tmp_path / "004" / "003"
  node.parent.mkdir()
  node.write_bytes(b"")

  def boom(s):
    raise RuntimeError("log")
  monkeypatch.setattr(cm, "cloudlog", types.SimpleNamespace(info=boom, warning=boom))
  opener = cm.ChestnutOpener(clock=lambda: 0.0, dev_root=str(tmp_path))
  inner = types.SimpleNamespace(close=lambda: None, controlRead=lambda *a, **k: b"\x78")
  h, devices = opener.open(types.SimpleNamespace(wrapSysDevice=lambda fd: inner), [{"busnum": 4, "devnum": 3}])
  assert isinstance(h, cm.DevnumHandle) and devices == []
  assert h.controlRead(0xC0, 0xE4, 0xB450, 0, 1, timeout=100) == b"\x78"
  h.close()
  assert h._fd == -1


@pytest.mark.parametrize("how", ["no_attribute", "not_implemented"])
def test_libusb_without_wrap_uses_the_stock_list_open(tmp_path, monkeypatch, how):
  def setup(w):
    w.plug(devnum=3)
    if how == "not_implemented":
      w.wrap_error = NotImplementedError()
  stock, fixed = two_worlds(tmp_path, monkeypatch, setup, 80, wrap=how != "no_attribute")
  assert stock.sent == fixed.sent and len(fixed.sent) == 80
  assert fixed.calls.count("list open") == 1
  assert len([s for _, s in fixed.lines if "the stock list open is used" in s]) == 1 and len(fixed.lines) == 1
  assert fixed.os_opens == fixed.os_closes


def test_close_closes_libusb_first_then_the_fd(tmp_path):
  node = tmp_path / "003"
  node.write_bytes(b"")
  fd = os.open(node, os.O_RDWR)
  order = []

  class H:
    def close(self):
      os.fstat(fd)  # libusb closes its handle while our fd is still open
      order.append("libusb")

    def controlRead(self, *a, **k):
      return b"\x01"
  h = cm.DevnumHandle(H(), fd, 4, 3, on_close=lambda: order.append("on_close"))
  assert h.controlRead(0xC0, 0xE4, 0xB450, 0, 1, timeout=100) == b"\x01"
  h.close()
  with pytest.raises(OSError) as e:
    os.fstat(fd)
  assert e.value.errno == errno.EBADF
  assert order == ["libusb", "on_close"]
  h.close()
  assert order == ["libusb", "on_close"]
  with pytest.raises(usb1.USBErrorNoDevice):
    h.controlRead(0xC0, 0xE4, 0xB450, 0, 1, timeout=100)


def test_stock_lines_byte_for_byte_plus_two_kova_lines():
  lines = Path(monitoring.__file__).read_bytes().decode().splitlines(keepends=True)
  kova = [ln for ln in lines if KOVA_MARK in ln]
  assert len(kova) == 2
  assert kova[0].startswith("from openpilot.kovapilot.addon.chestnut_monitoring import open_chestnut  ")
  assert kova[1].startswith("          handle, devices = open_chestnut(context, devices)  ")
  stock = "".join(ln for ln in lines if KOVA_MARK not in ln).encode()
  assert hashlib.sha1(b"blob %d\0" % len(stock) + stock).hexdigest() == STOCK_BLOB
