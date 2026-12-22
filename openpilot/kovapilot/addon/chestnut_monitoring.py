"""KOVA kova_egpufix_1222 (janpoo 12/22 21:04:41 '순정이라면 살려야지 1.A'): open the chestnut (eGPU) for the stock chestnutState
monitor (system/hardware/chestnut/monitoring.py) by its sysfs bus/devnum instead of from the libusb device list.

Why (12/22 drive 0000084f): at 18:19:07 the eGPU dropped off USB and came back at 18:19:08 as device 4 (it was 3). hardwared made
its libusb context once at 17:51:54; its uevent socket is on the udev group only (/proc/net/netlink Groups 2) and no udevd runs on
the comma, so the list most likely kept the gone device 3: the stock openByVendorIDAndProductID never opened the new one, without
a line, and the drive logged no chestnutState (no 12V / PCIe / overheat checks).
- open: /dev/bus/usb/BBB/DDD of the one device the stock filter passed (the open_device form of flash.py), handed to libusb with
  USBContext.wrapSysDevice; libusb leaves a wrapped fd to the caller, so DevnumHandle.close closes the libusb handle, then the fd.
- the stock list open runs only where this cannot try: a libusb without wrap_sys_device, a device without bus/devnum (as before).
- nothing found (0 or 2+ devices, another product string): as the stock code, nothing is opened or sent.
- lines: a failed open at most every 30 s (cloudlog.warning: why, bus/dev, how many in a row, for how long), one when it opens
  again (after how many seconds, at most every 30 s), one at the first open; nothing else while it stays open.
- anything raised in here is caught: the monitor thread goes on to its next round (1 s later, as the stock loop).
KOVA: 다시 붙어 번호가 바뀌어도 sysfs 번호로 바로 엶, 못 열면 30초에 한 줄, 다시 열면 한 줄, 평소엔 처음 열 때 한 줄.
"""
import errno
import os
import time

import usb1

from openpilot.common.swaglog import cloudlog

USB_DEV_ROOT = "/dev/bus/usb"
LINE_INTERVAL_S = 30.  # at most one failed-open line (and one opened-again line) per 30 s


class DevnumHandle:
  """libusb handle on a device node opened here: close() closes the libusb handle first, then the fd (libusb does not close it)."""

  def __init__(self, handle, fd: int, busnum: int, devnum: int, on_close=None):
    self._handle = handle
    self._fd = fd
    self.busnum = busnum
    self.devnum = devnum
    self._on_close = on_close

  def controlRead(self, *args, **kwargs):
    if self._handle is None:
      raise usb1.USBErrorNoDevice()
    return self._handle.controlRead(*args, **kwargs)

  def close(self) -> None:
    handle, self._handle = self._handle, None
    fd, self._fd = self._fd, -1
    on_close, self._on_close = self._on_close, None
    try:
      if handle is not None:
        handle.close()
    except Exception as e:
      cloudlog.warning(f"kova chestnut: libusb close failed bus {self.busnum} dev {self.devnum}: {type(e).__name__}: {e}")
    finally:
      if fd >= 0:
        try:
          os.close(fd)
        except OSError as e:
          cloudlog.warning(f"kova chestnut: fd close failed bus {self.busnum} dev {self.devnum}: {errno.errorcode.get(e.errno, e.errno)}")
      if on_close is not None:
        on_close()

  def __del__(self):
    # a dropped handle must not keep the device node open (the stock loop always closes it, this is only a net)
    try:
      self.close()
    except Exception:
      pass


class ChestnutOpener:
  def __init__(self, clock=time.monotonic, dev_root: str = USB_DEV_ROOT):
    self.clock = clock
    self.dev_root = dev_root
    self.opens = 0              # opened by devnum
    self.fails = 0              # failed opens in a row
    self.fail_since: float | None = None
    self.closed_at: float | None = None  # when the last handle was closed (a failed read, the device went away)
    self.last: tuple[int, int] | None = None
    self.last_fail_line: float | None = None
    self.last_open_line: float | None = None
    self.quiet_opens = 0        # opened-again lines held back by the 30 s limit
    self.stock_note = False     # the one line that says the stock list open is used

  def open(self, context, devices: list[dict]) -> tuple[object | None, list[dict]]:
    """(handle, devices for the stock list open): a handle and [] when opened here, (None, []) when this open failed (the stock
    open would aim at the same node, or at a gone one), (None, devices) to leave it to the stock code as it is."""
    if len(devices) != 1:
      return None, devices
    device = devices[0]
    try:
      return self._open(context, device, devices)
    except Exception as e:
      bus, dev = (device.get("busnum"), device.get("devnum")) if isinstance(device, dict) else (None, None)
      self._failed(f"{type(e).__name__}: {e}", bus, dev)
      return None, []

  def _open(self, context, device: dict, devices: list[dict]):
    busnum, devnum = device.get("busnum"), device.get("devnum")
    if not isinstance(busnum, int) or not isinstance(devnum, int) or busnum <= 0 or devnum <= 0:
      self._use_stock(f"no sysfs bus/devnum ({busnum}/{devnum})")
      return None, devices
    if not hasattr(context, "wrapSysDevice"):
      self._use_stock("python-libusb1 without wrapSysDevice")
      return None, devices
    try:
      fd = os.open(os.path.join(self.dev_root, f"{busnum:03d}", f"{devnum:03d}"), os.O_RDWR)
    except OSError as e:
      self._failed(errno.errorcode.get(e.errno, str(e.errno)), busnum, devnum)
      return None, []
    try:
      handle = context.wrapSysDevice(fd)
    except NotImplementedError:
      self._close_fd(fd)
      self._use_stock("libusb without wrap_sys_device")
      return None, devices
    except usb1.USBError as e:
      self._close_fd(fd)
      self._failed(type(e).__name__, busnum, devnum)
      return None, []
    except BaseException:
      self._close_fd(fd)
      raise
    held = DevnumHandle(handle, fd, busnum, devnum, on_close=self._closed)
    try:
      self._opened(busnum, devnum)
    except Exception:
      pass  # a line that cannot be written must not lose the open handle
    return held, []

  @staticmethod
  def _close_fd(fd: int) -> None:
    try:
      os.close(fd)
    except OSError:
      pass

  def _use_stock(self, why: str) -> None:
    if not self.stock_note:
      self.stock_note = True
      cloudlog.warning(f"kova chestnut: cannot open by devnum ({why}), the stock list open is used")

  def _failed(self, why: str, busnum, devnum) -> None:
    now = self.clock()
    if self.fails == 0:
      self.fail_since = now if self.closed_at is None else self.closed_at
    self.fails += 1
    if self.last_fail_line is None or now - self.last_fail_line >= LINE_INTERVAL_S:
      self.last_fail_line = now
      since = self.fail_since if self.fail_since is not None else now
      cloudlog.warning(f"kova chestnut: open failed {why} bus {busnum} dev {devnum}, {self.fails} in a row over {now - since:.1f} s")

  def _opened(self, busnum: int, devnum: int) -> None:
    now = self.clock()
    if self.opens == 0 and self.fails == 0 and self.closed_at is None:
      cloudlog.info(f"kova chestnut: opened bus {busnum} dev {devnum} by devnum")
    elif self.last_open_line is None or now - self.last_open_line >= LINE_INTERVAL_S:
      self.last_open_line = now
      since = self.closed_at if self.closed_at is not None else (self.fail_since if self.fail_since is not None else now)
      was = f"bus {self.last[0]} dev {self.last[1]}" if self.last is not None else "none"
      held = f", {self.quiet_opens} more opens since the last line" if self.quiet_opens else ""
      line = f"kova chestnut: opened again bus {busnum} dev {devnum} after {now - since:.1f} s ({self.fails} failed opens, was {was}{held})"
      cloudlog.warning(line)
      self.quiet_opens = 0
    else:
      self.quiet_opens += 1
    self.opens += 1
    self.fails = 0
    self.fail_since = None
    self.closed_at = None
    self.last = (busnum, devnum)

  def _closed(self) -> None:
    self.closed_at = self.clock()


OPENER = ChestnutOpener()


def open_chestnut(context, devices: list[dict]):
  """The stock monitor calls this before its list open: returns (handle, devices), see ChestnutOpener.open."""
  return OPENER.open(context, devices)
