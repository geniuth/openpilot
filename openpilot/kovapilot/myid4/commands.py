"""Shell commands from the owner's MyID4 app (git pull, reboot, ...), one at a time, output kept for polling.

Off unless "allow_commands": true is set in /data/wayon_local/config.json. A command starts only with the car
off (IsOffroad). When the car starts, a typed command is stopped: a delayed "sudo reboot" must never fire while
driving. The presets are left to finish (half a git checkout is worse) and check IsOffroad again before rebooting.
"""
import asyncio
import os
import signal
import time
import uuid
from pathlib import Path

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

WORK_DIR = os.getenv("MYID4_COMMAND_DIR", "/data/openpilot")
MAX_COMMAND_CHARS = 2000
MAX_OUTPUT_CHARS = 100_000  # the newest part is kept
TIMEOUT_S = 1200.0
WATCH_S = 0.5
KILL_GRACE_S = 5.0

UPDATE = """set -e
echo "== git pull"
git pull --ff-only --no-recurse-submodules
echo "== submodules"
git submodule sync --recursive
git submodule update --init --recursive --depth 1
if [ -x tools/lfs.sh ]; then echo "== lfs"; ./tools/lfs.sh pull; fi
git log -1 --format='== %h %s'
"""
REBOOT = """if [ "$(cat "${PARAMS_ROOT:-/data/params}/d/IsOffroad" 2>/dev/null)" != 1 ]; then
  echo "The car is on: not rebooting"; exit 1
fi
echo "== reboot"; sync; sudo reboot
"""
PRESETS = {
  "status": "git status -sb | head -20; git log -3 --format='%h %ad %s' --date=format:'%m-%d %H:%M'; uptime; df -h /data | tail -1",
  "update": UPDATE,
  "reboot": REBOOT,
  "update_reboot": UPDATE + REBOOT,
}


def is_offroad() -> bool:
  return Params().get_bool("IsOffroad")


def boot_id() -> str:
  try:
    return Path("/proc/sys/kernel/random/boot_id").read_text().strip()
  except OSError:
    return ""


class CommandError(Exception):
  def __init__(self, status: int, code: str):
    super().__init__(code)
    self.status = status
    self.code = code


class CommandRunner:
  def __init__(self, offroad=is_offroad, work_dir: str = WORK_DIR, timeout_s: float = TIMEOUT_S):
    self.offroad = offroad
    self.work_dir = work_dir
    self.timeout_s = timeout_s
    self.job: dict | None = None
    self.proc: asyncio.subprocess.Process | None = None
    self.task: asyncio.Task | None = None
    self.stop_reason: str | None = None

  @property
  def running(self) -> bool:
    return self.job is not None and self.job["state"] == "running"

  def snapshot(self) -> dict:
    return {"offroad": bool(self.offroad()), "bootId": boot_id(), "job": self.job}

  async def start(self, preset: str | None, command: str | None) -> dict:
    if preset:
      script = PRESETS.get(preset)
      if script is None:
        raise CommandError(400, "unknown_preset")
    else:
      script = (command or "").strip()
      if not script or len(script) > MAX_COMMAND_CHARS or "\0" in script:
        raise CommandError(400, "bad_command")
    if self.running:
      raise CommandError(409, "busy")
    if not self.offroad():
      raise CommandError(423, "onroad")

    self.stop_reason = None
    self.job = {"id": uuid.uuid4().hex, "preset": preset or None, "command": preset or script, "state": "running",
                "output": "", "exitCode": None, "reason": None, "startedAt": time.time(), "finishedAt": None}  # noqa: TID251
    cloudlog.event("myid4_command", preset=preset, command=None if preset else script)
    env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "LD_PRELOAD")}
    env.update(GIT_TERMINAL_PROMPT="0", GIT_PAGER="cat", PAGER="cat", TERM="dumb", LC_ALL="C.UTF-8")
    try:
      self.proc = await asyncio.create_subprocess_exec(
        "bash", "-c", script, cwd=self.work_dir, env=env, start_new_session=True,
        stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
    except OSError as e:
      self.job.update(state="done", exitCode=127, output=str(e), finishedAt=time.time())  # noqa: TID251
      return self.job
    self.task = asyncio.ensure_future(self._follow(self.proc, self.job))
    return self.job

  def stop(self, reason: str = "stopped") -> bool:
    if not self.running:
      return False
    self.stop_reason = self.stop_reason or reason
    return True

  async def _read(self, proc, job: dict) -> None:
    while chunk := await proc.stdout.read(8192):
      job["output"] = (job["output"] + chunk.decode("utf-8", "replace"))[-MAX_OUTPUT_CHARS:]

  async def _signal(self, proc, sig: signal.Signals) -> None:
    # The group can hold root processes (sudo ...), which this user may not signal itself.
    try:
      os.killpg(proc.pid, sig)
    except ProcessLookupError:
      return
    except PermissionError:
      pass
    try:
      killer = await asyncio.create_subprocess_exec("sudo", "-n", "kill", f"-{int(sig)}", "--", f"-{proc.pid}",
                                                    stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
      await killer.wait()
    except OSError:
      pass

  async def _follow(self, proc, job: dict) -> None:
    reader = asyncio.ensure_future(self._read(proc, job))
    waiter = asyncio.ensure_future(proc.wait())
    deadline = time.monotonic() + self.timeout_s
    try:
      while True:
        done, _ = await asyncio.wait([waiter], timeout=WATCH_S)
        if done:
          break
        if self.stop_reason is None:
          if time.monotonic() > deadline:
            self.stop_reason = "timeout"
          elif job["preset"] is None and not self.offroad():
            self.stop_reason = "onroad"
        if self.stop_reason is not None:
          await self._signal(proc, signal.SIGTERM)
          done, _ = await asyncio.wait([waiter], timeout=KILL_GRACE_S)
          await self._signal(proc, signal.SIGKILL)  # also whatever outlived the shell
          break
      await asyncio.wait([waiter], timeout=KILL_GRACE_S)
      # A background child can hold the pipe open: do not wait for it for ever.
      await asyncio.wait([reader], timeout=2.0)
    finally:
      reader.cancel()
      job.update(state="done", exitCode=proc.returncode, reason=self.stop_reason, finishedAt=time.time())  # noqa: TID251
