"""MyID4 app commands: who may run them, only with the car off, and what happens when the car starts."""
import asyncio
import json
import sys
import time

import pytest

from openpilot.kovapilot.gateway import DEVICE_PACKAGES

if DEVICE_PACKAGES.is_dir():
  sys.path.insert(0, str(DEVICE_PACKAGES))
pytest.importorskip("aiohttp")
from aiohttp.test_utils import TestClient, TestServer

from openpilot.kovapilot.myid4 import commands
from openpilot.kovapilot.myid4 import local_cloud as wlc


class Car:
  off = True

  def __call__(self):
    return self.off


def scenario(tmp_path, steps, allow=True, timeout_s=30.0):
  cloud_config = tmp_path / "wayon_cloud.json"
  cloud_config.write_text(json.dumps({"endpoint": "http://127.0.0.1:8770", "token": "device"}))
  cloud = wlc.LocalCloud(root=tmp_path / "local", cloud_config=cloud_config)
  if allow:
    path = tmp_path / "local" / "config.json"
    path.write_text(json.dumps({**json.loads(path.read_text()), "allow_commands": True}))
  car = Car()
  runner = commands.CommandRunner(offroad=car, work_dir=str(tmp_path), timeout_s=timeout_s)
  live = {"Authorization": f"Bearer {cloud.config['live_token']}"}

  async def go():
    async with TestClient(TestServer(wlc.create_app(cloud, runner))) as client:
      async def post(body, headers=live, path="/api/command"):
        r = await client.post(path, json=body, headers=headers)
        return r.status, await r.json()

      async def finished():
        for _ in range(300):
          job = (await (await client.get("/api/command", headers=live)).json())["job"]
          if job["state"] == "done":
            return job
          await asyncio.sleep(0.05)
        raise AssertionError("still running")
      await steps(client, cloud, car, post, finished)
  asyncio.run(go())


def test_output_and_exit_code(tmp_path):
  async def steps(client, cloud, car, post, finished):
    status, body = await post({"command": "pwd; echo err >&2; exit 3"})
    assert status == 200 and body["offroad"] is True
    job = await finished()
    assert job["exitCode"] == 3 and job["reason"] is None
    assert str(tmp_path) in job["output"] and "err" in job["output"]
  scenario(tmp_path, steps)


def test_only_the_live_token_in_the_header(tmp_path):
  async def steps(client, cloud, car, post, finished):
    for token in ("wrong", cloud.config["view_token"], "device"):
      assert (await post({"command": "true"}, {"Authorization": f"Bearer {token}"}))[0] == 401
    assert (await post({"command": "true"}, {}, f"/api/command?token={cloud.config['live_token']}"))[0] == 401
    assert (await client.get("/api/command", headers={"Authorization": f"Bearer {cloud.config['view_token']}"})).status == 401
  scenario(tmp_path, steps)


def test_off_by_default(tmp_path):
  async def steps(client, cloud, car, post, finished):
    assert await post({"command": "true"}) == (403, {"error": "disabled"})
  scenario(tmp_path, steps, allow=False)


def test_refused_while_driving(tmp_path):
  async def steps(client, cloud, car, post, finished):
    car.off = False
    for body in ({"command": "true"}, {"preset": "reboot"}, {"preset": "update"}):
      assert await post(body) == (423, {"error": "onroad"})
  scenario(tmp_path, steps)


def test_delayed_command_is_stopped_when_the_car_starts(tmp_path):
  async def steps(client, cloud, car, post, finished):
    await post({"command": "sleep 3; touch fired"})
    car.off = False
    job = await finished()
    assert job["reason"] == "onroad"
    await asyncio.sleep(3.2)
    assert not (tmp_path / "fired").exists()
  scenario(tmp_path, steps)


def test_preset_finishes_but_does_not_reboot_once_the_car_is_on(tmp_path, monkeypatch):
  (tmp_path / "d").mkdir()
  (tmp_path / "d" / "IsOffroad").write_text("0")
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path))
  monkeypatch.setitem(commands.PRESETS, "update_reboot", "sleep 1; echo pulled\n" + commands.REBOOT.replace("sudo reboot", "touch rebooted"))

  async def steps(client, cloud, car, post, finished):
    await post({"preset": "update_reboot"})
    car.off = False
    job = await finished()
    assert "pulled" in job["output"] and "not rebooting" in job["output"] and job["exitCode"] == 1
    assert not (tmp_path / "rebooted").exists()
  scenario(tmp_path, steps)


def test_one_at_a_time_and_stop(tmp_path):
  async def steps(client, cloud, car, post, finished):
    started = time.monotonic()
    await post({"command": "sleep 60 & sleep 60"})
    assert await post({"command": "true"}) == (409, {"error": "busy"})
    assert (await post({}, path="/api/command/stop"))[0] == 200
    assert (await finished())["reason"] == "stopped" and time.monotonic() - started < 10
  scenario(tmp_path, steps)


def test_timeout_and_bad_input(tmp_path):
  async def steps(client, cloud, car, post, finished):
    for body in ({}, {"command": "  "}, {"command": "x" * 3000}, {"command": 1}, {"preset": "nope"}, []):
      assert (await post(body))[0] == 400
    await post({"command": "sleep 60"})
    assert (await finished())["reason"] == "timeout"
  scenario(tmp_path, steps, timeout_s=0.6)


def test_background_child_does_not_block_the_result(tmp_path):
  async def steps(client, cloud, car, post, finished):
    await post({"command": "sleep 5 & echo ok"})
    job = await finished()
    assert job["exitCode"] == 0 and job["output"] == "ok\n"
  scenario(tmp_path, steps)
