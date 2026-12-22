"""KOVA kova_modelpick_1219 B1 (janpoo 12/19 11:18:02 'A+B1'): Fairy Tale, as comma rebuilt it for this release's tinygrad (9ae5c0bd,
a7c2a1f1d 'bump tinygrad'), is in the list and can be chosen on a comma that has seen the eGPU; chosen, it follows the rules as they
are - downloaded only offroad, used from the next ignition, back to Springbock when its first-drive check fails.
Measured 12/19 on the worker (tmp/modelpick_1219 RESULT2 2절): the downloaded file's sha256 and size, it unpickles on 9ae5c0bd and its
inputs, outputs, output slices and state pairs are Springbock's; the two warp files are the same files. Running it on an eGPU: not
measured (the first-drive check on the car takes it).
KOVA: Fairy Tale(이 판 tinygrad 판) 넣기 — eGPU 본 차에서 고름, 시동 끈 동안 받기 → 다음 시동 → 첫 주행 검사 실패면 Springbock.
"""
import json

from openpilot.kovapilot.models import model_library as library
from openpilot.kovapilot.models.catalog import CATALOG_PATH, load_catalog, parse_catalog
from openpilot.kovapilot.models.model_service import ModelService
from openpilot.kovapilot.tests.test_model_download import BLOB, SHA, FakeServer
from openpilot.kovapilot.tests.test_model_service import GB, FakeParams, Rig, _model, _req
from openpilot.kovapilot.vehicle import model_names

FAIRY_10 = "8891809d3904cdce68359235bfeea8ac853fae4758e20d08a75ccb02c035ab8d"
FT_ID = "fairy-tale-8891809d"
SPRINGBOCK = "165e00a350b6361bf8fb06c296fb8e5f1f5b65464b48836bb88080f32d2b1ed0"
SPRING_ID = "springbock-165e00a3"
TINYGRAD_10 = "9ae5c0bd3d41b172e156ad3298b7be17d9321afe"


def test_fairy_tale_for_this_tinygrad_is_in_the_list():
  catalog = load_catalog()
  assert catalog.valid
  ft = catalog.by_id[FT_ID]
  # measured: the file at the list's address (sha256 8891809d…, 764,657,206 B) = the Git LFS oid of comma a7c2a1f1d
  assert (ft["sha256"], ft["sizeBytes"], ft["target"], ft["nav"], ft["retired"]) == (FAIRY_10, 764657206, "egpu", False, False)
  assert ft["runtime"] == {"status": "same_tinygrad", "tinygrad": TINYGRAD_10} and ft["warp"] == "same"
  assert ft["license"] == {"status": "known", "name": "MIT (openpilot)"}
  assert ft["source"]["kind"] == "comma-lfs" and ft["source"]["host"] == "huggingface.co"
  assert ft["source"]["url"] == f"https://huggingface.co/buckets/commaai/openpilot-lfs/resolve/sha256/{FAIRY_10}"
  # the pkl metadata model_checkpoint (measured): the old Fairy Tale's checkpoint, rebuilt
  assert ft["checkpoint"] == "f22e06e5-3b3f-48d2-a6b9-2f32dc20e707/56320/3f1a78e6-9a79-4d85-b796-1cd573bd5a3a/32768"
  assert ft["evidence"]["commit"] == "a7c2a1f1dd777c0e7ccaa09476e63e8e14c99354"
  # the rest of the list as it was
  assert catalog.builtin["modelId"] == SPRING_ID and catalog.builtin["sha256"] == SPRINGBOCK
  assert catalog.by_id["light-speed-2-b4dead3e"]["runtime"]["status"] == "mismatch"
  assert catalog.by_id["n16-nav-52205044"]["runtime"]["status"] == "unverified"


def test_fairy_tale_is_named_and_modeld_loads_it_when_chosen(tmp_path):
  # named from the list (model_names.json has no row for it: a sha256 missing there is named from the list)
  found = model_names.lookup(model_names.EGPU_RELEASE, FAIRY_10)
  assert found["displayName"] == "Fairy Tale Model" and found["evidence"]["catalogModelId"] == FT_ID
  # not 'mismatch': modeld loads the stored file (its sha256 checked by helpers.check_big_model_file)
  assert not library.runtime_mismatch(FAIRY_10)
  library.write_active(tmp_path, FAIRY_10, FT_ID)
  assert library.selected_big_model(tmp_path / "bundled.pkl", tmp_path) == (library.model_path(tmp_path, FAIRY_10), FAIRY_10)


def _service(tmp_path, **kw):
  offroad = kw.pop("offroad", lambda: True)
  return ModelService(FakeParams(), root=tmp_path / "kova_models", offroad=offroad, free=lambda root: 100 * GB,
                      comma_model=lambda: None, **kw)


def test_without_the_egpu_fairy_tale_waits_for_it(tmp_path):
  svc = _service(tmp_path, device_state=lambda: {"networkType": "wifi", "networkMetered": False, "chestnutPresent": False})
  doc = svc.document(True)
  ft = _model(doc, FT_ID)
  assert ft["unselectableReasons"] == ["egpu_not_seen"] and ft["stored"] == "none" and ft["selectable"] is False
  assert ft["reasonTexts"] == ["eGPU 를 아직 한 번도 못 봄"]
  status, body = _req(svc, "request", modelId=FT_ID, sha256=FAIRY_10, schedule=True)
  assert status == 409 and body["error"]["reason"] == "egpu_not_seen"


def test_with_the_egpu_seen_fairy_tale_is_the_one_to_choose(tmp_path):
  onroad = {"on": False}
  svc = _service(tmp_path, offroad=lambda: not onroad["on"],
                 device_state=lambda: {"networkType": "wifi", "networkMetered": False, "chestnutPresent": True})
  with svc.store.locked() as (state, _):
    state["egpuSeen"] = True
  doc = svc.document(True)
  assert [m["modelId"] for m in doc["models"] if m["selectable"]] == [FT_ID]
  assert _model(doc, FT_ID)["request"] == {"allowed": True, "reason": None, "meteredConsentAllowed": False}
  assert _model(doc, SPRING_ID)["unselectableReasons"] == ["already_current"]
  # chosen while driving: the job waits for the ignition off (nothing is downloaded onroad)
  onroad["on"] = True
  status, body = _req(svc, "request", modelId=FT_ID, sha256=FAIRY_10, schedule=True)
  assert status == 202 and body["job"]["totalBytes"] == 764657206 and body["job"]["scheduleOnComplete"] is True
  svc.download_once()
  job = svc.document(True)["job"]
  assert job["phase"] == "paused" and job["pause"]["reason"] == "onroad" and job["receivedBytes"] == 0


def _ft_rig(tmp_path, url):
  """test_model_service's comma with this release's list, Fairy Tale's file and address swapped for the test server's (the real
  file is 765 MB): every other field of the entry is the list's."""
  document = json.loads(CATALOG_PATH.read_text())
  entry = next(e for e in document["models"] if e["modelId"] == FT_ID)
  entry.update(modelId=f"fairy-tale-{SHA[:8]}", sha256=SHA, sizeBytes=len(BLOB))
  entry["source"].update(host="127.0.0.1", url="https://127.0.0.1/model")
  catalog = parse_catalog(document)
  test_id = f"fairy-tale-{SHA[:8]}"
  assert test_id in catalog.by_id and catalog.by_id[test_id]["runtime"]["status"] == "same_tinygrad"
  catalog.by_id[test_id]["source"]["url"] = url
  rig = Rig(tmp_path, url)
  rig.catalog = catalog
  return rig, test_id


def _choose_and_download(rig, svc, test_id):
  rig.ignition(svc, big_sha=SPRINGBOCK)  # the bundled Springbock on the eGPU once
  rig.drive(svc, 2)
  status, _body = _req(svc, "request", modelId=test_id, sha256=SHA, schedule=True)  # chosen while driving
  assert status == 202
  svc.download_once()
  assert svc.document(True)["job"]["phase"] == "paused"  # onroad: not downloaded
  rig.park(svc, 5)
  svc.download_once()
  doc = svc.document(True)
  assert doc["job"]["phase"] == "pending_apply" and _model(doc, test_id)["stored"] == "verified"
  assert doc["next"]["modelId"] == test_id and doc["next"]["appliesAt"] == "next_ignition"
  rig.park(svc, 12)  # the swap: 10 s offroad with modeld stopped
  assert library.read_active(rig.root) == {"sha256": SHA, "modelId": test_id}
  rig.ignition(svc)  # modeld loads what active.json names
  rig.drive(svc, 1)
  doc = svc.document(True)
  assert doc["apply"]["state"] == "trial" and doc["current"]["modelId"] == test_id
  assert _model(doc, test_id)["isRunning"] is True and _model(doc, SPRING_ID)["isRunning"] is False


def test_fairy_tale_chosen_downloads_offroad_runs_next_ignition_and_a_failed_check_goes_back_to_springbock(tmp_path):
  server = FakeServer()
  try:
    rig, test_id = _ft_rig(tmp_path, server.url)
    svc = rig.service()
    _choose_and_download(rig, svc, test_id)
    rig.drive(svc, 60, drop_every=50)  # 2 % dropped frames: the first-drive check fails
    doc = svc.document(True)
    assert doc["apply"]["state"] == "failed" and doc["apply"]["failure"]["code"] == "frame_drop"
    assert doc["apply"]["failure"]["thisIgnition"] == "same_model_continues"
    assert doc["next"]["kind"] == "revert" and doc["next"]["modelId"] == SPRING_ID
    rig.park(svc)
    assert library.read_active(rig.root) is None  # back to the bundled file
    rig.ignition(svc, big_sha=SPRINGBOCK)
    rig.drive(svc, 2)
    doc = svc.document(True)
    assert doc["apply"]["state"] == "reverted" and doc["current"]["modelId"] == SPRING_ID
    ft = _model(doc, test_id)
    assert ft["warning"]["code"] == "trial_failed_before" and ft["selectable"] is True  # janpoo 12/02 20:00 1=B
  finally:
    server.close()


def test_fairy_tale_that_passes_its_check_stays(tmp_path):
  server = FakeServer()
  try:
    rig, test_id = _ft_rig(tmp_path, server.url)
    svc = rig.service()
    _choose_and_download(rig, svc, test_id)
    rig.drive(svc, 610)
    rig.park(svc)
    doc = svc.document(True)
    assert doc["apply"]["verdict"] == "applied" and doc["previous"]["modelId"] == SPRING_ID
    rig.ignition(svc)
    rig.drive(svc, 2)
    doc = svc.document(True)
    assert doc["current"]["modelId"] == test_id and doc["next"] is None
    assert library.read_active(rig.root) == {"sha256": SHA, "modelId": test_id}
  finally:
    server.close()
