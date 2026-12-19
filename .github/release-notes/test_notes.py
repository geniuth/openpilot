import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import notes


def commit(i, title, parents=1):
  return {"sha": f"{i:040x}", "parents": [{}] * parents, "commit": {"message": title}}


class ReleaseNotesTest(unittest.TestCase):
  def test_summary(self):
    changes = [commit(1, "Merge branch", 2), commit(2, "fix: 부팅 오류 수정\n\nFix boot issues"),
               commit(3, "부팅 오류 수정"), commit(4, "시험 보강"), commit(5, "화면 표시 변경 @everyone")]
    text = notes.render(changes, "a"*40, "b"*40)
    self.assertEqual(text.count("부팅 오류 수정"), 1)
    self.assertIn("화면과 알림", text)
    self.assertIn("커밋 5개", text)
    for value in ["Merge", "시험 보강", "@", "Fix boot"]:
      self.assertNotIn(value, text)

  def test_limit(self):
    changes = [commit(i, f"{topic} {i} " + "🚗"*200) for topic in notes.TOPICS for i in range(10)]
    self.assertLessEqual(len(notes.render(changes, "a"*40, "b"*40).encode("utf-16-le")), 4000)

  @patch("notes.github")
  def test_pagination(self, api):
    changes = [commit(i, str(i)) for i in range(1, 105)]
    api.side_effect = [{"status": "ahead", "commits": page, "total_commits": 104} for page in (changes[:100], changes[100:])]
    self.assertEqual(notes.compare("1"*40, changes[-1]["sha"]), changes)
    self.assertTrue(api.call_args.args[0].endswith("page=2"))

  @patch("notes.github")
  def test_rerun(self, api):
    with patch.dict(os.environ, GITHUB_RUN_ATTEMPT="2", GITHUB_RUN_ID="10"):
      for status in ("failure", "success"):
        api.return_value = {"jobs": [{"steps": [{"name": "Post release notes", "conclusion": status}]}]}
        self.assertEqual(notes.already_posted(), status == "success")

  @patch("builtins.print")
  @patch("notes.request")
  def test_delivery(self, api, _print):
    with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, GITHUB_EVENT_NAME="workflow_dispatch",
        DISCORD_WEBHOOK="https://discord.com/api/webhooks/123/test", GITHUB_REF="refs/heads/release", RUNNER_TEMP=tmp):
      api.return_value = {"type": 1, "channel_id": notes.CHANNEL, "id": "1"}
      notes.discord(False)
      with self.assertRaises(SystemExit):
        notes.discord(True)
      os.environ["GITHUB_EVENT_NAME"] = "push"
      api.return_value["channel_id"] = "wrong"
      with self.assertRaises(SystemExit):
        notes.discord(True)
      self.assertTrue(all(not c.kwargs for c in api.call_args_list))
      api.return_value["channel_id"] = notes.CHANNEL
      Path(tmp, "notes.txt").write_text("test")
      notes.discord(True)
      self.assertEqual(api.call_args.kwargs["payload"], {"content": "test", "allowed_mentions": {"parse": []}})
      self.assertTrue(api.call_args.args[0].endswith("?wait=true"))
