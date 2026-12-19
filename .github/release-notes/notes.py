"""Summarize the commits added by one release push. Manual runs only preview."""
import json
import os
import re
import sys
import time
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

REPO = "janpoo6427/kovapilot"
CHANNEL = "1583796266242932896"
TOPICS = {
  "설치와 업데이트": r"부팅|설치|업데이트|플래시|\b(?:agnos|lfs|install|boot|updater)\b",
  "레이더와 차량 인식": r"레이더|차량 인식|radar|fingerprint",
  "연결과 설정": r"kovaweb|kovalink|코바링크|등록|연결|로그인|설정 메뉴|페어링",
  "화면과 알림": r"화면|표시|아이콘|경고|알림|계기판|\b(?:hud|ui|display)\b",
  "주행 보조": r"조향|차선|감속|가속|주행|레이더|속도|크루즈|내비|추종|radar|cruise|steer",
  "기타 변경": r".",
}


def request(url, headers=None, payload=None):
  body = json.dumps(payload).encode() if payload else None
  req = Request(url, data=body, headers={"User-Agent": "KovaPilot-Release/1.0", "Content-Type": "application/json", **(headers or {})})
  for attempt in range(3):
    try:
      with urlopen(req, timeout=25) as result:
        return json.load(result)
    except HTTPError as exc:
      if exc.code == 429 and attempt < 2:
        time.sleep(min(30, float(exc.headers.get("Retry-After", "3"))))
        continue
      raise SystemExit(f"Request to {req.host} failed (HTTP {exc.code})") from None
    except (OSError, ValueError):
      raise SystemExit(f"Request to {req.host} failed. Check the destination before retrying.") from None


def github(path):
  return request(f"https://api.github.com/repos/{REPO}/{path}", {"Authorization": "Bearer " + os.environ["GH_TOKEN"]})


def compare(before, after):
  if not all(re.fullmatch("[a-f0-9]{40}", sha) for sha in (before, after)):
    raise SystemExit("Expected two full commit hashes")
  commits = []
  page = 1
  while True:
    data = github(f"compare/{before}...{after}?per_page=100&page={page}")
    if data["status"] != "ahead" or not data["commits"]:
      raise SystemExit("Expected a forward release update and complete commit history")
    commits.extend(data["commits"])
    if len(commits) >= data["total_commits"]:
      if len({c["sha"] for c in commits}) != data["total_commits"] or commits[-1]["sha"] != after:
        raise SystemExit("Inconsistent release range")
      return commits
    page += 1


def headline(message):
  title = message.strip().split("\n", 1)[0]
  title = re.sub(r"^(?:feat|fix|refactor|perf|chore)(?:\([^)]*\))?!?:\s*", "", title, flags=re.IGNORECASE)
  # Korean titles often have a short summary followed by detailed implementation notes.
  short = re.split(r"[:：]\s+| [—–] ", title, maxsplit=1)[0]
  if len(short) >= 12:
    title = short
  title = re.sub(r"https?://\S+|\b[0-9a-f]{8,40}\b", "", title)
  title = re.sub(r"[@<>\x00-\x1f\x7f*\x60|\\\[\]#]|~{2,}", " ", title)
  title = " ".join(title.split())
  if len(title.encode("utf-16-le")) > 190:
    return title.encode("utf-16-le")[:184].decode("utf-16-le", errors="ignore").rstrip() + "…"
  return title


def render(commits, before, after):
  changes = [c["commit"]["message"] for c in commits if len(c["parents"]) < 2]
  titles = list(dict.fromkeys(filter(None, map(headline, reversed(changes)))))
  visible = [t for t in titles if not re.match(r"^(?:테스트|시험|문서|ruff|lint|ci|test[s]?|docs?|fixup!|squash!)\b", t, re.IGNORECASE)]
  groups = {}
  for title in sorted(visible or titles, key=lambda t: not re.search("[가-힣]", t)):
    topic = next(name for name, pattern in TOPICS.items() if re.search(pattern, title, re.IGNORECASE))
    group = groups.setdefault(topic, [])
    if not any(prev.split()[:3] == title.split()[:3] for prev in group):
      group.append(title)

  sections = [f"## KovaPilot 업데이트 · {after[:8]}"]
  shown = 0
  for topic in TOPICS:
    if topic in groups:
      items = groups[topic][:2]
      shown += len(items)
      sections.append(f"**{topic}**\n" + "\n".join(f"- {item}" for item in items))
  if not shown:
    sections.append("브랜치 병합 내용을 전체 변경 내역에서 확인하세요.")
  elif shown < len(titles):
    sections.append("일부 변경은 아래 전체 내역에서 확인할 수 있습니다.")
  sections.append(f"[전체 변경 보기 · 커밋 {len(commits)}개](<https://github.com/{REPO}/compare/{before}...{after}>)")
  content = "\n\n".join(sections)
  if len(content.encode("utf-16-le")) > 4000:
    raise SystemExit("Discord message too long")
  return content


def already_posted():
  if os.environ["GITHUB_RUN_ATTEMPT"] == "1":
    return False
  path = f"actions/runs/{os.environ['GITHUB_RUN_ID']}/jobs?filter=all&per_page=100"
  return any(step["name"] == "Post release notes" and step["conclusion"] == "success"
             for job in github(path)["jobs"] for step in job["steps"])


def prepare():
  before, after = os.environ["BEFORE"], os.environ["AFTER"]
  content = render(compare(before, after), before, after)
  Path(os.environ["GITHUB_STEP_SUMMARY"]).write_text(content + "\n", encoding="utf-8")
  if os.environ["GITHUB_EVENT_NAME"] == "push" and not already_posted():
    with open(os.environ["GITHUB_ENV"], "a", encoding="utf-8") as env:
      env.write("PUBLISH_NOTES=yes\n")
    Path(os.environ["RUNNER_TEMP"], "notes.txt").write_text(content, encoding="utf-8")


def discord(publish):
  url = os.environ["DISCORD_WEBHOOK"].strip()
  if not re.fullmatch(r"https://discord\.com/api/(?:v\d+/)?webhooks/\d+/[\w-]+", url):
    raise SystemExit("Missing or malformed Discord webhook")
  hook = request(url)
  if hook["channel_id"] != CHANNEL or hook["type"] != 1:
    raise SystemExit("Unexpected Discord webhook destination")
  print("Verified #updates")
  if publish:
    if os.environ["GITHUB_EVENT_NAME"] != "push" or os.environ["GITHUB_REF"] != "refs/heads/release":
      raise SystemExit("Publishing requires a release push")
    content = Path(os.environ["RUNNER_TEMP"], "notes.txt").read_text(encoding="utf-8")
    message = request(url + "?wait=true", payload={"content": content, "allowed_mentions": {"parse": []}})
    if message["channel_id"] != CHANNEL or not message["id"]:
      raise SystemExit("Discord did not confirm delivery")
    print("Delivered to #updates")


if __name__ == "__main__":
  if sys.argv[1] == "prepare":
    prepare()
  elif sys.argv[1] in ("verify", "publish"):
    discord(sys.argv[1] == "publish")
  else:
    raise SystemExit("Expected prepare, verify or publish")
