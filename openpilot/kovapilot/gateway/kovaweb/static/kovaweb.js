// kovaweb (kova_kovaweb_1216): the comma's settings page. Plain script, no build step; text goes in with textContent only.
"use strict";

const kw = { session: null, tab: "settings", settings: null, git: null };
const $ = (id) => document.getElementById(id);

function show(el, on) { el.classList.toggle("kw-hidden", !on); }

function message(text, kind) {
  const box = $("kw-message");
  box.textContent = text || "";
  box.className = "kw-state " + (kind || "waiting");
  show(box, Boolean(text));
}

async function api(path, body) {
  const options = { credentials: "same-origin", headers: {} };
  if (body !== undefined) {
    if ((!kw.session || !kw.session.loggedIn) && !path.startsWith("/api/pair/")) {
      throw new Error("설정 변경은 소유자 등록 후 가능합니다.");
    }
    options.method = "POST";
    options.headers["Content-Type"] = "application/json";
    if (kw.session && kw.session.csrf) options.headers["X-Kovaweb-Csrf"] = kw.session.csrf;
    options.body = JSON.stringify(body);
  }
  const response = await fetch(path, options);
  let data = null;
  try { data = await response.json(); } catch (e) { data = null; }
  if (!response.ok) {
    const err = new Error((data && data.error && data.error.message) || ("HTTP " + response.status));
    err.status = response.status;
    err.code = data && data.error && data.error.code;
    err.data = data;
    throw err;
  }
  return data;
}

function title(obj) {
  if (!obj) return "";
  return obj.ko || obj["ko-KR"] || obj.en || Object.values(obj)[0] || "";
}

function optionText(setting, value) {
  const titles = setting.optionTitles || {};
  const t = titles[String(value)];
  if (t) return title(t);
  if (setting.type === "enum" && setting.control === "switch") return value === 1 ? "켬" : "끔";
  return String(value);
}

// ---- the words the comma sends -> their Korean line (one place: fix2 [전달 화면 글]; a new word gets its line here, the
// tests test_git_stage_guard_1216 / test_kovaweb_screen_text_1216 read the words from the code and check each has one) ----
// the phase of a Git stage (git_stage.PHASES)
const STAGE_TEXT = {
  none: "준비한 판 없음", preparing: "준비 중(받는 중) — 지금 판 그대로", ready: "준비 끝 — 다음 재부팅 때 바뀜",
  failed: "준비 실패 — 지금 판 그대로", cancelled: "취소함 — 지금 판 그대로", swapped: "바꿔 넣음 — 확인 중",
  installed: "새 판으로 켜짐", rolledBack: "새 판이 안 켜져 직전 판으로 돌아감",
};
// the reason of a stage state (git_stage.REASONS - test_git_stage_guard_1216 keeps one line for each)
const STAGE_REASON = {
  busy: "다른 준비가 도는 중입니다",
  invalidTarget: "가지나 커밋 요청이 틀렸습니다",
  previousPending: "직전에 바꾼 판이 아직 확인 전입니다(잘 켜지면 다시 할 수 있습니다)",
  noSpace: "저장 공간이 부족합니다. 여유 공간을 확보한 뒤 다시 시도하세요",
  fetchFailed: "브랜치를 받지 못했습니다. 콤마의 인터넷 연결과 원격 브랜치 이름을 확인하세요",
  targetMissing: "선택한 브랜치에서 이 커밋을 찾을 수 없습니다. 브랜치와 커밋 번호를 확인하세요",
  guardUnsupported: "이 판은 켜지지 않을 때 되돌리는 보호 코드가 없어 준비하지 않았습니다",
  submoduleFetchFailed: "하위 저장소를 받지 못했습니다",
  lfsFailed: "큰 파일(LFS)을 받지 못했습니다",
  integrityFailed: "준비한 파일이 커밋과 달라 쓰지 않았습니다",
  cancelled: "취소했습니다",
  prepareFailed: "준비 중 오류가 났습니다",
  interrupted: "준비가 중간에 끊겼습니다",
  candidateMissing: "준비한 판이 없어졌습니다",
  swapFailed: "바꿔 넣지 못했습니다",
  buildFailed: "새 판이 빌드되지 않았습니다",
  startTimeout: "새 판이 3분 안에 켜지지 않았습니다",
  rollback: "되돌렸습니다",
};
// the detail of a failed candidate check (git_stage.check_candidate: integrityFailed) and of a large-file failure (lfsFailed)
// - test_kovaweb_screen_text_1216. KOVA kovaweb_1216 Git 통합(부모 12/16): 비서실장님 Git 고침 d6ca64075·e9b257a45·2b5900996 의
// 새 낱말(trackedMode·trackedType·symlinkContent·trustedClientMissing·trustedClientFailed·payloadMissing) 더함. 부팅이 바빠 미룬
// 기록(bootDeferred)은 이제 안 써서(다음 부팅이 조용히 다시 봄) 그 글은 뺌.
const STAGE_DETAIL = {
  head: "준비한 판의 커밋이 기록과 다릅니다",
  tree: "준비한 판의 파일 목록(트리)이 커밋과 다릅니다",
  trackedContent: "커밋에 있는 파일의 내용이 바뀌었습니다",
  trackedMode: "커밋에 있는 파일의 실행 권한이 다릅니다",
  trackedType: "커밋에 있는 파일의 종류(파일·링크·폴더)가 다릅니다",
  symlinkContent: "링크가 가리키는 곳이 커밋과 다릅니다",
  untrackedFile: "커밋에 없는 파일이 더해져 있습니다",
  ignoredFile: "무시 목록에 든 파일이 더해져 있습니다",
  lfsContent: "큰 파일(LFS)의 내용이 커밋과 다릅니다",
  submoduleMissing: "하위 저장소가 없습니다",
  submoduleHead: "하위 저장소의 커밋이 다릅니다",
  gitError: "검사하다 Git 오류가 났습니다",
  timeout: "검사가 5분 안에 끝나지 않았습니다",
  runningHead: "지금 판의 커밋을 읽지 못했습니다",
  trustedClientMissing: "큰 파일 받기 도구(지금 판의 lfs.py)가 없거나 믿을 수 없습니다",
  trustedClientFailed: "큰 파일 받기 도구(지금 판의 lfs.py)가 실패했습니다(연결·시간 초과 등)",
  payloadMissing: "꼭 필요한 큰 파일을 받지 못해 포인터만 남았습니다",
};
// the gap of a version without the rollback guard (git_stage.guard_gap: "<스크립트>:<낱말>", reason guardUnsupported)
// - test_kovaweb_screen_text_1216
const GUARD_GAP = {
  missing: "파일이 없습니다",
  notExecutable: "실행 권한이 없습니다",
  dir: "보호 코드가 쓸 폴더 줄이 없거나 여러 번입니다",
  guardBlock: "되돌림 보호 코드가 알려진 꼴과 다르거나 여러 번입니다",
  order: "보호 코드의 줄 순서가 다릅니다(폴더 줄 → 보호 코드 → manager 차례여야 함)",
  manager: "manager.py 를 켜는 줄이 없습니다",
  chain: "launch_chffrplus.sh 를 부르지 않습니다",
};
// the answer of a cancel that was not taken (git_stage.cancel cancelDeferred) - test_kovaweb_screen_text_1216
const CANCEL_DEFERRED = {
  busy: "지금은 취소를 받지 못했습니다 — 잠시 뒤 다시 눌러 주세요",
};
// the boot apply of reserved values that did not finish (KovaParamsStore.apply_problem, settings document reservedApply)
const RESERVED_APPLY = {
  unfinished: "예약한 설정을 이번 부팅에 반영하지 못했습니다(다음 부팅에 다시 반영합니다)",
  mixed: "일부 설정만 바뀐 채입니다 — 재부팅해 주세요",
  // KOVA kova_kovaweb_1216_fix3 [검토 고침 S3]: a journal that cannot be read, a store that cannot be read back (kova_params._problem)
  journalUnreadable: "예약 반영 기록을 읽지 못했습니다 — 재부팅해 주세요(다음 부팅에 예약값으로 다시 맞춥니다)",
  unverified: "예약 반영 결과를 다시 읽지 못했습니다 — 재부팅해 주세요",
};
// KOVA kova_kovaweb_1216_fix3 [검토 고침 S4]: a save that did not read back (settings save/cancel 503 save_failed - the reason is
// kova_params.WRITE_FAILED_REASONS; storage_failed: the comma storage raised)
const SAVE_FAILED = {
  notSaved: "저장하지 못했습니다 — 콤마 저장소에 써지지 않았습니다(바뀐 것 없음). 다시 해 주세요.",
  notReadBack: "저장했는지 다시 읽지 못했습니다 — 지금 값을 다시 읽었습니다.",
  putBackFailed: "저장하지 못했고 바꾸던 값을 되돌리지도 못했습니다 — 지금 값을 다시 읽었습니다.",
  storageFailed: "콤마 저장소를 읽거나 쓰지 못했습니다 — 다시 해 주세요.",
};

// ---- owner registration (KOVA kova_kovaweb_1216_webfix W3: no kovaweb 'login' - a right code registers this browser and the
// page goes straight on; a registered browser that comes back works without a code) ----
async function pairStart() {
  try {
    const r = await api("/api/pair/start", {});
    show($("kw-pair-entry"), true);
    message("콤마 화면의 코드를 " + Math.round(r.expiresIn / 60) + "분 안에 넣어 주세요.", "waiting");
    $("kw-code").focus();
  } catch (e) {
    if (e.code === "owner_pairing_not_stopped") message("코드는 멈췄을 때(P 또는 D+브레이크)나 시동을 끈 때만 콤마 화면에 나옵니다.", "warning");
    else message(e.message, "error");
  }
}

async function pairConfirm(mode) {
  const code = $("kw-code").value.trim();
  if (!/^[0-9]{6}$/.test(code)) { message("여섯 자리 숫자를 넣어 주세요.", "warning"); return; }
  if (mode === "recover" && !window.confirm("등록된 KovaLink 와 다른 브라우저 등록을 모두 지우고 이 휴대폰만 남깁니다. 계속할까요?")) return;
  try {
    await api("/api/pair/confirm", { code: code, mode: mode });
    $("kw-code").value = "";
    await refreshSession();
    message(mode === "recover" ? "새로 등록했습니다. 예전 등록은 모두 지웠습니다." : "등록했습니다. 이 브라우저는 다시 와도 코드 없이 씁니다.", "success");
  } catch (e) {
    const left = e.data && e.data.error && e.data.error.remainingAttempts;
    message(left !== undefined ? "코드가 틀렸습니다. 남은 횟수 " + left : e.message, "error");
  }
}

// ---- settings ----
function settingRow(setting, revision) {
  const row = document.createElement("div");
  row.className = "kw-row";
  const text = document.createElement("div");
  text.className = "kw-grow";
  const name = document.createElement("div");
  name.className = "kw-name";
  name.textContent = title(setting.title);
  const badges = document.createElement("div");
  const timing = document.createElement("span");
  timing.className = "kw-badge" + (setting.applyTiming === "reboot" ? " reboot" : "");
  const offAtOnce = setting.applyTiming === "reboot" && (setting.immediateValues || []).length > 0;
  timing.textContent = setting.applyTiming === "reboot" ? (offAtOnce ? "재부팅 후 · 끄기는 바로" : "재부팅 후") : "즉시";
  badges.appendChild(timing);
  if (setting.reserved !== null && setting.reserved !== undefined) {
    const reserved = document.createElement("span");
    reserved.className = "kw-badge reserved";
    reserved.textContent = " 예약: " + optionText(setting, setting.reserved) + " (재부팅 후)";
    badges.appendChild(document.createTextNode(" "));
    badges.appendChild(reserved);
  }
  const now = document.createElement("div");
  now.className = "kw-small kw-muted";
  now.textContent = "지금: " + optionText(setting, setting.current);
  text.append(name, badges, now);
  row.appendChild(text);
  if (setting.access !== "readWrite") {
    const ro = document.createElement("span");
    ro.className = "kw-small kw-muted";
    ro.textContent = setting.availability === "unsupported" ? "이 차 미지원" : "읽기만";
    row.appendChild(ro);
    return row;
  }
  const picked = setting.reserved !== null && setting.reserved !== undefined ? setting.reserved : setting.current;
  let input;
  if (setting.type === "enum") {
    input = document.createElement("select");
    for (const option of setting.options) {
      const o = document.createElement("option");
      o.value = String(option);
      o.textContent = optionText(setting, option);
      if (option === picked) o.selected = true;
      input.appendChild(o);
    }
  } else {
    input = document.createElement("input");
    input.type = "number";
    if (setting.minimum !== undefined) input.min = setting.minimum;
    if (setting.maximum !== undefined) input.max = setting.maximum;
    if (setting.step !== undefined) input.step = setting.step;
    input.value = picked;
  }
  input.setAttribute("aria-label", title(setting.title));
  input.addEventListener("change", async () => {
    let value = input.value;
    value = setting.type === "number" ? Number(value) : parseInt(value, 10);
    await saveSetting(setting.key, value);
  });
  row.appendChild(input);
  if (setting.reserved !== null && setting.reserved !== undefined) {
    const cancel = document.createElement("button");
    cancel.textContent = "예약 취소";
    cancel.addEventListener("click", () => cancelSetting(setting.key));
    row.appendChild(cancel);
  }
  return row;
}

// KOVA kova_kovaweb_1216_fix2 [전달 화면 글]: reservedApply (RESERVED_APPLY above), mixed with the names of the settings that hold the
// new value
function reservedApplyText(doc) {
  const problem = doc.reservedApply;
  if (!problem) return "";
  let text = RESERVED_APPLY[problem.state] || problem.state;
  if (problem.state === "mixed" && (problem.keys || []).length) {
    const names = problem.keys.map((key) => {
      const setting = (doc.settings || []).find((s) => s.key === key);
      return setting ? title(setting.title) : key;
    });
    text += " · 새 값인 것: " + names.join(", ");
  }
  return text;
}

function renderSettings(doc) {
  kw.settings = doc;
  const apply = $("kw-settings-apply");
  apply.textContent = reservedApplyText(doc);
  // KOVA kova_kovaweb_1216_fix3: only 'unfinished' (old values in effect, the next boot tries again) is a warning
  apply.className = "kw-state " + (doc.reservedApply && doc.reservedApply.state !== "unfinished" ? "error" : "warning");
  show(apply, Boolean(doc.reservedApply));
  const list = $("kw-settings-list");
  const expanded = new Set(Array.from(list.querySelectorAll("details[open]")).map((node) => node.dataset.group));
  list.replaceChildren();
  const groups = new Map();
  for (const group of doc.groups) groups.set(group.id, { group: group, items: [] });
  for (const s of doc.settings) {
    if (!groups.has(s.groupId)) groups.set(s.groupId, { group: { id: s.groupId, title: { ko: s.groupId } }, items: [] });
    groups.get(s.groupId).items.push(s);
  }
  for (const { group, items } of groups.values()) {
    if (!items.length) continue;
    // Category disclosure is local presentation: no extra reads or writes.
    // Preserve expansion through save/cancel refreshes; never filter unknown groups.
    const card = document.createElement("details");
    card.className = "kw-card kw-category";
    card.dataset.group = group.id;
    card.open = expanded.has(group.id);
    const summary = document.createElement("summary");
    const label = document.createElement("span");
    const h = document.createElement("span");
    h.className = "kw-category-title";
    h.textContent = ({ engagement: "주행 보조", steering: "조향·차선", cruise: "속도·감속", display: "화면·표시", power: "전원", software: "업데이트", labs: "실험실" })[group.id] || title(group.title);
    label.appendChild(h);
    const description = document.createElement("span");
    description.className = "kw-category-description";
    description.textContent = title(group.description) || items.map((item) => title(item.title)).slice(0, 3).join(" · ");
    label.appendChild(description);
    summary.appendChild(label);
    card.appendChild(summary);
    for (const s of items) card.appendChild(settingRow(s, doc.revision));
    list.appendChild(card);
  }
}

async function loadSettings() { renderSettings(await api("/api/settings")); }

// KOVA kova_kovaweb_1216_fix3 [검토 고침 S4]: a save the comma did not write (503) - its line, then the page reads what is saved now
async function saveFailed(e) {
  const reason = e.code === "save_failed" ? e.data && e.data.error && e.data.error.reason : "storageFailed";
  message(SAVE_FAILED[reason] || SAVE_FAILED.storageFailed, "error");
  try { await loadSettings(); } catch (err) { /* the line above stays */ }
}

async function saveSetting(key, value) {
  try {
    const doc = await api("/api/settings/save", { key: key, value: value, expectedRevision: kw.settings.revision });
    renderSettings(doc.document);
    message(doc.applied === "reboot" ? "예약했습니다. 다음 재부팅 때 적용됩니다." : "저장했습니다. 바로 적용됩니다.", "success");
  } catch (e) {
    if (e.status === 409) { message("다른 곳에서 먼저 바뀌었습니다. 다시 읽었습니다.", "warning"); await loadSettings(); }
    else if (e.status === 503) await saveFailed(e);
    else message(e.message, "error");
  }
}

async function cancelSetting(key) {
  try {
    const doc = await api("/api/settings/cancel", { key: key, expectedRevision: kw.settings.revision });
    renderSettings(doc.document);
    message("예약을 취소했습니다.", "success");
  } catch (e) {
    if (e.status === 409) { message("다른 곳에서 먼저 바뀌었습니다. 다시 읽었습니다.", "warning"); await loadSettings(); }
    else if (e.status === 503) await saveFailed(e);
    else message(e.message, "error");
  }
}

// ---- git ----
function renderGit(doc) {
  kw.git = doc;
  const cur = doc.current || {};
  $("kw-git-current").textContent = "지금: " + (cur.branch || "(가지 없음)") + " " + (cur.commit || "").slice(0, 12);
  const stage = doc.stage || { phase: "none" };
  const box = $("kw-git-stage");
  let text = STAGE_TEXT[stage.phase] || stage.phase;
  if (stage.branch) text += " · " + stage.branch + " " + (stage.commit || "").slice(0, 12);
  if (stage.reason) text += " · " + (STAGE_REASON[stage.reason] || stage.reason);
  if (stage.detail) text += " (" + stageDetail(stage) + (stage.path ? " · " + stage.path : "") + ")";
  if (stage.checkedAt === "boot") text += " · 부팅 직전 검사에서 지금 판 그대로 둠";
  if (doc.branchesError) text += " · 최신 브랜치 목록을 받지 못했습니다. 콤마의 인터넷 연결을 확인하고 목록을 새로 고치세요.";
  box.textContent = text;
  box.className = "kw-state " + (stage.phase === "failed" || stage.phase === "rolledBack" ? "error" :
    stage.phase === "ready" || stage.phase === "installed" ? "success" : "waiting");
  show($("kw-git-cancel"), stage.phase === "ready" || stage.phase === "preparing");
  const select = $("kw-git-branch");
  const keep = select.value;
  select.replaceChildren();
  for (const b of doc.branches || []) {
    const o = document.createElement("option");
    o.value = b.name;
    o.textContent = b.name + " " + b.commit.slice(0, 9);
    if (b.name === (keep || cur.branch)) o.selected = true;
    select.appendChild(o);
  }
}

// a guard gap reads "<스크립트> — <글>"; every other detail is one word of STAGE_DETAIL
function stageDetail(stage) {
  const gap = stage.reason === "guardUnsupported" ? /^([\w.]+):(\w+)$/.exec(stage.detail) : null;
  if (gap) return gap[1] + " — " + (GUARD_GAP[gap[2]] || gap[2]);
  return STAGE_DETAIL[stage.detail] || stage.detail;
}

async function loadGit(refresh) {
  stopGitWatch();
  const doc = await gitCall("/api/git" + (refresh ? "?branches=1" : ""));
  knownGit();
  renderGit(doc);
  watchGit(doc);
}

// KOVA kovaweb_1216 Git 통합(부모 12/16, 비서실장님 '웹은 비동기 구분 유지'): 준비와 받은 취소는 뒤에서 이어짐(git_stage 자식
// 프로세스) — 취소 답은 cancelRequested 로 '멈추는 중'을 말하고, 끝(cancelled·ready·failed)은 다시 읽어야 보임. 상태가
// preparing 이면 GIT_POLL.everyMs 마다 최대 GIT_POLL.limitMs 다시 읽음(가지 목록 안 받음) — 다른 상태·오류·다른 탭·로그아웃이면 멈춤,
// 페이지에 돌아오면(visibilitychange·focus) 바로 읽음. KOVA: 준비 중이면 3초마다 최대 30분 다시 읽음.
// KOVA 웹 층 3(비서실장님 12/16 22:5x 재현: 다시 읽기가 GET 을 기다리는 동안 다시 걸면 예약이 둘, 멈춘 뒤에도 하나가 남고
// 옛 preparing 답이 끝을 덮을 수 있었음): Git 요청은 한 번에 하나, 보낸 차례대로(gitCall) — 나중에 그리는 답이 앞서 그린 답보다 옛지 않음.
// 다시 읽기에는 세대(gen)가 있어 멈추거나 다시 걸면(읽기·준비·취소·다른 탭·로그아웃) 세대가 바뀌고, 그 전에 보낸 읽기의 답은
// 그리지도 다시 걸지도 않음 → 예약은 늘 하나 이하, 다른 요청이 길에 있으면 다시 읽기는 보내지 않음(그 답이 다시 걸음).
const GIT_POLL = { everyMs: 3000, limitMs: 1800000 };
const gitWatch = { timer: null, until: 0, reading: false, gen: 0, pending: 0, chain: Promise.resolve() };

// every Git request goes one at a time, in the order sent (a later one waits for the one on its way)
function gitCall(path, body) {
  gitWatch.pending += 1;
  const run = gitWatch.chain.then(() => api(path, body));
  gitWatch.chain = run.then(() => {}, () => {}).then(() => { gitWatch.pending -= 1; });
  return run;
}

function stopGitWatch() {
  gitWatch.gen += 1;  // a read of an older watch is neither drawn nor scheduled again
  if (gitWatch.timer !== null) clearTimeout(gitWatch.timer);
  gitWatch.timer = null;
}

function gitPreparing(doc) {
  return Boolean(doc && doc.stage && doc.stage.phase === "preparing");
}

// A lost POST response is not a failed operation. Reconcile using reads only.
let preparePending = false;
let gitUnknown = false;
function unknownGit() {
  gitUnknown = true;
  message("판 변경 결과 미확인 — 다시 연결하면 콤마의 상태만 확인합니다. 변경 요청을 다시 보내지 마세요.", "warning");
}
function knownGit() {
  if (gitUnknown) message("");
  gitUnknown = false;
}
function watchGit(doc) {
  stopGitWatch();
  if ((!gitUnknown && !gitPreparing(doc)) || kw.tab !== "git" || !kw.session || !kw.session.loggedIn) return;
  gitWatch.until = Date.now() + GIT_POLL.limitMs;
  gitWatch.timer = setTimeout(gitTick, GIT_POLL.everyMs);
}

async function gitTick() {
  gitWatch.timer = null;
  const gen = gitWatch.gen;
  if (kw.tab !== "git" || !kw.session || !kw.session.loggedIn || gitWatch.pending > 0) return;
  if (Date.now() >= gitWatch.until) { unknownGit(); return; }
  let doc;
  try {
    doc = await gitCall("/api/git");
  } catch (e) {
    if (gen !== gitWatch.gen) return;
    if (e.status === 401) await refreshSession().catch(() => {});
    else if (!e.status || e.status >= 500) {
      unknownGit();
      if (Date.now() < gitWatch.until) gitWatch.timer = setTimeout(gitTick, GIT_POLL.everyMs);
    } else message(e.message, "error");
    return;
  }
  if (gen !== gitWatch.gen || kw.tab !== "git") return;  // stopped or started again meanwhile: this answer is not drawn
  knownGit();
  renderGit(doc);
  if (gitPreparing(doc)) {
    if (Date.now() < gitWatch.until) gitWatch.timer = setTimeout(gitTick, GIT_POLL.everyMs);
    else unknownGit();
  }
}

async function gitBack() {
  if (document.visibilityState !== "visible" || kw.tab !== "git" || !kw.session || !kw.session.loggedIn || gitWatch.reading) return;
  gitWatch.reading = true;
  try { await loadGit(false); }
  catch (e) { if (e.status === 401) await refreshSession().catch(() => {}); else if (!e.status || e.status >= 500) { unknownGit(); watchGit(kw.git); } else message(e.message, "error"); }
  finally { gitWatch.reading = false; }
}

async function gitPrepare() {
  if (preparePending || gitUnknown || gitPreparing(kw.git)) return;
  const branch = $("kw-git-branch").value;
  const commit = $("kw-git-commit").value.trim() || null;
  if (!branch) { message("가지를 골라 주세요.", "warning"); return; }
  if (commit !== null && !/^[0-9a-f]{40}$/.test(commit)) { message("커밋은 40자리 소문자 16진수입니다.", "warning"); return; }
  preparePending = true;
  stopGitWatch();
  try {
    const doc = await gitCall("/api/git/prepare", { branch: branch, commit: commit });
    renderGit(doc);
    watchGit(doc);
    if (gitPreparing(doc)) message("준비를 시작했습니다. 지금 판은 그대로입니다.", "waiting");
    else message("");  // renderGit already displays the actual result, including an immediate failure.
  } catch (e) {
    if (!e.status || e.status >= 500) unknownGit();
    else if (e.code === "git_busy") message("다른 판을 준비 중입니다. 상태를 확인한 뒤 다시 시도하세요.", "warning");
    else message(e.message, "error");
    watchGit(kw.git);
  } finally { preparePending = false; }
}

// KOVA kovaweb_1216 Git 통합(부모 12/16): 취소 답이 받았는지를 말함 — 못 받음(cancelDeferred)이면 다시 누르라고, 준비 중 취소를
// 받았으면(cancelRequested) 멈추는 중이며 다음 부팅에 안 들어감을, 그 밖에는 취소함을. 요청 수락(cancelRequested)과 취소 완료
// (다시 읽은 cancelled)는 따로 말함.
async function gitCancel() {
  stopGitWatch();
  try {
    const doc = await gitCall("/api/git/cancel", {});
    renderGit(doc);
    watchGit(doc);
    const answer = doc.cancel || {};
    if (answer.cancelDeferred) message(CANCEL_DEFERRED[answer.cancelDeferred] || answer.cancelDeferred, "warning");
    else if (answer.cancelRequested) message("취소를 받았습니다 — 준비를 멈추는 중이며, 이 판은 다음 부팅에 들어가지 않습니다.", "success");
    else message("준비한 판을 취소했습니다.", "success");
  } catch (e) { message(e.message, "error"); watchGit(kw.git); }
}

// ---- network ----
const VPN_TEXT = {
  notInstalled: "설치 안 됨", installing: "설치 중", installFailed: "설치 실패", starting: "켜는 중", authorizing: "로그인 기다림",
  approvalRequired: "관리 화면 승인 기다림", connected: "연결됨", stopped: "꺼짐", needsLogin: "등록 안 됨",
  daemonUnavailable: "쓸 수 없음", gatewayUnavailable: "쓸 수 없음",
};

function renderNetwork(doc) {
  $("kw-wifi").textContent = doc.wifi && doc.wifi.address ? "콤마 Wi-Fi 주소 " + doc.wifi.address : "Wi-Fi 주소 없음";
  const vpn = doc.vpn || { state: "notInstalled" };
  const box = $("kw-vpn");
  box.textContent = (VPN_TEXT[vpn.state] || vpn.state) + (vpn.host ? " · " + vpn.host : "");
  box.className = "kw-state " + (vpn.state === "connected" ? "success" : vpn.state === "installFailed" ? "error" : "waiting");
  show($("kw-vpn-login"), Boolean(vpn.loginUrl));
  if (vpn.loginUrl) $("kw-vpn-url").href = vpn.loginUrl;
  const state = vpn.state;
  // KOVA kova_kovaweb_1216_webfix W2: a page open at the VPN address does not change the VPN (that would cut the page) - the
  // buttons go and the reason shows; on the Wi-Fi page the VPN address it can also be opened at
  const here = Boolean(doc.viaVpn);
  show($("kw-vpn-here"), here);
  show($("kw-vpn-connect"), !here && (state === "stopped" || state === "needsLogin" || state === "starting"));
  show($("kw-vpn-stop"), !here && (state === "connected" || state === "authorizing" || state === "approvalRequired"));
  show($("kw-vpn-disconnect"), !here && ["connected", "authorizing", "approvalRequired", "stopped", "starting", "gatewayUnavailable"].includes(state));
  const reach = $("kw-vpn-address");
  const also = !here && state === "connected" && vpn.host;
  reach.textContent = also ? "VPN 이 켜져 있는 동안 " + vpn.host + ":" + (window.location.port || "8085") + " 로도 열립니다(그 주소에서 한 번 더 등록)." : "";
  show(reach, Boolean(also));
  const lab = doc.lab || {};
  const keyText = { installed: "연구실 키 있음", missing: "연구실 키 없음", outdated: "옛 연구실 키 — 넣기를 누르면 바꿈" };
  $("kw-lab").textContent = lab.error ? lab.error : !lab.key ? "쓸 수 없음" :
    (keyText[lab.key.state] || lab.key.state) + (lab.ssh && lab.ssh.enabled ? " · SSH 켜짐" : " · SSH 꺼짐");
}

async function loadNetwork() {
  const doc = await api("/api/network");
  renderNetwork(doc);
  watchVpn(doc);
}

// KOVA kova_kovaweb_1216_fix2 [인증 고침 A2] (비서실장님 코드 검토): the VPN moves on after an answer - Tailscale's login address
// comes later. While the state is one of VPN_WAITING without a login address the page reads it again every VPN_POLL.everyMs, up to
// VPN_POLL.limitMs; it stops at a login address, at any other state, on an error, off this tab or logged out. Back on the page
// (visibilitychange, focus) it reads it at once. The login address stays a link the user opens (never opened by itself).
// KOVA: VPN 기다림 상태면 2초마다 최대 2분 다시 읽음 · 로그인 주소·다른 상태·오류면 멈춤 · 돌아오면 새로 읽음.
const VPN_WAITING = ["authorizing", "starting", "approvalRequired"];
const VPN_POLL = { everyMs: 2000, limitMs: 120000 };
const vpnWatch = { timer: null, until: 0, reading: false };

function vpnWaiting(doc) {
  const v = doc && doc.vpn;
  return Boolean(v && VPN_WAITING.includes(v.state) && !v.loginUrl);
}

function stopVpnWatch() {
  if (vpnWatch.timer !== null) clearTimeout(vpnWatch.timer);
  vpnWatch.timer = null;
}

function watchVpn(doc) {
  stopVpnWatch();
  if (!vpnWaiting(doc)) return;
  vpnWatch.until = Date.now() + VPN_POLL.limitMs;
  vpnWatch.timer = setTimeout(vpnTick, VPN_POLL.everyMs);
}

async function vpnTick() {
  vpnWatch.timer = null;
  if (kw.tab !== "network" || !kw.session || !kw.session.loggedIn || Date.now() >= vpnWatch.until) return;
  let doc;
  try {
    doc = await api("/api/network");
  } catch (e) {
    if (e.status === 401) await refreshSession().catch(() => {}); else message(e.message, "error");
    return;
  }
  if (kw.tab !== "network") return;
  renderNetwork(doc);
  if (vpnWaiting(doc) && Date.now() < vpnWatch.until) vpnWatch.timer = setTimeout(vpnTick, VPN_POLL.everyMs);
}

async function networkBack() {
  if (document.visibilityState !== "visible" || kw.tab !== "network" || !kw.session || !kw.session.loggedIn || vpnWatch.reading) return;
  vpnWatch.reading = true;
  try { await loadNetwork(); }
  catch (e) { if (e.status === 401) await refreshSession().catch(() => {}); else message(e.message, "error"); }
  finally { vpnWatch.reading = false; }
}

async function vpn(action) {
  if (action === "disconnect" && !window.confirm("VPN 등록을 지웁니다. 다시 쓰려면 새로 로그인해야 합니다. 계속할까요?")) return;
  try {
    const doc = await api("/api/vpn/" + action, {});
    renderNetwork(doc);
    watchVpn(doc);
    message("VPN: 요청했습니다.", "success");
  }
  catch (e) {
    if (e.code === "vpn_change_needs_wifi") message("이 화면은 VPN 주소로 열려 있어 VPN 을 바꾸지 않았습니다 — 콤마와 같은 Wi-Fi 에서 바꿔 주세요.", "warning");
    else message(e.message, "error");
  }
}

async function labInstall() {
  try { renderNetwork(await api("/api/lab/install", {})); message("연구실 키를 넣었습니다.", "success"); }
  catch (e) { message(e.message, "error"); }
}

// ---- device ----
function requestId() {
  const bytes = new Uint8Array(12);
  crypto.getRandomValues(bytes);
  return Array.from(bytes, (b) => b.toString(16).padStart(2, "0")).join("");
}

// KOVA kova_modelpick_1219 A: the comma model and the eGPU on their own lines, '지금' only for what really runs (offroad: the last
// drive), every reason in Korean, the stored state as it is. KOVA: 콤마 안·eGPU 두 줄, 실제로 돈 모델, 까닭 모두, 받은 상태 그대로.
const MODEL_STORED_TEXT = { builtin: "판에 듦", verified: "받아 둠", partial: "받다 멈춤", none: "안 받음" };
const EGPU_STATUS_TEXT = { connected: "연결됨", not_connected: "지금 안 보임(전에 본 적 있음)", never_seen: "한 번도 안 봄" };

function modelPlace(target) { return target === "egpu" ? "eGPU" : target === "comma" ? "콤마 안" : ""; }

function modelRan(name, target) { return (name || "이름 모름") + (modelPlace(target) ? " (" + modelPlace(target) + ")" : ""); }

function modelSummary(doc) {
  const current = doc.current || {};
  const hw = doc.hardware || {};
  const offroad = Boolean(doc.device && doc.device.offroad);
  const lines = ["콤마 안: " + ((current.commaModel && current.commaModel.displayName) || "이름 모름")];
  let egpu = EGPU_STATUS_TEXT[hw.egpuStatus] || "상태 모름";
  if (hw.egpuStatus === "load_failed")
    egpu = "연결됐지만 " + (offroad ? "지난 주행에" : "이번 시동에") + " 못 올림(" + (hw.egpuFailureText || hw.egpuFailure || "까닭 모름") + ")";
  lines.push("eGPU: " + egpu);
  const run = current.lastRun;
  if (!offroad && current.state === "running") lines.push("지금: " + modelRan(current.displayName, current.target));
  else if (!offroad && current.state === "loading") lines.push("지금: 큰 모델 올리는 중");
  else if (!offroad) lines.push("지금: 확인 중");
  else lines.push("지난 주행: " + (run && run.target ? modelRan(run.displayName, run.target) : "기록 없음"));
  const chosen = (doc.models || []).find((m) => m.isCurrent);
  if (chosen && hw.egpuSeen) lines.push("고른 eGPU 모델: " + chosen.displayName);
  if (doc.next) lines.push("다음 시동: " + (doc.next.displayName || doc.next.modelId));
  return lines;
}

function modelCanPick(m) { return Boolean(m.request && (m.request.allowed || m.request.meteredConsentAllowed)) && !m.isNext; }

function modelNote(m) {
  const tags = [];
  if (m.isRunning) tags.push("지금 달리는 중");
  else if (m.isCurrent) tags.push("고른 모델");
  if (m.isNext) tags.push("다음 시동");
  tags.push(MODEL_STORED_TEXT[m.stored] || String(m.stored));
  return tags.join(" · ");
}

function modelWhyNot(m) {
  if (modelCanPick(m) || m.isNext) return "";
  const texts = (m.reasonTexts && m.reasonTexts.length ? m.reasonTexts : m.unselectableReasons) || [];
  return texts.length ? "고를 수 없음: " + texts.join(", ") : "";
}

function renderModels(doc) {
  kw.models = doc;
  const next = doc.next;
  const summary = $("kw-models-current");
  summary.replaceChildren();
  for (const line of modelSummary(doc)) {
    const div = document.createElement("div");
    div.textContent = line;
    summary.appendChild(div);
  }
  const unschedule = doc.actions && doc.actions.unschedule;
  show($("kw-models-unschedule"), Boolean(next && unschedule && unschedule.allowed));
  const list = $("kw-models-list");
  list.replaceChildren();
  if (!(doc.models || []).some(modelCanPick)) {
    const none = document.createElement("p");
    none.className = "kw-muted kw-models-none";
    none.textContent = "지금 이 판에서 고를 수 있는 모델이 없습니다.";
    list.appendChild(none);
  }
  for (const m of doc.models || []) {
    const row = document.createElement("div");
    row.className = "kw-row";
    const text = document.createElement("div");
    text.className = "kw-grow";
    const name = document.createElement("div");
    name.className = "kw-name";
    name.textContent = m.displayName + " " + m.version;
    const note = document.createElement("div");
    note.className = "kw-small kw-muted";
    note.textContent = modelNote(m);
    text.append(name, note);
    const why = modelWhyNot(m);
    if (why) {
      const whyEl = document.createElement("div");
      whyEl.className = "kw-small kw-muted";
      whyEl.textContent = why;
      text.appendChild(whyEl);
    }
    const pick = document.createElement("button");
    pick.textContent = "다음 시동 때 이 모델";
    pick.disabled = !modelCanPick(m);
    pick.addEventListener("click", () => modelRequest(m));
    row.append(text, pick);
    list.appendChild(row);
  }
}

async function loadModels() { renderModels(await api("/api/models")); }

async function modelRequest(m) {
  if (m.request.meteredConsentAllowed && !window.confirm("데이터 요금이 나가는 망입니다. 그래도 받을까요?")) return;
  try {
    await api("/api/models/request", { requestId: requestId(), expectedRevision: kw.models.revision, modelId: m.modelId,
      sha256: m.sha256, schedule: true, allowMetered: Boolean(m.request.meteredConsentAllowed) });
    message("요청했습니다. 받은 뒤 다음 시동 때 작동합니다.", "success");
  } catch (e) { message(e.message, "error"); }
  await loadModels().catch(() => {});
}

async function modelUnschedule() {
  try {
    await api("/api/models/unschedule", { requestId: requestId(), expectedRevision: kw.models.revision });
    message("다음 시동 예약을 취소했습니다.", "success");
  } catch (e) { message(e.message, "error"); }
  await loadModels().catch(() => {});
}

async function restart() {
  if (!window.confirm("지금 콤마를 재시작할까요? 주행 중이면 조향·가감속이 곧바로 끝납니다.")) return;
  try { await api("/api/device/restart", { confirm: true }); message("재시작을 요청했습니다.", "success"); }
  catch (e) { message(e.message, "error"); }
}

async function logout() {
  // KOVA webfix W3: '이 브라우저 등록 해제' (the route keeps its name) - asked first, the way back is the code in the car
  if (!window.confirm("이 브라우저 등록을 해제합니다. 다시 쓰려면 콤마 화면 코드로 다시 등록해야 합니다. 계속할까요?")) return;
  // KOVA final F3: a refused or failed request leaves the cookie and the registration (the comma clears the cookie only in
  // its answer after the revoke), so the page stays as it is and says so; the done line only when the comma took it and the
  // session read again says this browser is not registered.
  try { await api("/api/logout", {}); }
  catch (e) { message("이 브라우저 등록을 해제하지 못했습니다 — " + e.message, "error"); return; }
  try { await refreshSession(); }
  catch (e) { message("등록 해제 결과를 확인하지 못했습니다 — 페이지를 새로 고쳐 확인해 주세요.", "error"); return; }
  if (kw.session && kw.session.loggedIn === false) message("이 브라우저 등록을 해제했습니다.", "success");
  else message("등록 해제가 확인되지 않았습니다 — 이 브라우저는 아직 등록돼 있습니다.", "error");
}

// ---- tabs ----
async function openTab(tab) {
  kw.tab = tab;
  stopVpnWatch();
  stopGitWatch();
  for (const button of document.querySelectorAll("nav.kw-nav button")) {
    if (button.dataset.tab === tab) button.setAttribute("aria-current", "page"); else button.removeAttribute("aria-current");
  }
  for (const section of document.querySelectorAll("section[data-part]")) show(section, section.id === "kw-" + tab);
  message("");
  try {
    if (tab === "settings") await loadSettings();
    else if (tab === "git") await loadGit(false);
    else if (tab === "network") await loadNetwork();
    else if (tab === "models") await loadModels();
  } catch (e) {
    if (e.status === 401 && kw.session && kw.session.loggedIn) await refreshSession(); else message(e.message, "error");
  }
}

async function refreshSession() {
  stopVpnWatch();
  stopGitWatch();
  kw.session = await api("/api/session");
  const loggedIn = kw.session.loggedIn;
  const device = kw.session.device || {};
  $("kw-dot").classList.toggle("on", loggedIn);
  $("kw-drive").textContent = device.offroad ? "시동 꺼짐" : device.parked ? "주차" : "주행 중";
  show($("kw-login"), !loggedIn);
  show($("kw-vpn-first"), !loggedIn && Boolean(kw.session.viaVpn));
  show($("kw-nav"), true);
  const parts = new Set(kw.session.parts || []);
  for (const button of document.querySelectorAll("nav.kw-nav button")) show(button, parts.has(button.dataset.tab));
  show($("kw-pair-start"), !loggedIn && parts.has("owner"));
  for (const id of ["kw-git-prepare", "kw-git-cancel", "kw-vpn-connect", "kw-vpn-stop", "kw-vpn-disconnect",
                     "kw-lab-install", "kw-restart", "kw-logout"]) $(id).disabled = !loggedIn;
  const first = parts.has(kw.tab) ? kw.tab : ["settings", "git", "network", "models", "device"].find((t) => parts.has(t));
  if (first) await openTab(first);
}

let sessionStarting = false;
async function connectPage() {
  if (kw.session || sessionStarting) return;
  sessionStarting = true;
  try { await refreshSession(); }
  catch (e) {
    message(e.status ? e.message : "콤마에 연결하지 못했습니다. 같은 와이파이 또는 VPN에 연결하고 콤마 주소를 확인하세요. 다시 연결하거나 이 화면으로 돌아오면 재시도합니다.", "error");
  } finally { sessionStarting = false; }
}

document.addEventListener("DOMContentLoaded", () => {
  $("kw-pair-start").addEventListener("click", pairStart);
  $("kw-pair-add").addEventListener("click", () => pairConfirm("add"));
  $("kw-pair-recover").addEventListener("click", () => pairConfirm("recover"));
  $("kw-git-prepare").addEventListener("click", gitPrepare);
  $("kw-git-cancel").addEventListener("click", gitCancel);
  $("kw-git-refresh").addEventListener("click", () => loadGit(true).catch((e) => message(e.message, "error")));
  $("kw-vpn-connect").addEventListener("click", () => vpn("connect"));
  $("kw-vpn-stop").addEventListener("click", () => vpn("stop"));
  $("kw-vpn-disconnect").addEventListener("click", () => vpn("disconnect"));
  $("kw-lab-install").addEventListener("click", labInstall);
  $("kw-restart").addEventListener("click", restart);
  $("kw-models-unschedule").addEventListener("click", modelUnschedule);
  $("kw-logout").addEventListener("click", logout);
  for (const button of document.querySelectorAll("nav.kw-nav button")) button.addEventListener("click", () => openTab(button.dataset.tab));
  document.addEventListener("visibilitychange", networkBack);
  window.addEventListener("focus", networkBack);
  document.addEventListener("visibilitychange", gitBack);
  window.addEventListener("focus", gitBack);
  window.addEventListener("online", gitBack);
  window.addEventListener("online", connectPage);
  window.addEventListener("focus", connectPage);
  connectPage();
});
