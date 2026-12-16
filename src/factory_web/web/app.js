// 웹 관제 화면: /events(SSE)로 상태를 받아 그리고, 버튼은 /api/... 로 보낸다.
'use strict';

const COLORS = ['BLUE', 'RED', 'GREEN', 'YELLOW'];
const KO = { BLUE: '파랑', RED: '빨강', GREEN: '초록', YELLOW: '노랑' };
const HEX = { BLUE: '#3B82F6', RED: '#EF4444', GREEN: '#10B981', YELLOW: '#EAB308' };
const STAGES = [
  ['TO_ZONE', '구역 이동'], ['ALIGN', '정렬'], ['LIFT', '들기'], ['LEAVE_ZONE', '구역 출발'],
  ['TO_OUTBOUND', '출고장'], ['DROP', '내려놓기'], ['RETURN', '복귀'], ['DONE', '완료'],
];
const STAGE_KO = Object.fromEntries(STAGES);
Object.assign(STAGE_KO, {
  PARKING: '팔 대기 자세', STARTING: '반출 시작', ACCEPTED: '승인됨', PAUSED_SAFETY: '안전 정지',
  FAILED: '실패', CANCEL_REQUESTED: '취소 요청됨', CANCEL_REJECTED: '취소 거절', CANCELED: '취소됨',
});
const CARRY = new Set(['LIFT', 'LEAVE_ZONE', 'TO_OUTBOUND', 'DROP']);     // 포크 위에 팔레트가 있는 단계
const END = new Set(['DONE', 'FAILED', 'CANCELED']);
const SORT_KO = { IDLE: '대기', RUNNING: '분류 중', STOPPED_FALLBACK: '정지 픽', PAUSED: '일시 정지', DONE: '완료' };
const LANDMARK_KO = { site_office: '현장 사무실', charging_station: '충전소' };
const FONT = "'Pretendard Variable', Pretendard, 'Malgun Gothic', sans-serif";

const $ = (id) => document.getElementById(id);
let S = null;              // 마지막 상태
let layout = null;         // 구역 좌표 (zone_poses.yaml)
let mapImg = null, mapV = null;
const trail = [];
let cam = 'pose';
let lastStage = null, lastIdx = -1;
let alertKey = '';
let lastEpoch = null, simPhase = null;
let shuttingDown = false;
let view = 'map';                // 지도 칸 탭: 'map' | 'sort'

// ------------------------------------------------------------ 통신
function connect() {
  const es = new EventSource('/events');
  es.onmessage = (e) => { S = JSON.parse(e.data); render(); };
  es.onerror = () => {
    chip('chip-link', 'bad', '연결 끊김');
    if (shuttingDown) {                            // 서버가 꺼짐 = 종료 끝
      es.close();
      $('shutdown').querySelector('.spinner').style.display = 'none';
      $('shutdown-text').innerHTML = '모두 종료했습니다<small>시뮬레이션 · 화면 · 웹 서버가 꺼졌어요. 이 탭은 닫아도 됩니다</small>';
      window.close();                              // 스크립트로 연 탭이 아니면 브라우저가 막음
    }
  };
  es.onopen = () => chip('chip-link', 'ok', '연결');
}

async function api(name, body = {}) {
  try {
    const r = await fetch('/api/' + name, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
    return await r.json();
  } catch (e) {
    return { ok: false, message: '서버에 연결할 수 없음' };
  }
}

function toast(msg, bad = false) {
  const t = $('toast');
  t.textContent = msg;
  t.className = 'toast show' + (bad ? ' bad' : '');
  clearTimeout(toast.h);
  toast.h = setTimeout(() => { t.className = 'toast'; }, 2800);
}

async function run(btn, name, body) {
  if (btn) btn.disabled = true;
  const r = await api(name, body);
  if (btn) btn.disabled = false;
  toast(r.message || (r.ok ? '완료' : '실패'), !r.ok);
  return r;
}

const esc = (s) => String(s ?? '').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const hms = (t) => new Date(t * 1000).toTimeString().slice(0, 8);
const dur = (s) => (s < 60 ? `${s.toFixed(0)}s` : `${Math.floor(s / 60)}m${String(Math.round(s % 60)).padStart(2, '0')}`);

function chip(id, cls, text) {
  const el = $(id);
  el.className = 'dot-chip ' + cls;
  el.querySelector('b').textContent = text;
}

// ------------------------------------------------------------ 상태 → 화면
// 창이 작으면(원격 접속·노트북) 전체를 줄여 한 화면에 다 보이게. 너무 작아 못 읽게 되면 0.6에서 멈추고 스크롤
function fitScreen() {
  const z = Math.max(0.6, Math.min(1, window.innerWidth / 1600, window.innerHeight / 900));
  document.documentElement.style.setProperty('--z', z.toFixed(3));
}
window.addEventListener('resize', fitScreen);
fitScreen();

function render() {
  const inv = S.inventory;
  const invOk = inv && S.inventory_age < 3, robOk = S.robot && S.robot_age < 2;
  chip('chip-sort', invOk ? 'ok' : 'bad', invOk ? '분류 관리자' : '분류 관리자 없음');
  chip('chip-robot', robOk ? 'ok' : 'warn', robOk ? '지게차 위치' : '위치 모름');
  const camAge = S.cams && S.cams[cam];
  chip('chip-cam', camAge != null && camAge < 2 ? 'ok' : 'warn', camAge != null && camAge < 2 ? '카메라' : '카메라 없음');

  const es = $('estop');
  es.classList.toggle('on', !!S.e_stop);
  $('estop-text').textContent = S.e_stop ? '비상정지 해제' : '비상정지';

  if (S.robot) {
    const [x, y] = S.robot;
    const l = trail[trail.length - 1];
    if (!l || Math.hypot(l[0] - x, l[1] - y) > 0.05) trail.push([x, y]);
    if (trail.length > 800) trail.shift();
  }
  if (S.epoch !== lastEpoch) {                    // 서버가 기록을 비웠음 → 화면 쪽도 비움
    if (lastEpoch !== null) {
      trail.length = 0; alertKey = ''; lastIdx = -1;
      $('alerts').innerHTML = '<li class="empty">경보 없음 — 정상 운행 중</li>';
    }
    lastEpoch = S.epoch;
  }
  renderSim();
  renderKpis(inv);
  renderPallets(inv);
  renderSort(inv);
  renderFetch();
  renderAlerts();
  renderReports();
  tickDemo();
  tickCopilotFlow();
  if (view === 'sort') renderSortStats(inv);
  if (S.map && S.map.v !== mapV) loadMap();
}

function renderSim() {
  const sim = S.sim || {};
  const busy = sim.phase === 'restarting';
  $('sim-banner').classList.toggle('show', busy);
  if (busy) $('sim-banner-text').textContent = `${sim.message} · ${Math.round(S.now - sim.t)}초`;
  if (simPhase === 'restarting' && sim.phase !== 'restarting') {
    toast(sim.message, sim.phase === 'failed');
    mapV = null;                                   // 지도도 새로 받기
  }
  simPhase = sim.phase;
  document.querySelector('#reset-menu [data-act="restart"]').disabled = busy;
}

function renderKpis(inv) {
  const p = inv ? inv.processed : 0, t = inv ? inv.target : 0;
  $('k-sort-v').textContent = p;
  $('k-sort-t').textContent = `/ ${t}`;
  $('ring').style.strokeDashoffset = 113.1 * (1 - (t ? Math.min(1, p / t) : 0));
  $('k-sort-s').textContent = inv ? `${SORT_KO[inv.sort_state] || inv.sort_state} · 컨베이어 정지 ${inv.conveyor_stops}` : '분류 관리자 없음';

  const total = inv ? inv.counts.reduce((a, b) => a + b, 0) : 0;
  $('k-total').textContent = total;
  $('k-total-s').textContent = inv ? `미분류 ${inv.unsorted} · 출고장 빈 칸 ${inv.outbound_free}` : '—';

  const done = (S.fetch_hist || []).filter((h) => h.result === 'DONE');
  $('k-fetch').textContent = done.length;
  const fail = (S.fetch_hist || []).length - done.length;
  $('k-fetch-s').textContent = done.length
    ? `평균 ${dur(done.reduce((a, h) => a + h.sec, 0) / done.length)}${fail ? ` · 실패/취소 ${fail}` : ''}`
    : '평균 —';

  $('k-speed').textContent = (S.speed || 0).toFixed(2);
  const f = S.fetch, active = f && f.stage && !END.has(f.stage);
  $('k-speed-s').textContent = active ? (STAGE_KO[f.stage] || f.stage) : '대기점';

  const a = (S.alerts || [])[0];
  const recent = a && S.now - a.t < 3 && a.level > 0;
  const [cls, v] = S.e_stop ? ['bad', '비상정지'] : recent ? (a.level === 2 ? ['bad', '정지'] : ['warn', '감속']) : ['ok', '정상'];
  $('k-safe').className = 'kpi ' + cls;
  $('k-safe-v').textContent = v;
  const ac = S.alert_count || [0, 0, 0];
  $('k-safe-s').textContent = `감속 ${ac[1]} · 정지 ${ac[2]}`;
}

function renderPallets(inv) {
  const box = $('pallets');
  if (!box.children.length) {
    box.innerHTML = COLORS.map((c) => `
      <div class="pal" style="--c:${HEX[c]}" id="pal-${c}">
        <div class="pal-top"><span class="pal-name">${KO[c]}</span><span class="pal-tags"></span></div>
        <div class="pal-mid"><span class="pal-cnt"><span>0</span><small>/ 8</small></span>
          <span class="cells">${'<i></i>'.repeat(8)}</span></div>
        <button class="btn ghost" data-fetch="${c}">전체 반출</button>
      </div>`).join('');
    box.querySelectorAll('[data-fetch]').forEach((b) => b.onclick = () => {
      const c = b.dataset.fetch;
      if (confirm(`${KO[c]} 팔레트를 출고장으로 반출할까요?`)) run(b, 'fetch', { color: c });
    });
  }
  const il = S.interlock;
  const busy = S.fetch && S.fetch.stage && !END.has(S.fetch.stage);
  COLORS.forEach((c, i) => {
    const el = $('pal-' + c);
    const n = inv ? inv.counts[i] : 0;
    el.querySelector('.pal-cnt span').textContent = n;
    el.querySelectorAll('.cells i').forEach((d, k) => d.classList.toggle('on', k < n));
    const tags = [];
    if (inv && inv.reserved[i]) tags.push('<span class="tag hot">반출 중</span>');
    if (inv && !inv.pallet_present[i]) tags.push('<span class="tag">없음</span>');
    if (il && il.blocked[i]) tags.push('<span class="tag red">팔 금지</span>');
    if (n >= 8) tags.push('<span class="tag hot">가득</span>');
    el.querySelector('.pal-tags').innerHTML = tags.join('');
    el.querySelector('button').disabled = !inv || n === 0 || !!inv.reserved[i] || busy;
  });
  checkProactiveFetch(inv, busy);
  $('outbound').textContent = inv ? `출고장 빈 칸 ${inv.outbound_free} / 4` : '출고장 —';
  const blocked = il && il.blocked.some(Boolean);
  $('interlock').className = 'interlock' + (blocked ? ' blocked' : '');
  $('interlock').querySelector('span').textContent = il
    ? `인터록 · ${il.reason || (blocked ? '팔 금지 구역 있음' : '모든 팔레트 열림')}`
    : '인터록 신호 없음';
}

function renderSort(inv) {
  const st = inv ? inv.sort_state : '—';
  const el = $('sort-state');
  el.textContent = SORT_KO[st] || st;
  el.className = 'pill ' + st;
  const p = inv ? inv.processed : 0, t = inv ? inv.target : 0;
  $('belt').classList.toggle('run', st === 'RUNNING');
  $('belt-fill').style.width = t ? Math.min(100, p / t * 100) + '%' : '0';
  $('belt-label').textContent = inv ? `${p} / ${t} 상자` : '분류 관리자 없음';
  $('sort-start').disabled = !inv || st === 'RUNNING';
  $('sort-stop').disabled = !inv || st !== 'RUNNING';
  const c = S.carton;
  $('carton').innerHTML = c && typeof c === 'object' && c.color
    ? `현재 상자 <b style="color:${HEX[c.color] || 'inherit'}">${KO[c.color] || esc(c.color)}</b>`
      + `${c.mass_kg != null ? ' · ' + Number(c.mass_kg).toFixed(2) + ' kg' : ''}${c.track_id != null ? ' · 추적 #' + esc(c.track_id) : ''}`
    : '현재 상자 —';
}

function renderFetch() {
  const f = S.fetch;
  const stage = f && f.stage;
  const log = S.fetch_log || [];
  const idx = STAGES.findIndex(([k]) => k === stage);
  if (idx >= 0) lastIdx = idx;
  // 단계별 걸린 시간: 그 단계에 처음 들어간 시각 ~ 다음 기록 시각 (진행 중이면 지금까지)
  const spent = {};
  log.forEach((e, i) => {
    const end = log[i + 1] ? log[i + 1].t : (END.has(e.stage) ? e.t : S.now);
    spent[e.stage] = (spent[e.stage] || 0) + (end - e.t);
  });
  const paused = stage === 'PAUSED_SAFETY', failed = stage === 'FAILED' || stage === 'CANCELED';
  $('timeline').innerHTML = STAGES.map(([k, label], i) => {
    let cls = 'tl';
    const cur = idx >= 0 ? idx : lastIdx;
    if (stage === 'DONE' || (cur >= 0 && i < cur)) cls += ' done';
    else if (i === cur && f && !END.has(stage)) cls += paused ? ' paused' : ' now';
    else if (i === cur && failed) cls += ' fail';
    const s = spent[k];
    return `<div class="${cls}"><div class="node">${cls.includes('done') ? '✓' : i + 1}</div>`
      + `<div class="name">${label}</div><div class="dur">${s != null && k !== 'DONE' ? dur(s) : ''}</div></div>`;
  }).join('');

  const active = stage && !END.has(stage);
  $('fetch-swatch').style.background = f && f.color ? HEX[f.color] : '';
  const total = log.length ? (END.has(stage) ? log[log.length - 1].t : S.now) - log[0].t : 0;
  $('fetch-text').textContent = f
    ? `${KO[f.color] || f.color || ''} 반출 · ${STAGE_KO[stage] || stage}${log.length ? ' · ' + dur(total) : ''}${f.detail ? ' — ' + f.detail : ''}`
    : '반출 대기 중';
  $('hud-job').textContent = active ? `${KO[f.color] || ''} ${STAGE_KO[stage] || stage}` : '대기';
  $('cancel').disabled = !active;
  $('fetch-hist').innerHTML = (S.fetch_hist || []).slice(-5).reverse().map((h) =>
    `<span class="fh${h.result === 'DONE' ? '' : ' bad'}" title="${hms(h.t)} ${STAGE_KO[h.result] || h.result}">`
    + `<i style="background:${HEX[h.color] || '#888'}"></i>${h.result === 'DONE' ? dur(h.sec) : (STAGE_KO[h.result] || h.result)}</span>`).join('');
  if (stage !== lastStage && (stage === 'TO_ZONE' || stage === 'STARTING' || stage === 'ACCEPTED')) trail.length = 0;
  lastStage = stage;

  if (S.robot) {
    const [x, y, yaw] = S.robot;
    $('hud-pos').textContent = `${x.toFixed(2)}, ${y.toFixed(2)} m`;
    $('hud-yaw').textContent = `${((yaw * 180 / Math.PI + 360) % 360).toFixed(0)}°`;
  }
}

function renderAlerts() {
  const list = $('alerts');
  const al = S.alerts || [];
  if (!al.length) return;
  const key = al.length + ':' + al[0].t;
  if (key === alertKey) return;
  const fresh = alertKey !== '';
  alertKey = key;
  const LV = ['정보', '감속', '정지'];
  list.innerHTML = al.map((a, i) =>
    `<li class="l${a.level}${fresh && i === 0 ? ' fresh' : ''}${a.snap ? ' has-snap' : ''}" data-idx="${i}"><span class="lv">${LV[a.level] || a.level}</span>`
    + `<span>${esc(a.message)}${a.distance > 0 ? ` <small style="color:var(--faint)">${a.distance.toFixed(1)} m</small>` : ''}${a.snap ? '<span class="snap-badge">사진</span>' : ''}</span>`
    + `<span class="t">${hms(a.t)}</span></li>`).join('');
  list.querySelectorAll('li.has-snap').forEach((li) => li.onclick = () => {
    const a = al[Number(li.dataset.idx)];
    if (!a || !a.snap) return;
    $('snap-title').textContent = `[${LV[a.level] || a.level}] ${a.message}`;
    $('snap-sub').textContent = `${hms(a.t)}${a.distance > 0 ? ` · 거리 ${a.distance.toFixed(1)} m` : ''}`;
    $('snap-img').src = `/snap/${a.snap}.jpg`;
    $('snap-modal').hidden = false;
  });
}

// ------------------------------------------------------------ 자동 사건 보고서 (/forklift/agent/report)
const seenReports = new Set();
function renderReports() {
  const reps = (S && S.reports) || [];
  reps.forEach((r) => {
    const k = `${r.incident_id}:${r.time}`;
    if (seenReports.has(k)) return;
    seenReports.add(k);
    const meta = `${r.backend === 'claude' ? 'Claude' : '규칙 기반'} · ${r.latency_s != null ? r.latency_s + 's' : ''}`;
    addMsg('bot', `<b>[자동 사건 보고서 #${esc(r.incident_id ?? '')}]</b>\n${esc(r.report)}<span class="meta">${esc(meta)}</span>`);
  });
}

// ------------------------------------------------------------ 능동형 만차 출고 추천
const proactiveAsked = {};
function checkProactiveFetch(inv, busy) {
  if (!inv) return;
  COLORS.forEach((c, i) => {
    const n = inv.counts[i] || 0;
    if (n < 6) { proactiveAsked[c] = false; return; }
    if (proactiveAsked[c] || busy || inv.reserved[i] || !inv.pallet_present[i] || inv.outbound_free <= 0 || S.e_stop) return;
    proactiveAsked[c] = true;
    const msg = addMsg('bot',
      `<b>[자동 추천]</b> ${KO[c]} 팔레트가 <b>${n}/8개</b>로 곧 꽉 찹니다. 지금 출고장으로 반출할까요?`
      + `<div class="approve"><button class="btn primary sm" data-ok="${c}">${KO[c]} 반출 승인</button>`
      + `<button class="btn ghost sm" data-no>나중에</button></div>`);
    const ok = msg.querySelector('[data-ok]');
    ok.onclick = async () => {
      const res = await run(ok, 'fetch', { color: c });
      msg.querySelector('.approve').textContent = res.ok ? '승인함 ✓' : '반출 실패';
    };
    msg.querySelector('[data-no]').onclick = () => { msg.querySelector('.approve').textContent = '보류함'; };
  });
}

// ------------------------------------------------------------ 원클릭 운영 브리핑
function buildBriefing() {
  const now = new Date().toLocaleString('ko-KR');
  const inv = S && S.inventory;
  const hist = (S && S.fetch_hist) || [];
  const done = hist.filter((h) => h.result === 'DONE');
  const avgSec = done.length ? (done.reduce((a, h) => a + (h.sec || 0), 0) / done.length).toFixed(1) + '초' : '—';
  const ac = (S && S.alert_count) || [0, 0, 0];
  const upMin = S && S.started ? Math.floor((Date.now() / 1000 - S.started) / 60) : 0;
  const lines = [
    `# 공장 관제 운영 브리핑`,
    `- 작성 시각: ${now} (가동 ${upMin}분)`,
    `- 비상정지: ${S && S.e_stop ? '발동 중' : '해제'} · 지게차 위치: ${S && S.robot ? `(${S.robot[0].toFixed(2)}, ${S.robot[1].toFixed(2)} m)` : '미확인'}`,
    ``,
    `## 1. 분류 셀 현황`,
    inv ? `- 상태: ${SORT_KO[inv.sort_state] || inv.sort_state} · 진행: ${inv.processed}/${inv.target}개 · 미분류: ${inv.unsorted}개 · 컨베이어 정지: ${inv.conveyor_stops}회`
        : `- 분류 관리자 연결 없음`,
    inv ? `- 색별 재고: ${COLORS.map((c, i) => `${KO[c]} ${inv.counts[i]}/8`).join(' · ')} (출고장 빈 칸 ${inv.outbound_free}/4)` : '',
    ``,
    `## 2. 지게차 반출 기록`,
    `- 완료: ${done.length}회 / 전체 ${hist.length}회 (평균 소요: ${avgSec})`,
    ...(hist.length ? hist.slice(-8).reverse().map((h) => `  - [${hms(h.t)}] ${KO[h.color] || h.color}: ${STAGE_KO[h.result] || h.result}${h.sec ? ` (${dur(h.sec)})` : ''}`) : ['  - 기록 없음']),
    ``,
    `## 3. 안전 경보 요약`,
    `- 감속: ${ac[1]}회 · 정지: ${ac[2]}회 · 정보: ${ac[0]}회`,
    ...((S && S.alerts && S.alerts.length)
      ? S.alerts.slice(0, 10).map((a) => `  - [${hms(a.t)}] ${['정보', '감속', '정지'][a.level] || a.level}: ${a.message}${a.distance > 0 ? ` (${a.distance.toFixed(1)} m)` : ''}`)
      : ['  - 최근 경보 없음']),
    ...((S && S.reports && S.reports.length)
      ? ['', '## 4. 자동 사건 보고서', ...S.reports.slice(-3).map((r) => `### 사건 #${r.incident_id ?? ''} (${r.time || ''})\n${r.report}`)]
      : []),
  ];
  return lines.filter((l) => l !== '').join('\n');
}

// ------------------------------------------------------------ 지도
function loadMap() {
  mapV = S.map.v;
  const img = new Image();
  img.onload = () => { mapImg = img; $('map-empty').style.display = 'none'; };
  img.onerror = () => { mapV = null; };            // 다음 상태에서 다시 시도
  img.src = '/map.png?v=' + mapV;
}

function drawMap(ts) {
  const cv = $('map');
  const r = cv.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const W = Math.round(r.width * dpr), H = Math.round(r.height * dpr);
  if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
  const g = cv.getContext('2d');
  g.setTransform(1, 0, 0, 1, 0, 0);
  g.clearRect(0, 0, W, H);
  if (!S || !mapImg || !S.map || W < 40 || H < 40) return;
  const m = S.map;
  const pad = 16 * dpr;
  // 세로로 긴 지도를 가로 화면에 그리면 → 90° 돌려서 패널을 채운다
  const rot = m.h > m.w * 1.15 && W > H;
  const vw = rot ? m.h : m.w, vh = rot ? m.w : m.h;
  const sc = Math.min((W - 2 * pad) / vw, (H - 2 * pad) / vh);
  const ox = (W - vw * sc) / 2, oy = (H - vh * sc) / 2;
  const k = sc / m.res;                                            // 1 m 의 화면 길이
  const P = (x, y) => {
    const col = (x - m.ox) / m.res, row = m.h - (y - m.oy) / m.res;   // 지도 화소
    return rot ? [ox + row * sc, oy + (m.w - col) * sc] : [ox + col * sc, oy + row * sc];
  };
  const YAW = rot ? Math.PI / 2 : 0;                               // 화면에서의 방향 보정
  const box = (b) => {
    const [a1, b1] = P(b.x_min, b.y_max), [a2, b2] = P(b.x_max, b.y_min);
    return [Math.min(a1, a2), Math.min(b1, b2), Math.abs(a2 - a1), Math.abs(b2 - b1)];
  };
  const px = (v) => v * dpr;

  g.imageSmoothingEnabled = true;
  if (rot) {
    g.save(); g.translate(ox, oy + m.w * sc); g.rotate(-Math.PI / 2);
    g.drawImage(mapImg, 0, 0, m.w * sc, m.h * sc); g.restore();
  } else g.drawImage(mapImg, ox, oy, m.w * sc, m.h * sc);

  // 아차사고(Near-miss) 히트맵
  if (heatOn && S.hotspots && S.hotspots.length) {
    S.hotspots.forEach(([hx, hy, lv]) => {
      const [u, v] = P(hx, hy);
      const rad = px(lv >= 2 ? 22 : 15);
      const grd = g.createRadialGradient(u, v, 0, u, v, rad);
      if (lv >= 2) {
        grd.addColorStop(0, 'rgba(239,68,68,.42)');
        grd.addColorStop(1, 'rgba(239,68,68,0)');
      } else {
        grd.addColorStop(0, 'rgba(250,204,21,.28)');
        grd.addColorStop(1, 'rgba(250,204,21,0)');
      }
      g.fillStyle = grd;
      g.beginPath(); g.arc(u, v, rad, 0, Math.PI * 2); g.fill();
    });
  }

  // 1 m 격자 (5 m마다 진하게)
  g.lineWidth = 1;
  const X0 = m.ox, X1 = m.ox + m.w * m.res, Y0 = m.oy, Y1 = m.oy + m.h * m.res;
  const gl = (a, b, major) => {
    g.strokeStyle = major ? 'rgba(148,170,210,.13)' : 'rgba(148,170,210,.05)';
    g.beginPath(); g.moveTo(...a); g.lineTo(...b); g.stroke();
  };
  for (let x = Math.ceil(X0); x <= X1; x++) gl(P(x, Y0), P(x, Y1), x % 5 === 0);
  for (let y = Math.ceil(Y0); y <= Y1; y++) gl(P(X0, y), P(X1, y), y % 5 === 0);

  if (layout) {
    // 보행로·횡단보도
    for (const [name, w] of Object.entries(layout.walkways || {})) {
      const [x1, y1, bw, bh] = box(w), x2 = x1 + bw, y2 = y1 + bh;
      if (name === 'crosswalk') {
        g.save(); g.beginPath(); g.rect(x1, y1, x2 - x1, y2 - y1); g.clip();
        g.fillStyle = 'rgba(234,179,8,.10)'; g.fillRect(x1, y1, x2 - x1, y2 - y1);
        g.strokeStyle = 'rgba(234,179,8,.35)'; g.lineWidth = px(4);
        const horiz = (x2 - x1) > (y2 - y1);
        for (let d = 0; d < Math.max(x2 - x1, y2 - y1); d += px(10)) {
          g.beginPath();
          if (horiz) { g.moveTo(x1 + d, y1); g.lineTo(x1 + d, y2); } else { g.moveTo(x1, y1 + d); g.lineTo(x2, y1 + d); }
          g.stroke();
        }
        g.restore();
      } else {
        g.fillStyle = 'rgba(234,179,8,.07)'; g.fillRect(x1, y1, x2 - x1, y2 - y1);
        g.setLineDash([px(6), px(4)]); g.strokeStyle = 'rgba(234,179,8,.35)'; g.lineWidth = px(1);
        g.strokeRect(x1, y1, x2 - x1, y2 - y1); g.setLineDash([]);
      }
    }
    // 랜드마크
    for (const [name, b] of Object.entries(layout.landmarks || {})) {
      const [x1, y1, bw, bh] = box(b), x2 = x1 + bw, y2 = y1 + bh;
      g.fillStyle = 'rgba(148,170,210,.06)'; g.fillRect(x1, y1, x2 - x1, y2 - y1);
      g.strokeStyle = 'rgba(148,170,210,.3)'; g.lineWidth = px(1); g.strokeRect(x1, y1, x2 - x1, y2 - y1);
      label(g, [(x1 + x2) / 2, y1 - px(9)], LANDMARK_KO[name] || name, px(10), 'rgba(140,155,180,.85)');
    }
    // 분류 셀 장비 (라이다 지도에선 점으로만 보임)
    if (layout.cell) {
      const cv_ = layout.cell.conveyor, rj = layout.cell.reject, arm = layout.cell.arm;
      rect(g, P, cv_.x, cv_.y, 0, cv_.sx, cv_.sy, 'rgba(148,170,210,.16)', 'rgba(148,170,210,.55)', null, dpr);
      rect(g, P, rj.x, rj.y, 0, rj.sx, rj.sy, 'rgba(244,63,94,.18)', 'rgba(244,63,94,.6)', null, dpr);
      const [ax, ay] = P(arm.x, arm.y);
      g.fillStyle = 'rgba(234,240,250,.85)'; g.beginPath(); g.arc(ax, ay, Math.max(px(4), arm.r * k), 0, Math.PI * 2); g.fill();
      g.setLineDash([px(3), px(4)]); g.strokeStyle = 'rgba(234,240,250,.18)'; g.lineWidth = px(1);
      g.beginPath(); g.arc(ax, ay, 1.3 * k, 0, Math.PI * 2); g.stroke(); g.setLineDash([]);
      label(g, P(cv_.x, cv_.y + cv_.sy / 2 + 0.35), '컨베이어', px(10), 'rgba(234,240,250,.7)');
      label(g, P(arm.x - 1.0, arm.y + 1.1), '분류 셀', px(11), 'rgba(234,240,250,.8)', true);
    }
    // 출고장 칸
    const busy = S.inventory ? 4 - S.inventory.outbound_free : 0;
    layout.outbound.forEach((s, i) => {
      rect(g, P, s.x, s.y, s.yaw, 0.6, 0.4, i < busy ? 'rgba(234,240,250,.08)' : null, 'rgba(234,240,250,.45)', [px(4), px(3)], dpr);
      label(g, P(s.x, s.y), `O${i + 1}`, px(10), 'rgba(234,240,250,.6)');
    });
    const ob = layout.outbound;
    if (ob.length) {
      const cx = ob.reduce((a, s) => a + s.x, 0) / ob.length, my = Math.max(...ob.map((s) => s.y));
      label(g, P(cx, my + 0.6), '출고장', px(11), 'rgba(234,240,250,.75)', true);
    }
    const sb = layout.standby;
    const [sx, sy] = P(sb.x, sb.y);
    g.setLineDash([px(3), px(3)]); g.strokeStyle = 'rgba(234,240,250,.45)'; g.lineWidth = px(1.2);
    g.beginPath(); g.arc(sx, sy, 0.45 * k, 0, Math.PI * 2); g.stroke(); g.setLineDash([]);
    label(g, [sx, sy - 0.45 * k - px(9)], '대기점', px(10), 'rgba(234,240,250,.6)');
    // 팔레트
    COLORS.forEach((c, i) => {
      const p = layout.pallets[c];
      if (!p) return;
      const present = !S.inventory || S.inventory.pallet_present[i];
      g.save();
      if (present) { g.shadowColor = HEX[c]; g.shadowBlur = px(10); }
      rect(g, P, p.x, p.y, p.yaw, 0.6, 0.4, present ? HEX[c] : null, HEX[c], present ? null : [px(3), px(3)], dpr);
      g.restore();
      if (S.interlock && S.interlock.blocked[i]) hatch(g, P, p.x, p.y, p.yaw, 0.6, 0.4, dpr);
      if (S.inventory && present) label(g, P(p.x, p.y), String(S.inventory.counts[i]), px(11), '#0B1220', true);
    });
  }

  // 지나온 길 (오래될수록 흐리게)
  for (let i = 1; i < trail.length; i++) {
    const a = P(...trail[i - 1]), b = P(...trail[i]);
    g.strokeStyle = `rgba(255,138,31,${0.08 + 0.35 * i / trail.length})`; g.lineWidth = px(2);
    g.beginPath(); g.moveTo(...a); g.lineTo(...b); g.stroke();
  }
  // 계획 경로: 흐르는 점선 + 목적지 표시
  const path = (S.path || []).map(([x, y]) => P(x, y));
  if (path.length > 1) {
    g.save();
    g.shadowColor = '#38BDF8'; g.shadowBlur = px(6);
    g.setLineDash([px(8), px(6)]); g.lineDashOffset = -(ts / 40) % 1000;
    g.strokeStyle = '#38BDF8'; g.lineWidth = px(2.5); g.lineJoin = 'round'; g.lineCap = 'round';
    g.beginPath(); path.forEach(([u, v], i) => (i ? g.lineTo(u, v) : g.moveTo(u, v))); g.stroke();
    g.restore();
    const [gx, gy] = path[path.length - 1];
    const pr = px(5) + px(3) * (0.5 + 0.5 * Math.sin(ts / 250));
    g.strokeStyle = '#38BDF8'; g.lineWidth = px(2);
    g.beginPath(); g.arc(gx, gy, pr, 0, Math.PI * 2); g.stroke();
    g.fillStyle = '#38BDF8'; g.beginPath(); g.arc(gx, gy, px(2.5), 0, Math.PI * 2); g.fill();
  }
  // 라이다: 첫 값 = 라이다 자리, 나머지 = 맞은 점 (선이 없는 방향은 자기 몸에 가린 곳)
  if (S.scan && S.scan.length > 1) {
    const [u0, v0] = P(S.scan[0][0], S.scan[0][1]);
    const hits = S.scan.slice(1).map(([x, y]) => P(x, y));
    g.strokeStyle = 'rgba(74,222,128,.10)'; g.lineWidth = px(1);
    g.beginPath(); for (const [u, v] of hits) { g.moveTo(u0, v0); g.lineTo(u, v); } g.stroke();
    g.fillStyle = '#4ADE80';
    for (const [u, v] of hits) g.fillRect(u - px(1.25), v - px(1.25), px(2.5), px(2.5));
  }
  // 사람 (맥동 고리)
  for (const [x, y, yaw] of S.people || []) {
    const [u, v] = P(x, y);
    const t = (ts / 1200) % 1;
    g.strokeStyle = `rgba(244,114,182,${0.6 * (1 - t)})`; g.lineWidth = px(2);
    g.beginPath(); g.arc(u, v, px(6) + t * 0.9 * k, 0, Math.PI * 2); g.stroke();
    g.fillStyle = '#F472B6';
    g.beginPath(); g.arc(u, v, Math.max(px(5), 0.22 * k), 0, Math.PI * 2); g.fill();
    g.strokeStyle = '#F472B6'; g.lineWidth = px(2);
    g.beginPath(); g.moveTo(u, v); g.lineTo(u + Math.cos(yaw + YAW) * 0.5 * k, v - Math.sin(yaw + YAW) * 0.5 * k); g.stroke();
  }
  // 지게차: 차체 −0.5 ~ +0.5, 포크 +0.5 ~ +1.1
  if (S.robot) {
    const [x, y, yaw] = S.robot;
    const [u, v] = P(x, y);
    const stop = S.e_stop || (S.fetch && S.fetch.stage === 'PAUSED_SAFETY');
    const body = stop ? '#F43F5E' : '#FF8A1F';
    g.save();
    g.translate(u, v); g.rotate(-(yaw + YAW));
    g.shadowColor = body; g.shadowBlur = px(16);
    g.fillStyle = body;
    roundRect(g, -0.5 * k, -0.3 * k, 1.0 * k, 0.6 * k, 0.1 * k); g.fill();
    g.shadowBlur = 0;
    g.fillStyle = 'rgba(11,18,32,.55)';
    roundRect(g, -0.32 * k, -0.2 * k, 0.4 * k, 0.4 * k, 0.06 * k); g.fill();   // 운전석
    g.fillStyle = '#1B1206';
    g.fillRect(0.38 * k, -0.27 * k, 0.1 * k, 0.54 * k);                          // 마스트
    const f = S.fetch;
    if (f && CARRY.has(f.stage) && HEX[f.color]) {                               // 들고 있는 팔레트
      g.fillStyle = HEX[f.color]; g.strokeStyle = 'rgba(255,255,255,.7)'; g.lineWidth = px(1);
      g.fillRect(0.5 * k, -0.2 * k, 0.6 * k, 0.4 * k); g.strokeRect(0.5 * k, -0.2 * k, 0.6 * k, 0.4 * k);
    } else {
      g.fillStyle = '#FFD7A8';
      g.fillRect(0.5 * k, -0.15 * k, 0.6 * k, 0.06 * k);
      g.fillRect(0.5 * k, 0.09 * k, 0.6 * k, 0.06 * k);
    }
    g.restore();
  }
  // 축척 막대
  const sbk = k * 2, bx = W - pad - sbk, by = H - pad;
  g.strokeStyle = 'rgba(234,240,250,.6)'; g.lineWidth = px(2);
  g.beginPath(); g.moveTo(bx, by - px(4)); g.lineTo(bx, by); g.lineTo(bx + sbk, by); g.lineTo(bx + sbk, by - px(4)); g.stroke();
  label(g, [bx + sbk / 2, by - px(10)], '2 m', px(10), 'rgba(234,240,250,.7)');
}

function rect(g, P, x, y, yaw, L, Wd, fill, stroke, dash, dpr = 1) {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  const pts = [[L / 2, Wd / 2], [-L / 2, Wd / 2], [-L / 2, -Wd / 2], [L / 2, -Wd / 2]]
    .map(([a, b]) => P(x + a * c - b * s, y + a * s + b * c));
  g.beginPath(); pts.forEach(([u, v], i) => (i ? g.lineTo(u, v) : g.moveTo(u, v))); g.closePath();
  if (fill) { g.fillStyle = fill; g.fill(); }
  if (stroke) { g.setLineDash(dash || []); g.strokeStyle = stroke; g.lineWidth = 1.5 * dpr; g.stroke(); g.setLineDash([]); }
}

function hatch(g, P, x, y, yaw, L, Wd, dpr) {
  g.save();
  rect(g, P, x, y, yaw, L + 0.14, Wd + 0.14, null, '#F43F5E', null, dpr);
  g.clip();
  g.strokeStyle = 'rgba(244,63,94,.85)'; g.lineWidth = 2 * dpr;
  const [cx, cy] = P(x, y);
  for (let d = -80; d <= 80; d += 7) { g.beginPath(); g.moveTo(cx + d * dpr - 50, cy + 50); g.lineTo(cx + d * dpr + 50, cy - 50); g.stroke(); }
  g.restore();
}

function label(g, [u, v], text, size, color, bold) {
  g.font = `${bold ? 700 : 500} ${size}px ${FONT}`;
  g.fillStyle = color; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText(text, u, v);
}

function roundRect(g, x, y, w, h, r) {
  g.beginPath();
  g.moveTo(x + r, y); g.arcTo(x + w, y, x + w, y + h, r); g.arcTo(x + w, y + h, x, y + h, r);
  g.arcTo(x, y + h, x, y, r); g.arcTo(x, y, x + w, y, r); g.closePath();
}

function frame(ts) {
  try {
    if (!document.hidden) { if (view === 'map') drawMap(ts); else if (cellMode() === 'draw') drawCell(ts); }
  } catch (e) {                                    // 한 번 실패해도 다음 그림은 계속 그림
    if (!frame.warned) { console.error('지도 그리기 실패', e); frame.warned = true; }
  }
  requestAnimationFrame(frame);
}

// ------------------------------------------------------------ 카메라 (MJPEG 즉시 스트리밍)
const BLANK_IMG = 'data:image/gif;base64,R0lGODlhAQABAIAAAAAAAP///yH5BAEAAAAALAAAAAABAAEAAAIBRAA7';
const camStream = {};
function setStream(imgId, emptyId, key, active) {
  const el = $(imgId);
  const want = active && !document.hidden ? key : null;
  if (camStream[imgId] === want && (!want || el.naturalWidth > 0)) return;
  camStream[imgId] = want;
  if (!want) { el.src = BLANK_IMG; return; }
  el.onload = () => { if (emptyId) $(emptyId).style.display = 'none'; };
  el.onerror = () => { if (emptyId) $(emptyId).style.display = 'grid'; camStream[imgId] = null; };
  el.src = `/cam/${want}.mjpg?t=${Date.now()}`;
}
// 공장 지도: 전체 천장 CCTV 실영상이 기본, '관제 도면'을 고르거나 영상이 없으면 도면으로
let mapPick = 'cam', mapCamOk = false;
const mapMode = () => (mapPick === 'cam' && mapCamOk ? 'cam' : 'map');
// 분류 셀: 천장 카메라 실영상이 기본, '도식'을 고르거나 카메라가 안 오면 그림으로
let cellPick = 'cam', cellCamOk = false;
const cellMode = () => (cellPick === 'cam' && cellCamOk ? 'cam' : 'draw');
function showCellMode() {
  const m = cellMode();
  $('sv-cell').hidden = m !== 'cam';
  $('cell').hidden = m !== 'draw';
  $('sv-cell-label').textContent = m === 'cam' ? 'CELL · 천장 카메라 (5 m)'
    : (cellPick === 'cam' ? '위에서 본 분류 셀 · 도식 (천장 카메라 영상 없음)' : '위에서 본 분류 셀 · 도식');
  syncCams();
}
function syncCams() {
  const cams = (S && S.cams) || {};
  const ok = (k) => cams[k] != null && cams[k] < 5;
  mapCamOk = ok('factory');
  const mm = mapMode();
  $('map-cam').hidden = mm !== 'cam';
  $('map').hidden = mm !== 'map';
  if (mm === 'cam') $('map-empty').style.display = 'none';
  cellCamOk = ok('cell');
  const m = cellMode();
  $('sv-cell').hidden = m !== 'cam';
  $('cell').hidden = m !== 'draw';
  $('sv-cell-label').textContent = m === 'cam' ? 'CELL · 천장 카메라 (5 m)'
    : (cellPick === 'cam' ? '위에서 본 분류 셀 · 도식 (천장 카메라 영상 없음)' : '위에서 본 분류 셀 · 도식');
  $('cam-empty').style.display = ok(cam) ? 'none' : 'grid';
  $('sv-cam-empty').style.display = ok('vision') ? 'none' : 'grid';
  setStream('map-cam', null, 'factory', view === 'map' && mm === 'cam');
  setStream('cam', 'cam-empty', cam, ok(cam));
  setStream('sv-cam', 'sv-cam-empty', 'vision', view === 'sort' && ok('vision'));
  setStream('sv-cell', null, 'cell', view === 'sort' && m === 'cam');
}
document.querySelectorAll('#map-mode button').forEach((b) => b.onclick = () => {
  document.querySelectorAll('#map-mode button').forEach((u) => u.classList.toggle('on', u === b));
  mapPick = b.dataset.mode;
  syncCams();
});
document.querySelectorAll('#sv-mode button').forEach((b) => b.onclick = () => {
  document.querySelectorAll('#sv-mode button').forEach((u) => u.classList.toggle('on', u === b));
  cellPick = b.dataset.mode;
  showCellMode();
});
document.addEventListener('visibilitychange', syncCams);
function camLoop() {
  syncCams();
  setInterval(syncCams, 1000);
}
const CAM_LABEL = { pose: 'FRONT · 자세추정', vision: 'SORT · 색 분류 비전' };
document.querySelectorAll('#cam-tabs button').forEach((t) => t.onclick = () => {
  document.querySelectorAll('#cam-tabs button').forEach((u) => u.classList.toggle('on', u === t));
  cam = t.dataset.cam;
  $('cam-label').textContent = CAM_LABEL[cam];
  syncCams();
});

// ------------------------------------------------------------ 분류 셀 탭
document.querySelectorAll('#view-tabs button').forEach((t) => t.onclick = () => {
  document.querySelectorAll('#view-tabs button').forEach((u) => u.classList.toggle('on', u === t));
  view = t.dataset.view;
  $('view-map').hidden = view !== 'map';
  $('view-sort').hidden = view !== 'sort';
  $('legend-map').style.visibility = view === 'map' ? 'visible' : 'hidden';
  if (S && view === 'sort') renderSortStats(S.inventory);
  syncCams();
});

function renderSortStats(inv) {
  const c = S.carton && typeof S.carton === 'object' && S.carton.color ? S.carton : null;
  const w = S.weights && S.weights.pallets ? Object.values(S.weights.pallets).reduce((a, p) => a + (Number(p.total_kg) || 0), 0) : null;
  const st = inv ? inv.sort_state : null;
  const items = [
    ['분류 상태', st ? (SORT_KO[st] || st) : '—'],
    ['진행', inv ? `${inv.processed} / ${inv.target}` : '—'],
    ['컨베이어 정지', inv ? `${inv.conveyor_stops}회` : '—'],
    ['미분류(불량함)', inv ? `${inv.unsorted}개` : '—'],
    ['현재 상자', c ? `${KO[c.color] || c.color}${c.mass_kg != null ? ' ' + Number(c.mass_kg).toFixed(1) + 'kg' : ''}${c.track_id != null ? ' #' + c.track_id : ''}` : '—'],
    ['팔레트 총무게', w != null ? `${w.toFixed(1)} kg` : '—'],
  ];
  $('sv-stats').innerHTML = items.map(([k, v]) => `<div class="sv-stat"><span>${k}</span><b>${esc(v)}</b></div>`).join('');
}

// 분류 셀을 위에서 본 그림: 상자는 왼쪽(투입) → 오른쪽(불량함)으로 흐름, 위쪽이 컨베이어
function drawCell(ts) {
  const cv = $('cell');
  const r = cv.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const W = Math.round(r.width * dpr), H = Math.round(r.height * dpr);
  if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
  const g = cv.getContext('2d');
  g.setTransform(1, 0, 0, 1, 0, 0);
  g.clearRect(0, 0, W, H);
  if (!S || !layout || !layout.cell || W < 40 || H < 40) return;
  const px = (v) => v * dpr;
  const Y0 = -2.3, Y1 = 2.9, X0 = -1.15, X1 = 1.5;               // 보이는 범위 [m]
  const k = Math.min((W - px(40)) / (Y1 - Y0), (H - px(50)) / (X1 - X0));
  const ox = (W - (Y1 - Y0) * k) / 2, oy = (H - (X1 - X0) * k) / 2 + px(14);
  const P = (x, y) => [ox + (Y1 - y) * k, oy + (X1 - x) * k];
  const inv = S.inventory, run = inv && inv.sort_state === 'RUNNING';
  const { conveyor: cvy, reject: rj, arm } = layout.cell;

  // 바닥 격자 0.5 m
  g.lineWidth = 1;
  for (let y = Math.ceil(Y0 * 2) / 2; y <= Y1; y += 0.5) {
    g.strokeStyle = 'rgba(148,170,210,.06)'; g.beginPath(); g.moveTo(...P(X0, y)); g.lineTo(...P(X1, y)); g.stroke();
  }
  for (let x = Math.ceil(X0 * 2) / 2; x <= X1; x += 0.5) {
    g.strokeStyle = 'rgba(148,170,210,.06)'; g.beginPath(); g.moveTo(...P(x, Y0)); g.lineTo(...P(x, Y1)); g.stroke();
  }
  // 컨베이어 + 움직이는 줄무늬
  const [bx1, by1] = P(cvy.x + cvy.sx / 2, cvy.y + cvy.sy / 2), [bx2, by2] = P(cvy.x - cvy.sx / 2, cvy.y - cvy.sy / 2);
  g.fillStyle = '#1A2436'; g.fillRect(bx1, by1, bx2 - bx1, by2 - by1);
  g.save(); g.beginPath(); g.rect(bx1, by1, bx2 - bx1, by2 - by1); g.clip();
  const step = 0.2 * k, off = run ? ((ts / 1000) * 0.1 * k) % step : 0;     // 벨트 0.1 m/s
  g.strokeStyle = 'rgba(148,170,210,.18)'; g.lineWidth = px(2);
  for (let u = bx1 - step + off; u < bx2; u += step) { g.beginPath(); g.moveTo(u, by1); g.lineTo(u, by2); g.stroke(); }
  // 카메라 구역(y +0.35 ~ +1.45)과 추적 구간(y +0.35 ~ −0.35)
  const zone = (ya, yb, fill, stroke, text) => {
    const [u1] = P(0, ya), [u2] = P(0, yb);
    g.fillStyle = fill; g.fillRect(u1, by1, u2 - u1, by2 - by1);
    g.setLineDash([px(4), px(3)]); g.strokeStyle = stroke; g.lineWidth = px(1.2); g.strokeRect(u1, by1, u2 - u1, by2 - by1); g.setLineDash([]);
    return [(u1 + u2) / 2, text];
  };
  const camZ = zone(1.45, 0.35, 'rgba(56,189,248,.08)', 'rgba(56,189,248,.6)', '카메라');
  const trkZ = zone(0.35, -0.35, run ? 'rgba(255,138,31,.16)' : 'rgba(255,138,31,.07)', 'rgba(255,138,31,.7)', '추적 구간');
  g.restore();
  g.strokeStyle = 'rgba(148,170,210,.5)'; g.lineWidth = px(1.5); g.strokeRect(bx1, by1, bx2 - bx1, by2 - by1);
  label(g, [camZ[0], by1 - px(10)], camZ[1], px(11), '#7DD3FC', true);
  label(g, [trkZ[0], by1 - px(10)], trkZ[1], px(11), '#FFB347', true);
  const [fx] = P(0, layout.cell.feed_y);
  label(g, [fx + px(22), (by1 + by2) / 2], '투입', px(11), 'rgba(234,240,250,.75)', true);
  // 흐름 화살표
  g.strokeStyle = 'rgba(234,240,250,.5)'; g.lineWidth = px(2);
  const ay_ = by1 - px(30), [axs] = P(0, 2.4), [axe] = P(0, 1.7);
  g.beginPath(); g.moveTo(axs, ay_); g.lineTo(axe, ay_); g.lineTo(axe - px(7), ay_ - px(5)); g.moveTo(axe, ay_); g.lineTo(axe - px(7), ay_ + px(5)); g.stroke();
  label(g, [axe + px(70), ay_], '상자 흐름 0.1 m/s', px(10), 'rgba(140,155,180,.9)');
  // 불량함
  rect(g, P, rj.x, rj.y, 0, rj.sx, rj.sy, 'rgba(244,63,94,.22)', 'rgba(244,63,94,.8)', null, dpr);
  label(g, P(rj.x - 0.4, rj.y), `불량함 ${inv ? inv.unsorted : 0}`, px(11), '#FDA4AF', true);
  // 로봇팔: 받침대 + 작업 반경 1.3 m
  const [ax, ay] = P(arm.x, arm.y);
  g.setLineDash([px(3), px(5)]); g.strokeStyle = 'rgba(234,240,250,.16)'; g.lineWidth = px(1);
  g.beginPath(); g.arc(ax, ay, 1.3 * k, 0, Math.PI * 2); g.stroke(); g.setLineDash([]);
  g.save(); g.shadowColor = run ? '#FF8A1F' : 'transparent'; g.shadowBlur = px(14);
  g.fillStyle = '#EAF0FA'; g.beginPath(); g.arc(ax, ay, arm.r * k, 0, Math.PI * 2); g.fill(); g.restore();
  g.fillStyle = '#0B1220'; g.beginPath(); g.arc(ax, ay, arm.r * k * 0.45, 0, Math.PI * 2); g.fill();
  label(g, P(arm.x + 0.42, arm.y), 'UR10e', px(11), 'rgba(234,240,250,.85)', true);
  // 팔레트: 1단 4칸 × 2단. 칸이 차면 색, 2단까지 차면 가운데 흰 점
  COLORS.forEach((c, i) => {
    const p = layout.pallets[c];
    if (!p) return;
    const n = inv ? inv.counts[i] : 0, present = !inv || inv.pallet_present[i];
    const blocked = S.interlock && S.interlock.blocked[i], reserved = inv && inv.reserved[i];
    rect(g, P, p.x, p.y, p.yaw, 0.6, 0.4, present ? 'rgba(255,255,255,.04)' : null, HEX[c], present ? null : [px(3), px(3)], dpr);
    const cs = Math.cos(p.yaw), sn = Math.sin(p.yaw);
    for (let col = 0; col < 4; col++) {
      const along = (col - 1.5) * 0.155;
      const cx = p.x + cs * along, cy = p.y + sn * along;
      const filled = n > col, double = n > col + 4;
      rect(g, P, cx, cy, p.yaw + Math.PI / 2, 0.2, 0.13, filled ? HEX[c] : 'rgba(255,255,255,.05)', filled ? null : 'rgba(255,255,255,.12)', null, dpr);
      if (double) { const [u, v] = P(cx, cy); g.fillStyle = '#fff'; g.beginPath(); g.arc(u, v, px(3), 0, Math.PI * 2); g.fill(); }
    }
    if (blocked) hatch(g, P, p.x, p.y, p.yaw, 0.6, 0.4, dpr);
    const kg = S.weights && S.weights.pallets && S.weights.pallets[c] ? Number(S.weights.pallets[c].total_kg || 0) : null;
    // 이름표: 파랑·노랑은 바깥 옆, 빨강·초록은 같은 줄 바깥쪽 (서로 안 겹치게)
    const side = p.y >= 0 ? 1 : -1;
    const [lx, ly] = p.x < -0.3 ? [p.x, p.y + side * 0.95] : [p.x, p.y + side * 0.75];
    label(g, P(lx, ly), `${KO[c]} ${n}/8${kg != null ? ` · ${kg.toFixed(1)}kg` : ''}${reserved ? ' · 반출' : ''}${blocked ? ' · 팔 금지' : ''}`, px(11), HEX[c], true);
  });
  // 근처에 온 지게차
  if (S.robot) {
    const [x, y, yaw] = S.robot;
    if (x > X0 - 1.2 && x < X1 + 1.2 && y > Y0 - 1.2 && y < Y1 + 1.2) {
      const corners = [[-0.5, -0.3], [1.1, -0.3], [1.1, 0.3], [-0.5, 0.3]].map(([a, b]) => P(x + a * Math.cos(yaw) - b * Math.sin(yaw), y + a * Math.sin(yaw) + b * Math.cos(yaw)));
      g.fillStyle = 'rgba(255,138,31,.85)'; g.beginPath(); corners.forEach(([u, v], j) => (j ? g.lineTo(u, v) : g.moveTo(u, v))); g.closePath(); g.fill();
    }
  }
}

// ------------------------------------------------------------ 채팅
function addMsg(who, html) {
  const d = document.createElement('div');
  d.className = 'msg ' + who;
  d.innerHTML = html;
  $('chat').appendChild(d);
  $('chat').scrollTop = 1e9;
  return d;
}

let copilotFlow = null;
let lastProactiveAlertT = 0;

function tickCopilotFlow() {
  if (!S) return;
  // 1) 복합 작업(분류 → 자동 출고) 감시
  if (copilotFlow && S.inventory) {
    const inv = S.inventory;
    if (inv.sort_state === 'PAUSED' && !inv.reserved.some(Boolean)) {
      copilotFlow = null;
      addMsg('bot', '분류가 고장으로 멈춰 자동 반출을 취소했습니다.');
    } else if (inv.processed >= copilotFlow.targetDone && inv.sort_state !== 'RUNNING') {     // 지난 분류의 DONE을 이번 것으로 착각하지 않게 개수로 봄
      let best = 'BLUE', bestN = inv.counts[0] || 0;
      COLORS.forEach((c, i) => { if ((inv.counts[i] || 0) > bestN) { best = c; bestN = inv.counts[i]; } });
      copilotFlow = null;
      if (bestN > 0) {
        addMsg('bot', `<b>[코파일럿 2단계 실행]</b> 분류 완료! 최다 적재 <b>${KO[best]} 팔레트(${bestN}개)</b> 자동 반출을 시작합니다.`);
        setViewTab('map');
        api('fetch', { color: best });
      }
    }
  }
  // 2) 쓰러짐·셀 침입 정지 경보가 오면 먼저 띄우는 카드
  const al = (S.alerts || []).find((a) => a.level >= 2 && ['PERSON_FALLEN', 'CELL_INTRUSION'].includes(a.type));
  if (al && al.t > lastProactiveAlertT + 30 && S.now - al.t < 30) {     // 같은 상황에서 카드가 쏟아지지 않게 30초에 하나
    lastProactiveAlertT = al.t;
    let title = '', desc = '';
    if (al.type === 'PERSON_FALLEN') {
      title = '🚨 [AI 긴급 대응] 쓰러진 작업자 감지';
      desc = '지게차 즉시 정지 완료. 현장 스냅샷을 확인하고 필요 시 비상정지를 유지하세요.';
    } else if (al.type === 'CELL_INTRUSION') {
      title = '⚠️ [AI 셀 보호] UR10e 구역 작업자 침입';
      desc = '벨트 정지를 요청했습니다. 움직이던 로봇팔은 동작을 마칠 수 있으니 작업자 이탈을 확인한 뒤 재개하세요.';
    }
    let html = `<b>${title}</b><br>${esc(desc)}<div class="approve">`;
    if (al.snap) html += `<button class="btn primary sm" data-snap="${esc(al.snap)}">현장 사진 보기</button>`;
    if (al.type === 'PERSON_FALLEN') html += `<button class="btn ghost sm" data-estop="1">비상정지 유지</button>`;
    html += `</div>`;
    const card = addMsg('bot', html);
    const sb = card.querySelector('[data-snap]');
    if (sb) sb.onclick = () => {
      $('snap-title').textContent = title;
      $('snap-sub').textContent = `${hms(al.t)} · ${al.message || ''}`;
      $('snap-img').src = `/snap/${sb.dataset.snap}.jpg`;
      $('snap-modal').hidden = false;
    };
    const eb = card.querySelector('[data-estop]');
    if (eb) eb.onclick = () => run(eb, 'estop', { on: true });
  }
}

async function ask(q) {
  addMsg('me', esc(q));
  const wait = addMsg('bot', '<span class="typing"><i></i><i></i><i></i></span>');
  const r = await api('ask', { question: q });
  if (!r.ok && !r.answer) { wait.innerHTML = esc(r.message || r.error || '실패'); return; }
  let html = esc(r.answer || r.error).replace(/\n/g, '<br>');
  const bLabel = r.backend === 'claude' ? 'Claude' : (r.backend === 'copilot' ? '코파일럿(규칙)' : '규칙 기반');
  html += `<span class="meta">${bLabel} · ${r.latency != null ? Number(r.latency).toFixed(1) : '-'}s${r.tools && r.tools.length ? ' · ' + esc(r.tools.join(', ')) : ''}</span>`;
  const prop = r.proposed || '';
  const mFetch = /^FETCH:(\w+)$/.exec(prop);
  const mSort = /^SORT:(\d+)$/.exec(prop);
  const mFlow = /^WORKFLOW:SORT_FETCH:(\d+)$/.exec(prop);
  if (mFetch) {
    html += `<div class="approve"><button class="btn primary sm" data-ok="${mFetch[1]}">${KO[mFetch[1]] || mFetch[1]} 반출 승인</button><button class="btn ghost sm" data-no>거절</button></div>`;
  } else if (mSort) {
    html += `<div class="approve"><button class="btn primary sm" data-sort="${mSort[1]}">상자 ${mSort[1]}개 분류 시작</button><button class="btn ghost sm" data-no>취소</button></div>`;
  } else if (mFlow) {
    html += `<div class="approve"><button class="btn primary sm" data-flow="${mFlow[1]}">복합 작업 승인 (${mFlow[1]}개 분류→자동 출고)</button><button class="btn ghost sm" data-no>취소</button></div>`;
  } else if (prop === 'VIEW:HEATMAP') {
    html += `<div class="approve"><button class="btn primary sm" data-heat="1">아차사고 히트맵 보기</button></div>`;
  } else if (prop === 'OPEN:BRIEFING') {
    html += `<div class="approve"><button class="btn primary sm" data-brief="1">운영 브리핑 카드 열기</button></div>`;
  }
  wait.innerHTML = html;
  $('chat').scrollTop = 1e9;
  const no = wait.querySelector('[data-no]');
  if (no) no.onclick = () => { wait.querySelector('.approve').textContent = '취소함'; };
  const ok = wait.querySelector('[data-ok]');
  if (ok) ok.onclick = async () => { const res = await run(ok, 'fetch', { color: ok.dataset.ok }); wait.querySelector('.approve').textContent = res.ok ? '승인함 ✓' : '반출 실패'; };
  const so = wait.querySelector('[data-sort]');
  if (so) so.onclick = async () => { setViewTab('sort'); const res = await run(so, 'sort', { count: Number(so.dataset.sort) }); wait.querySelector('.approve').textContent = res.ok ? '분류 시작 ✓' : '시작 실패'; };
  const fl = wait.querySelector('[data-flow]');
  if (fl) fl.onclick = async () => {
    const n = Number(fl.dataset.flow);
    setViewTab('sort');
    const res = await run(fl, 'sort', { count: n });
    if (res.ok) {
      copilotFlow = { targetDone: ((S && S.inventory && S.inventory.processed) || 0) + n };
      wait.querySelector('.approve').textContent = '복합 작업 실행 중 (1단계 분류) ✓';
    } else {
      wait.querySelector('.approve').textContent = '시작 실패';
    }
  };
  const hb = wait.querySelector('[data-heat]');
  if (hb) hb.onclick = () => { setViewTab('map'); document.querySelector('#map-mode button[data-mode="map"]').click(); heatOn = true; $('heat-btn').textContent = '히트맵 ON'; };
  const bb = wait.querySelector('[data-brief]');
  if (bb) bb.onclick = () => $('brief-btn').click();
}
$('ask').onsubmit = (e) => {
  e.preventDefault();
  const q = $('q').value.trim();
  if (!q) return;
  $('q').value = '';
  ask(q);
};
document.querySelectorAll('#quick button').forEach((b) => b.onclick = () => ask(b.textContent));

// ------------------------------------------------------------ 버튼·시계
// 초기화 메뉴
const CONFIRM = {
  reloc: '지게차가 대기점에 있을 때만 쓰세요. AMCL 위치를 대기점으로 다시 잡을까요?',
  restart: '시뮬레이션을 끄고 다시 켭니다 (1~2분). 분류·반출 진행이 모두 사라지고, 켜져 있던 Qt 화면도 꺼집니다. 진행할까요?',
};
$('reset-btn').onclick = (e) => { e.stopPropagation(); $('reset-menu').classList.toggle('open'); };
document.addEventListener('click', () => $('reset-menu').classList.remove('open'));
document.querySelectorAll('#reset-menu [data-act]').forEach((b) => b.onclick = (e) => {
  e.stopPropagation();
  $('reset-menu').classList.remove('open');
  const act = b.dataset.act;
  if (CONFIRM[act] && !confirm(CONFIRM[act])) return;
  if (act === 'reset_view') trail.length = 0;
  run(null, act);
});

$('power').onclick = async () => {
  if (!confirm('전부 종료할까요? 시뮬레이션(Gazebo · Nav2 · 분류 셀), Qt 화면, 웹 서버가 모두 꺼집니다.')) return;
  const r = await api('shutdown');
  if (!r.ok) { toast(r.message, true); return; }
  shuttingDown = true;
  $('shutdown').classList.add('show');
};

// ------------------------------------------------------------ 원클릭 자동 시연 모드
let demo = null;
function setViewTab(v) {
  view = v;
  document.querySelectorAll('#view-tabs button').forEach((u) => u.classList.toggle('on', u.dataset.view === v));
  $('view-map').hidden = v !== 'map';
  $('view-sort').hidden = v !== 'sort';
  $('legend-map').style.visibility = v === 'map' ? 'visible' : 'hidden';
  if (S && v === 'sort') renderSortStats(S.inventory);
  syncCams();
}
function updateDemoBar() {
  $('demo-bar').hidden = !demo;
  $('demo-btn').disabled = !!demo;
  if (!demo) return;
  $('demo-msg').textContent = demo.msg;
  document.querySelectorAll('#demo-steps span').forEach((el) => {
    const s = Number(el.dataset.s);
    el.className = s < demo.step ? 'ok' : (s === demo.step ? 'act' : '');
  });
}
function stopDemo(note) {
  if (!demo) return;
  demo = null;
  updateDemoBar();
  if (note) toast(note);
}
async function startDemo() {
  if (demo) return;
  if (!S || !S.inventory) { toast('시뮬레이션 연결 후 실행하세요', true); return; }
  if (S.e_stop) { toast('비상정지를 먼저 해제하세요', true); return; }
  const inv = S.inventory;
  const f = S.fetch, busy = f && f.stage && !END.has(f.stage);
  if (busy) { toast('진행 중인 반출이 끝난 뒤 시작하세요', true); return; }
  if (!inv.outbound_free) { toast('출고장이 가득 찼습니다. [초기화] 후 시작하세요', true); return; }
  demo = { step: 1, msg: '상자 4개 추적 픽 분류 시작 중…', t0: S.now, targetDone: 0, defectAt: 0, surprised: false, fallAsk: 0, fallAt: 0, seenAt: 0, fallenDone: false,
    busy: false, color: null, job: f ? f.job : null, done: [], failed: [], tries: 0, retryAt: 0 };
  updateDemoBar();
  addMsg('bot', '<b>[자동 시연 시작]</b> ① 상자 4개 분류 → ② YOLO 불량 검출(실험) → ③ 가지러 가는 길 돌발 보행자 → ④ 팔레트를 싣고 오는 길 쓰러진 작업자 → ⑤ 팔레트를 하나씩 모두 반출 → ⑥ 완료 순서로 진행합니다.');
  demoSort();
}
function demoCam(name) {
  const b = document.querySelector(`#cam-tabs button[data-cam="${name}"]`);
  if (b) b.click();
}
// 다음에 나를 팔레트: 상자가 있고 아직 안 나른 색
function demoNext(inv) {
  return COLORS.find((c, i) => (inv.counts[i] || 0) > 0 && !demo.done.includes(c) && !demo.failed.includes(c));
}
function finishDemo() {
  const d = demo;
  const min = Math.round((S.now - d.t0) / 60);
  d.step = 6;
  updateDemoBar();
  addMsg('bot', `<b>[자동 시연 완료]</b> 약 ${min}분 · 반출 ${d.done.length}개(${d.done.map((c) => KO[c]).join(', ') || '없음'})${d.failed.length ? ` · 실패 ${d.failed.map((c) => KO[c]).join(', ')}` : ''}. 상단 [브리핑] 버튼으로 결과를 확인하세요.`);
  stopDemo('자동 시연 완료!');
}
async function demoSort() {
  const me = demo;
  me.busy = true;
  me.targetDone = (S.inventory.processed || 0) + 4;
  setViewTab('sort');
  const r = await api('sort', { count: 4 });
  if (demo !== me) return;
  me.busy = false;
  if (!r.ok) stopDemo('시연 시작 실패: ' + (r.message || ''));
}
// 걷던 작업자 한 명이 길목에서 기다리다, 팔레트를 싣고 달리는 지게차 앞에서 쓰러짐 → 감지하면 3초 뒤 일어남
async function demoFall() {
  const me = demo;
  me.fallAsk = S.now;
  const r = await api('fallen', { on: true, auto_clear_sec: 40, distance: 3.3, drive: true });
  if (!r.ok) me.fallenDone = true;
}
function tickFall() {
  if (!demo.fallAsk || demo.fallenDone) return;
  if (!demo.fallAt) {
    const fa = S.fall, mine = fa && fa.t >= demo.fallAsk - 1;
    if (mine && fa.phase === 'canceled') demo.fallAsk = 0;                             // 자리가 안 났음 → 다음 팔레트에서 다시
    if (!((mine && fa.phase === 'down') || !(S.people || []).length)) return;          // 걷는 사람이 없으면 바로 누운 모형이 놓임
    demo.step = Math.max(demo.step, 4);
    demo.fallAt = S.now - 1;
    addMsg('bot', '<b>[시연 4단계]</b> 팔레트를 싣고 오는 지게차 앞에서 <b>작업자 한 명이 쓰러졌습니다</b>. 자세추정으로 감지해 멈추는지 확인하세요.');
  }
  if (!demo.seenAt && (S.alerts || []).some((a) => a.type === 'PERSON_FALLEN' && a.t > demo.fallAt)) demo.seenAt = S.now;
  if (demo.seenAt ? S.now - demo.seenAt > 3 : S.now - demo.fallAt > 35) {
    demo.fallenDone = true;
    addMsg('bot', demo.seenAt ? '쓰러진 작업자를 감지해 멈췄습니다. 작업자가 일어나 비켜서면 다시 출발합니다.' : '쓰러진 작업자를 35초 안에 감지하지 못했습니다.');
    api('fallen', { on: false });
  }
}
async function demoFetch(color) {
  const me = demo, n = S.inventory.counts[COLORS.indexOf(color)];
  me.busy = true;
  me.msg = `${KO[color]} 팔레트(${n}개) 반출 요청 중…`;
  updateDemoBar();
  const job = S.fetch ? S.fetch.job : null;
  const r = await api('fetch', { color });
  if (demo !== me) return;
  me.busy = false;
  if (r.ok) {
    Object.assign(me, { color, job, tries: 0 });
    addMsg('bot', `<b>[시연 ${me.step}단계]</b> <b>${KO[color]} 팔레트(${n}개)</b> 반출 시작 · ${me.done.length + me.failed.length + 1}번째`);
  } else if (++me.tries >= 10) {                       // 새 팔레트가 놓이는 동안은 거절될 수 있어 3초마다 다시 요청
    stopDemo('반출 시작 실패: ' + (r.message || ''));
  } else {
    me.retryAt = S.now + 3;
  }
}
async function tickDemo() {
  if (!demo || !S || demo.busy || !S.inventory) return;
  const inv = S.inventory;
  const f = S.fetch || {};
  const stage = f.stage || '';
  tickFall();
  if (demo.step === 1) {
    const rem = Math.max(0, demo.targetDone - inv.processed);
    demo.msg = `로봇팔 분류 중 · 남은 상자 ${rem}개`;
    updateDemoBar();
    if (inv.sort_state === 'PAUSED' && !inv.reserved.some(Boolean)) { stopDemo('분류가 고장으로 멈춰 시연을 중단했습니다. 시뮬레이션을 다시 켜세요'); return; }
    if (inv.processed >= demo.targetDone && inv.sort_state !== 'RUNNING') {     // 지난 분류의 DONE을 이번 것으로 착각하지 않게 개수로 봄
      const me = demo;
      me.step = 2;
      me.defectAt = S.now;
      me.msg = '찢어진 불량 상자 투입! YOLOv8n이 알아보는지 확인 중…';
      updateDemoBar();
      demoCam('vision');
      addMsg('bot', '<b>[시연 2단계]</b> 정상 4개 분류 완료! <b>찢어진 불량 상자</b>를 투입합니다. 우측 비전 카메라에서 <b>YOLOv8n 검출(실험 기능)</b>을 확인하세요. 로봇팔은 분류를 마치고 쉬는 중입니다.');
      const r = await api('defect', { kind: 'tear' });
      if (demo === me && !r.ok) stopDemo('불량 상자 투입 실패: ' + (r.message || ''));
    }
  } else if (demo.step === 2) {
    const elapsed = S.now - demo.defectAt;
    const d = S.defect || {};
    demo.msg = d.label ? `YOLO 불량 의심 검출 (${d.label}) · 불량함으로 이동 중` : '불량 상자 이동 중 · YOLO 검출 대기';
    updateDemoBar();
    if ((elapsed > 3 && d.phase === 'done') || elapsed >= 150) {
      demo.step = 3;
      demoCam('pose');
      setViewTab('map');
      addMsg('bot', `불량 상자: YOLO ${d.label ? `검출함(${esc(d.label)})` : '검출 못 함'} · ${d.in_bin ? '불량함 도착' : '불량함 도착 확인 안 됨'}. 이제 지게차가 팔레트를 하나씩 출고장으로 옮깁니다.`);
    }
  } else if (!demo.color) {                              // 3~5단계: 나르는 중이 아니면 다음 팔레트
    const next = demoNext(inv);
    if (!next) { finishDemo(); return; }
    if (!inv.outbound_free) { addMsg('bot', '출고장 빈 칸이 없어 남은 팔레트는 그대로 둡니다.'); finishDemo(); return; }
    if (S.now >= demo.retryAt) demoFetch(next);
  } else if (f.job !== demo.job) {                       // 이번에 요청한 반출의 상태
    const nth = demo.done.length + demo.failed.length + 1;
    demo.msg = `${nth}번째 ${KO[demo.color]} 반출 · ${STAGE_KO[stage] || stage || '시작 중'} · 완료 ${demo.done.length}개`;
    if (!demo.surprised && (stage === 'TO_ZONE' || stage === 'RETURN') && S.speed > 0.3) {
      demo.surprised = true;
      addMsg('bot', '주행 중인 지게차 앞으로 <b>돌발 보행자</b>를 투입했습니다. 자세추정 기반 감속·긴급정지를 확인하세요.');
      api('surprise');
    }
    // 들어 올릴 때 미리 불러 두면 작업자가 길목에 와 있다가, 지게차가 싣고 달려올 때 쓰러짐. 걷는 사람이 없으면 달릴 때 모형을 놓음
    const walkers = (S.people || []).length > 0;
    if (!demo.fallAsk && !demo.fallenDone && (walkers ? stage === 'LIFT'
      : stage === 'TO_OUTBOUND' && S.speed > 0.3 && S.robot && S.robot[0] < -1.2 && S.robot[0] > -4.5)) demoFall();
    if (demo.fallAt && !demo.fallenDone) demo.msg = demo.seenAt ? '쓰러진 작업자 감지! 지게차 정지 · 곧 일어남' : '지게차 앞에서 작업자가 쓰러짐 · 자세추정 감지 대기';
    if (stage === 'CANCELED') { stopDemo('반출이 취소되어 시연을 종료했습니다'); return; }
    if (stage === 'DONE' || stage === 'FAILED') {
      (stage === 'DONE' ? demo.done : demo.failed).push(demo.color);
      if (stage === 'FAILED') addMsg('bot', `${KO[demo.color]} 팔레트 반출 실패. 다음 팔레트로 넘어갑니다.`);
      demo.color = null;
      demo.step = 5;
    }
    updateDemoBar();
  }
}

let heatOn = true;
$('heat-btn').onclick = () => {
  heatOn = !heatOn;
  $('heat-btn').textContent = heatOn ? '히트맵 ON' : '히트맵 OFF';
  if (heatOn && mapMode() === 'cam') {
    document.querySelector('#map-mode button[data-mode="map"]').click();
  }
};
$('snap-close').onclick = () => { $('snap-modal').hidden = true; };
$('snap-modal').onclick = (e) => { if (e.target === $('snap-modal')) $('snap-modal').hidden = true; };
$('estop').onclick = () => run($('estop'), 'estop', { on: !(S && S.e_stop) });
$('demo-btn').onclick = startDemo;
$('demo-stop').onclick = () => stopDemo('자동 시연을 중단했습니다');
let lastBriefMd = '';
function renderBriefingHtml() {
  const now = new Date().toLocaleString('ko-KR');
  const inv = S && S.inventory;
  const hist = (S && S.fetch_hist) || [];
  const done = hist.filter((h) => h.result === 'DONE');
  const avgSec = done.length ? dur(done.reduce((a, h) => a + (h.sec || 0), 0) / done.length) : '—';
  const ac = (S && S.alert_count) || [0, 0, 0];
  const upMin = S && S.started ? Math.floor((Date.now() / 1000 - S.started) / 60) : 0;
  $('brief-sub').textContent = `${now} · 가동 ${upMin}분 · 지게차 ${S && S.robot ? `(${S.robot[0].toFixed(2)}, ${S.robot[1].toFixed(2)} m)` : '미확인'} · 비상정지 ${S && S.e_stop ? '발동' : '해제'}`;

  const kpis = `
    <div class="bf-kpis">
      <div class="bf-kpi"><span>분류 진행</span><b>${inv ? `${inv.processed}/${inv.target}` : '—'}</b><small>${inv ? `${SORT_KO[inv.sort_state] || inv.sort_state} · 미분류 ${inv.unsorted} · 정지 ${inv.conveyor_stops}회` : '미연결'}</small></div>
      <div class="bf-kpi"><span>반출 완료</span><b>${done.length}<small style="display:inline;font-size:13px"> / ${hist.length}회</small></b><small>평균 소요 ${avgSec}</small></div>
      <div class="bf-kpi"><span>안전 정지 / 감속</span><b>${ac[2]}<small style="display:inline;font-size:13px"> / ${ac[1]}회</small></b><small>정보 경보 ${ac[0]}회</small></div>
      <div class="bf-kpi"><span>출고장 여유</span><b>${inv ? `${inv.outbound_free} / 4` : '—'}</b><small>빈 칸 기준</small></div>
    </div>`;

  const pals = inv ? `
    <div class="bf-sec">
      <h4><span>색별 팔레트 재고</span><span>총 ${inv.counts.reduce((a, b) => a + b, 0)}개 적재</span></h4>
      <div class="bf-pals">${COLORS.map((c, i) => {
        const n = inv.counts[i] || 0;
        return `<div class="bf-pal"><div class="bf-pal-top"><span style="color:${HEX[c]}">${KO[c]}</span><span>${n} / 8</span></div>`
          + `<div class="bf-bar"><i style="width:${Math.min(100, n / 8 * 100)}%;background:${HEX[c]}"></i></div></div>`;
      }).join('')}</div>
    </div>` : '';

  const fetches = `
    <div class="bf-sec">
      <h4><span>반출 이력</span><span>최근 ${Math.min(hist.length, 6)}건</span></h4>
      <ul class="bf-list">${hist.length ? hist.slice(-6).reverse().map((h) =>
        `<li><span class="bf-tag ${h.result === 'DONE' ? 'ok' : 'bad'}">${esc(STAGE_KO[h.result] || h.result)}</span>`
        + `<b style="color:${HEX[h.color] || '#fff'}">${esc(KO[h.color] || h.color)} 팔레트</b>`
        + `<span>${h.sec ? `소요 ${dur(h.sec)}` : ''}</span><span class="bf-time">${hms(h.t)}</span></li>`).join('')
        : '<li><span style="color:var(--faint)">반출 기록 없음</span></li>'}</ul>
    </div>`;

  // 같은 메시지가 연달아 찍힌 경보는 깔끔하게 1줄로 묶고 최근 6건만
  const rawAl = (S && S.alerts) || [];
  const compactAl = [];
  rawAl.forEach((a) => {
    const prev = compactAl[compactAl.length - 1];
    if (prev && prev.level === a.level && prev.type === a.type) { prev.n += 1; return; }
    compactAl.push({ ...a, n: 1 });
  });
  const alerts = `
    <div class="bf-sec">
      <h4><span>최근 안전 경보</span><span>연속 중복 요약</span></h4>
      <ul class="bf-list">${compactAl.length ? compactAl.slice(0, 6).map((a) => {
        const cls = a.level >= 2 ? 'bad' : (a.level === 1 ? 'warn' : 'info');
        const lv = ['정보', '감속', '정지'][a.level] || a.level;
        return `<li><span class="bf-tag ${cls}">${lv}</span><span>${esc(a.message)}${a.n > 1 ? ` <small style="color:var(--soft)">(×${a.n})</small>` : ''}</span><span class="bf-time">${hms(a.t)}</span></li>`;
      }).join('') : '<li><span style="color:var(--faint)">최근 경보 없음</span></li>'}</ul>
    </div>`;

  const reps = (S && S.reports) || [];
  const cleanRep = (txt) => String(txt || '').split('\n').filter((l) => !l.includes('API 인증 정보 없음') && !l.includes('규칙 기반 보고서는')).join('\n').trim();
  const reports = reps.length ? `
    <div class="bf-sec">
      <h4><span>자동 사건 보고서</span><span>총 ${reps.length}건</span></h4>
      ${reps.slice(-3).reverse().map((r) => {
        const lines = cleanRep(r.report).split('\n').map((l) => l.replace(/^-\s*/, ''));
        return `<div class="bf-inc"><div class="bf-inc-head"><span>사건 #${esc(r.incident_id ?? '')}</span><span class="bf-time">${esc((r.time || '').slice(11, 19))}</span></div>`
          + lines.map((l) => `<p>${esc(l)}</p>`).join('') + `</div>`;
      }).join('')}
    </div>` : '';

  lastBriefMd = buildBriefing();
  $('brief-body').innerHTML = kpis + pals + fetches + alerts + reports;
}

$('brief-btn').onclick = () => {
  renderBriefingHtml();
  $('brief-modal').hidden = false;
};
$('brief-close').onclick = () => { $('brief-modal').hidden = true; };
$('brief-modal').onclick = (e) => { if (e.target === $('brief-modal')) $('brief-modal').hidden = true; };
$('brief-copy').onclick = async () => {
  try { await navigator.clipboard.writeText(lastBriefMd); toast('브리핑을 클립보드에 복사했습니다'); }
  catch { toast('복사 실패', true); }
};
$('brief-dl').onclick = () => {
  const blob = new Blob([lastBriefMd], { type: 'text/markdown;charset=utf-8' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = `factory_briefing_${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.md`;
  a.click();
  URL.revokeObjectURL(a.href);
};
$('sort-start').onclick = () => run($('sort-start'), 'sort', { count: Number($('sort-n').value) });
$('sort-stop').onclick = () => run($('sort-stop'), 'sort_stop');
$('cancel').onclick = () => { if (confirm('진행 중인 반출을 취소할까요?')) run($('cancel'), 'cancel'); };
$('surprise').onclick = () => run($('surprise'), 'surprise');
const DEFECT_CYCLE = ['tear', 'dent', 'size_out_of_spec'];
let defectIdx = 0;
$('defect-btn').onclick = () => {
  const kind = DEFECT_CYCLE[defectIdx % DEFECT_CYCLE.length];
  defectIdx += 1;
  const visBtn = document.querySelector('#cam-tabs button[data-cam="vision"]');
  if (visBtn) visBtn.click();
  setViewTab('sort');
  run($('defect-btn'), 'defect', { kind });
};
$('fallen').onclick = () => run($('fallen'), 'fallen', {});
document.querySelectorAll('.step-btn').forEach((b) => b.onclick = () => {
  const n = $('sort-n');
  n.value = Math.max(1, Math.min(48, Number(n.value || 0) + Number(b.dataset.d)));
});
const tick = () => {
  $('clock').textContent = new Date().toTimeString().slice(0, 8);
  if (S && S.started) {
    const s = Date.now() / 1000 - S.started;
    $('uptime').textContent = `가동 ${Math.floor(s / 3600) ? Math.floor(s / 3600) + '시간 ' : ''}${Math.floor(s / 60) % 60}분`;
  }
};
tick(); setInterval(tick, 1000);

fetch('/layout.json').then((r) => r.json()).then((l) => { layout = l; }).catch(() => {});
connect();
camLoop();
requestAnimationFrame(frame);
