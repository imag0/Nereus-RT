'use strict';

// ============================================================================
// NEREUS RT — Maritime HMI Tactical Canvas, Interpolation Engine & Diagnostics
// Zero external dependencies; dark-first & low-luminance night mode compatible.
// ============================================================================

const MAX_SNAP_BUF = 4;
const MAX_TRAIL_PTS = 120;
const MAX_FRAME_SAMPLES = 180;
const INTERP_DELAY_S = 0.085;
const MAX_EXTRAP_S = 1.20;
const NM_PER_M = 1.0 / 1852.0;
const KN_PER_MPS = 1.94384449;

let useMaritimeUnits = true;
let uiMode = 'tactical'; // 'tactical' | 'engineering' | 'demo'
let isNightMode = false;
let horizonLimit = 120;
let confMode = 'p3';
let eventFilter = 'ALL';
let followOwn = true;
let orientationMode = 'north'; // 'north' | 'course' | 'heading'
let showMinimap = true;
let rulerActive = false;
let rulerP1 = null;
let rulerP2 = null;
let addWpMode = false;
let dragWpId = null;
let routeActiveFlag = true;
let restrictedVisFlag = false;
let currentPlannedSpeed = 6.0;
let selectedTargetId = null;
let cachedWorldKey = '';
let worldFeatures = { corridors: [], zones: [] };
let worldFetchInFlight = false;
let lastRecorderCount = -1;
let recorderData = { auto_record: true, frame_count: 0, frames: [] };
let replayState = { active: false, frames: [], idx: 0 };

const layers = {
  world: true,
  bg_traffic: true,
  route: true,
  hybrid: true,
  plan_cond: true,
  corridors: false,
  alt_plans: false,
  physics: false,
  ctrv: false,
  cv: false,
  truth: false,
  raw_gnss: false,
  ellipses: true,
  trails: true,
};

const snapBuf = [];
let activeEpoch = -1;
let lastAcceptedSeq = -1;
let lastAcceptedSimTime = -1e9;
let rejectedOooCount = 0;
let lastSnapshotArrivalMs = 0;
let renderSimTime = 0;
let clockInitialized = false;
let lastRenderedUiTime = 0;
let lastEventSig = '';
let lastModelTier = '';
let modelTransitionMsg = '';
let modelTransitionUntilMs = 0;

const cam = {
  e: 0,
  n: 300,
  scale: 0.24,
  angle: 0,
  initialized: false,
  dragging: false,
  dragStartX: 0,
  dragStartY: 0,
  dragCamE: 0,
  dragCamN: 0,
  movedDuringDrag: false,
};

const cursorWorld = { e: 0, n: 0, inside: false };
const ownTrail = [];
const truthTrail = [];
const latencyHistory = [];
const armedDanger = { kill_neural: 0, kill_predictor: 0 };

const frameDurations = new Float64Array(MAX_FRAME_SAMPLES);
let frameIdx = 0;
let frameCount = 0;
let droppedFrames = 0;
let lastRafMs = 0;
let currentFps = 60;
let frameP95Ms = 16.7;
let frameP99Ms = 16.7;

const labelBoxes = [];
function rectOverlaps(x, y, w, h) {
  for (let i = 0; i < labelBoxes.length; i++) {
    const b = labelBoxes[i];
    if (x < b.x + b.w && x + w > b.x && y < b.y + b.h && y + h > b.y) return true;
  }
  labelBoxes.push({ x, y, w, h });
  return false;
}

function wrapPi(a) {
  const tw = Math.PI * 2;
  let r = (a + Math.PI) % tw;
  if (r < 0) r += tw;
  return r - Math.PI;
}

function lerpAngle(a, b, t) {
  return wrapPi(a + wrapPi(b - a) * t);
}

function degTrue(rad) {
  let d = (rad * 180) / Math.PI;
  d = ((d % 360) + 360) % 360;
  return `${Math.round(d).toString().padStart(3, '0')}°`;
}

function fmtDist(m) {
  if (!Number.isFinite(m)) return '--';
  if (useMaritimeUnits) return `${(m * NM_PER_M).toFixed(2)} NM (${Math.round(m)} m)`;
  return `${Math.round(m)} m`;
}

function fmtDistShort(m) {
  if (!Number.isFinite(m)) return '--';
  if (useMaritimeUnits && m >= 926) return `${(m * NM_PER_M).toFixed(2)} NM`;
  return `${Math.round(m)} m`;
}

function fmtSpeed(mps) {
  if (!Number.isFinite(mps)) return '--';
  if (useMaritimeUnits) return `${(mps * KN_PER_MPS).toFixed(1)} kn`;
  return `${mps.toFixed(1)} m/s`;
}

function fmtUs(us) {
  if (!Number.isFinite(us) || us <= 0) return '0 us';
  if (us >= 1000) return `${(us / 1000).toFixed(2)} ms`;
  return `${Math.round(us)} us`;
}

function fmtForce(val, unit) {
  if (!Number.isFinite(val)) return `0 ${unit}`;
  if (Math.abs(val) >= 1000) return `${(val / 1000).toFixed(1)} k${unit}`;
  return `${val.toFixed(0)} ${unit}`;
}

function setText(id, val) {
  const el = document.getElementById(id);
  if (el && el.textContent !== String(val)) el.textContent = String(val);
}

function applySavedNightMode() {
  try {
    isNightMode = localStorage.getItem('nereus_night_mode') === '1';
  } catch (_) {
    isNightMode = false;
  }
  document.documentElement.toggleAttribute('data-theme', false);
  if (isNightMode) document.documentElement.setAttribute('data-theme', 'night');
  const btn = document.getElementById('btnNightMode');
  if (btn) btn.classList.toggle('is-warn', isNightMode);
}

function toggleNightMode() {
  isNightMode = !isNightMode;
  if (isNightMode) document.documentElement.setAttribute('data-theme', 'night');
  else document.documentElement.removeAttribute('data-theme');
  try { localStorage.setItem('nereus_night_mode', isNightMode ? '1' : '0'); } catch (_) {}
  const btn = document.getElementById('btnNightMode');
  if (btn) btn.classList.toggle('is-warn', isNightMode);
}

// ============================================================================
// Stream & Snapshot Ingestion with Strict Epoch + Sequence Ordering
// ============================================================================

let evtSource = null;
let pollTimer = null;
let pollInFlight = false;

function resetTrackBuffers(raw) {
  snapBuf.length = 0;
  ownTrail.length = 0;
  truthTrail.length = 0;
  latencyHistory.length = 0;
  lastAcceptedSeq = -1;
  lastAcceptedSimTime = -1e9;
  clockInitialized = false;
  cam.initialized = false;
  if (raw?.ownship) lastModelTier = raw.ownship.model_tier || '';
  modelTransitionMsg = '';
}

function ingestSnapshot(raw) {
  if (!raw || raw.status === 'INITIALIZING' || !raw.ownship) return;
  const epoch = raw.reset_epoch ?? 1;
  const seq = raw.tick_seq ?? 0;
  const simT = raw.sim_time_s ?? 0;
  const monoArrival = performance.now();

  if (epoch !== activeEpoch || lastAcceptedSimTime - simT > 1.2) {
    activeEpoch = epoch;
    resetTrackBuffers(raw);
  } else if (simT < lastAcceptedSimTime - 1e-6 || (seq < lastAcceptedSeq && Math.abs(simT - lastAcceptedSimTime) < 1.0)) {
    rejectedOooCount++;
    return;
  }

  const selSc = document.getElementById('selScenario');
  if (selSc && document.activeElement !== selSc && raw.fault_controls?.scenario_name && selSc.value !== raw.fault_controls.scenario_name) {
    selSc.value = raw.fault_controls.scenario_name;
  }
  const selNm = document.getElementById('selNavMode');
  if (selNm && document.activeElement !== selNm && raw.fault_controls?.nav_mode) {
    const mMap = { ROUTE_FOLLOWING: 'route', SCRIPTED_ENCOUNTER: 'scripted', EXPERIMENTAL_AVOIDANCE: 'experimental' };
    const tv = mMap[raw.fault_controls.nav_mode] || 'route';
    if (selNm.value !== tv) selNm.value = tv;
  }
  const selTb = document.getElementById('selTrafficBehavior');
  if (selTb && document.activeElement !== selTb && raw.fault_controls?.traffic_behavior) {
    const tMap = {
      INDEPENDENT_COMMERCIAL: 'independent',
      COOPERATIVE_COLREG: 'cooperative',
      NON_COOPERATIVE: 'non_cooperative',
      DELAYED_OR_INAPPROPRIATE: 'delayed',
      DETERMINISTIC_STRESS: 'stress',
    };
    const tv = tMap[raw.fault_controls.traffic_behavior] || 'independent';
    if (selTb.value !== tv) selTb.value = tv;
  }
  const ecoToggle = document.getElementById('chkHelmfishEco');
  if (ecoToggle && document.activeElement !== ecoToggle &&
      typeof raw.fault_controls?.helmfish_eco_enabled === 'boolean') {
    ecoToggle.checked = raw.fault_controls.helmfish_eco_enabled;
  }
  const selHp = document.getElementById('selHelmfishProfile');
  if (selHp && document.activeElement !== selHp && raw.fault_controls?.helmfish_profile) {
    const hMap = { AUTO: 'auto', NORMAL: 'normal', DEEP: 'deep', EMERGENCY: 'emergency', SWARM_SURVIVAL: 'swarm' };
    const hv = hMap[raw.fault_controls.helmfish_profile] || 'auto';
    if (selHp.value !== hv) selHp.value = hv;
  }

  lastAcceptedSeq = seq;
  lastAcceptedSimTime = simT;
  lastSnapshotArrivalMs = monoArrival;

  const wKey = `${raw.env_preset || 'port_approach'}:${raw.world_seed ?? 0}`;
  if (wKey !== cachedWorldKey && !worldFetchInFlight) {
    fetchWorldFeatures(wKey);
  }
  if ((raw.recorder_count ?? 0) !== lastRecorderCount) {
    lastRecorderCount = raw.recorder_count ?? 0;
    refreshRecorderList();
  }

  if (lastModelTier && raw.ownship.model_tier && raw.ownship.model_tier !== lastModelTier) {
    modelTransitionMsg = `Tier switch: ${lastModelTier} -> ${raw.ownship.model_tier}`;
    modelTransitionUntilMs = monoArrival + 3200;
  }
  lastModelTier = raw.ownship.model_tier || lastModelTier;

  const tMap = new Map();
  for (const t of raw.targets || []) tMap.set(t.id, t);

  snapBuf.push({ simTime: simT, arrivalMs: monoArrival, raw, targetMap: tMap });
  while (snapBuf.length > MAX_SNAP_BUF) snapBuf.shift();

  if (!clockInitialized) {
    renderSimTime = Math.max(0, simT - INTERP_DELAY_S);
    clockInitialized = true;
  }

  // Push trails only when genuine spatial progression happens; guard against sudden position jumps
  const lastTr = ownTrail[ownTrail.length - 1];
  const dOwn = lastTr ? Math.hypot(raw.ownship.e - lastTr.e, raw.ownship.n - lastTr.n) : 0;
  if (lastTr && dOwn > 90.0) {
    ownTrail.length = 0;
    truthTrail.length = 0;
  }
  if (!ownTrail.length || Math.hypot(raw.ownship.e - ownTrail[ownTrail.length - 1].e, raw.ownship.n - ownTrail[ownTrail.length - 1].n) >= 2.0) {
    ownTrail.push({ e: raw.ownship.e, n: raw.ownship.n });
    if (ownTrail.length > MAX_TRAIL_PTS) ownTrail.shift();
  }
  if (raw.ownship.truth) {
    const lt = truthTrail[truthTrail.length - 1];
    if (lt && Math.hypot(raw.ownship.truth.e - lt.e, raw.ownship.truth.n - lt.n) > 90.0) truthTrail.length = 0;
    const lt2 = truthTrail[truthTrail.length - 1];
    if (!lt2 || Math.hypot(raw.ownship.truth.e - lt2.e, raw.ownship.truth.n - lt2.n) >= 2.0) {
      truthTrail.push({ e: raw.ownship.truth.e, n: raw.ownship.truth.n });
      if (truthTrail.length > MAX_TRAIL_PTS) truthTrail.shift();
    }
  }

  if (raw.predictor_timing?.last_us !== undefined) {
    latencyHistory.push(raw.predictor_timing.last_us);
    if (latencyHistory.length > 72) latencyHistory.shift();
  }

  if (monoArrival - lastRenderedUiTime >= 115) {
    lastRenderedUiTime = monoArrival;
    updateDomPanels(raw);
    drawLatencyChart();
  }
}

function connectStream() {
  if (window.EventSource) {
    try {
      evtSource = new EventSource('/api/stream');
      evtSource.onopen = () => {
        if (pollTimer) { clearInterval(pollTimer); pollTimer = null; }
      };
      evtSource.onmessage = (ev) => {
        try { ingestSnapshot(JSON.parse(ev.data)); } catch (_) {}
      };
      evtSource.onerror = () => {
        if (!pollTimer) pollTimer = setInterval(fallbackPoll, 120);
      };
    } catch (_) {
      pollTimer = setInterval(fallbackPoll, 120);
    }
  } else {
    pollTimer = setInterval(fallbackPoll, 120);
  }
}

async function fallbackPoll() {
  if (pollInFlight) return;
  pollInFlight = true;
  try {
    const r = await fetch('/api/state', { cache: 'no-store' });
    if (r.ok) ingestSnapshot(await r.json());
  } catch (_) {}
  finally { pollInFlight = false; }
}

async function postControl(payload) {
  try {
    await fetch('/api/fault', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload),
    });
  } catch (_) {}
}

function injectFault(action, enabled) { postControl({ action, enabled }); }
function setTargetCount(val) { postControl({ action: 'target_count', count: Number(val) }); }
function changeScenario(name) { cachedWorldKey = ''; postControl({ action: 'set_scenario', scenario: name }); }
function changeNavMode(mode) { postControl({ action: 'nav_mode', mode }); }
function changeTrafficBehavior(behavior) { postControl({ action: 'traffic_behavior', behavior }); }
function changeHelmfishEco(enabled) { postControl({ action: 'helmfish_eco', enabled }); }
function changeHelmfishProfile(profile) { postControl({ action: 'helmfish_profile', profile }); }
function toggleRestrictedVis() { injectFault('restricted_visibility', !restrictedVisFlag); }
function setSimSpeed(mult) { postControl({ action: 'sim_speed', multiplier: Number(mult) }); }
function applyWorldSeed() {
  const el = document.getElementById('inpWorldSeed');
  const s = Math.max(1, Number(el?.value || 20261215) | 0);
  cachedWorldKey = '';
  postControl({ action: 'world_seed', seed: s });
}
function randomizeWorldSeed() {
  const s = 100000 + Math.floor(Math.random() * 89999999);
  const el = document.getElementById('inpWorldSeed');
  if (el) el.value = String(s);
  cachedWorldKey = '';
  postControl({ action: 'world_seed', seed: s });
}
function toggleEncounterDirector() {
  const latest = snapBuf[snapBuf.length - 1]?.raw;
  const cur = latest?.fault_controls?.encounter_director_enabled ?? true;
  postControl({ action: 'encounter_director', enabled: !cur });
}
function changeSwarmMode(pctStr) {
  const pct = Number(pctStr);
  postControl({ action: 'swarm_mode', enabled: pct > 0, ratio_pct: pct });
}
async function fetchWorldFeatures(expectedKey) {
  worldFetchInFlight = true;
  try {
    const r = await fetch('/api/world', { cache: 'no-store' });
    if (r.ok) {
      const w = await r.json();
      worldFeatures = { corridors: w.corridors || [], zones: w.zones || [] };
      cachedWorldKey = expectedKey;
    }
  } catch (_) {}
  finally { worldFetchInFlight = false; }
}
async function refreshRecorderList() {
  try {
    const r = await fetch('/api/recorder', { cache: 'no-store' });
    if (r.ok) {
      recorderData = await r.json();
      renderRecorderList();
    }
  } catch (_) {}
}
function toggleAutoRecorder() {
  postControl({ action: 'recorder_toggle', enabled: !recorderData.auto_record });
  setTimeout(refreshRecorderList, 120);
}
function captureEncounterSnapshot() {
  postControl({ action: 'recorder_capture' });
  setTimeout(refreshRecorderList, 160);
}
function clearRecorderFrames() {
  postControl({ action: 'recorder_clear' });
  recorderData.frames = [];
  renderRecorderList();
}
function exportRecorderJson() {
  const blob = new Blob([JSON.stringify(recorderData, null, 2)], { type: 'application/json' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = `nereus_encounters_${Date.now()}.json`;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1500);
}
function enterEncounterReplay(idx) {
  if (!recorderData.frames || !recorderData.frames.length) return;
  replayState = { active: true, frames: recorderData.frames, idx: Math.max(0, Math.min(idx, recorderData.frames.length - 1)) };
  renderRecorderList();
  const rb = document.getElementById('replayBanner');
  if (rb) rb.classList.remove('hidden');
  setText('lblReplayStatus', `REPLAY ${replayState.idx + 1}/${replayState.frames.length}`);
}
function exitEncounterReplay() {
  replayState.active = false;
  document.getElementById('replayBanner')?.classList.add('hidden');
  renderRecorderList();
}
function renderRecorderList() {
  const b = document.getElementById('btnAutoRec');
  if (b) {
    b.classList.toggle('is-ok', !!recorderData.auto_record);
    b.textContent = `Auto: ${recorderData.auto_record ? 'On' : 'Off'}`;
  }
  const el = document.getElementById('recorderList');
  if (!el) return;
  const frames = recorderData.frames || [];
  if (!frames.length) {
    el.innerHTML = '<div class="proc-meta" style="padding:4px 2px;">Auto-captures COMMIT / CRITICAL CPA frames.</div>';
    return;
  }
  el.innerHTML = frames.slice(-24).reverse().map((fr, revIdx) => {
    const origIdx = frames.length - 1 - revIdx;
    const m = fr.meta || {};
    const act = replayState.active && replayState.idx === origIdx ? ' active' : '';
    return `<div class="rec-item${act} mono" onclick="enterEncounterReplay(${origIdx})">
      <span>#${m.id} [${m.state || m.trigger}] t=${Number(m.sim_time_s ?? 0).toFixed(1)}s</span>
      <span>${Math.round(m.min_cpa_m ?? 0)}m</span>
    </div>`;
  }).join('');
}

function confirmOrTrigger(action) {
  const now = performance.now();
  if (now <= (armedDanger[action] || 0)) {
    armedDanger[action] = 0;
    injectFault(action, true);
    return;
  }
  armedDanger[action] = now + 4000;
  const label = action === 'kill_neural' ? 'kill_neural' : 'kill_predictor';
  const btn = Array.from(document.querySelectorAll('.flt-btn.danger')).find(b => b.getAttribute('onclick')?.includes(label));
  if (btn) {
    const orig = action === 'kill_neural' ? 'Kill neural PID' : 'Kill predictor';
    btn.textContent = 'Confirm kill?';
    setTimeout(() => {
      if (btn && armedDanger[action] <= performance.now()) btn.textContent = orig;
    }, 4100);
  }
}

function toggleAddWpMode() {
  addWpMode = !addWpMode;
  document.getElementById('btnAddWp')?.classList.toggle('is-warn', addWpMode);
  document.getElementById('canvasStage')?.classList.toggle('add-wp', addWpMode);
}
function routeDeleteLast() { postControl({ action: 'route_delete_wp', id: 0 }); }
function routeAdjSpeed(delta) {
  currentPlannedSpeed = Math.max(2.0, Math.min(11.0, currentPlannedSpeed + delta));
  postControl({ action: 'route_set_speed', id: 0, speed: currentPlannedSpeed });
}
function toggleRouteActive() {
  routeActiveFlag = !routeActiveFlag;
  postControl({ action: 'route_activate', enabled: routeActiveFlag });
}

function fitRouteToViewport() {
  const cur = snapBuf[snapBuf.length - 1]?.raw;
  if (!cur) return;
  const wps = cur.route_plan?.waypoints || [];
  let minE = cur.ownship.e - 450, maxE = cur.ownship.e + 450;
  let minN = cur.ownship.n - 450, maxN = cur.ownship.n + 650;
  for (const w of wps) {
    minE = Math.min(minE, w.e); maxE = Math.max(maxE, w.e);
    minN = Math.min(minN, w.n); maxN = Math.max(maxN, w.n);
  }
  const c = document.getElementById('tacticalCanvas');
  const W = c.clientWidth || 800, H = c.clientHeight || 500;
  setFollowMode(false);
  cam.e = 0.5 * (minE + maxE);
  cam.n = 0.5 * (minN + maxN) - 180;
  const spanE = Math.max(600, maxE - minE + 520);
  const spanN = Math.max(600, maxN - minN + 720);
  cam.scale = Math.max(0.05, Math.min(0.85, Math.min(W / spanE, H / spanN) * 0.84));
}

function toggleFault(key) {
  const latest = snapBuf[snapBuf.length - 1]?.raw;
  const fc = latest?.fault_controls || {};
  const map = {
    gnss_denied: fc.gnss_denied,
    gnss_corrupted: fc.gnss_corrupted,
    radar_denied: fc.radar_denied,
    neural_fault: fc.neural_fault,
    cpu_stress: fc.cpu_stress_active,
    telemetry_delay: fc.telemetry_delay_active,
    adaptive_scheduling: fc.adaptive_scheduling_enabled,
  };
  injectFault(key, !map[key]);
}

// ============================================================================
// Continuous Timestamp-Aware Interpolation & Extrapolation
// ============================================================================

function computeRenderSample(nowMs) {
  if (snapBuf.length === 0) return null;
  const latest = snapBuf[snapBuf.length - 1];
  const ageMs = nowMs - lastSnapshotArrivalMs;

  if (snapBuf.length === 1 || renderSimTime >= latest.simTime) {
    const dtEx = Math.min(MAX_EXTRAP_S, Math.max(0.0, renderSimTime - latest.simTime));
    const syncState = ageMs > 1500 ? 'stale' : (dtEx > 0.28 ? 'hold' : 'live');
    const extrapOwn = (own) => {
      const vgE = own.u * Math.sin(own.psi) + own.v * Math.cos(own.psi);
      const vgN = own.u * Math.cos(own.psi) - own.v * Math.sin(own.psi);
      return { ...own, e: own.e + vgE * dtEx, n: own.n + vgN * dtEx, psi: wrapPi(own.psi + own.r * dtEx) };
    };
    const tgts = (latest.raw.targets || []).map(t => {
      const vgE = t.sog * Math.sin(t.cog);
      const vgN = t.sog * Math.cos(t.cog);
      return { ...t, e: t.e + vgE * dtEx, n: t.n + vgN * dtEx };
    });
    return { raw: latest.raw, own: extrapOwn(latest.raw.ownship), targets: tgts, syncState, ageMs, extrapSec: dtEx };
  }

  let sA = snapBuf[0], sB = latest;
  for (let i = snapBuf.length - 1; i >= 1; i--) {
    if (snapBuf[i - 1].simTime <= renderSimTime) {
      sA = snapBuf[i - 1];
      sB = snapBuf[i];
      break;
    }
  }

  const span = Math.max(1e-4, sB.simTime - sA.simTime);
  const alpha = Math.max(0, Math.min(1, (renderSimTime - sA.simTime) / span));
  const ownA = sA.raw.ownship, ownB = sB.raw.ownship;

  const interpTraj = (trA, trB) => {
    if (!trA || !trB || trA.length !== trB.length) return trB || trA || [];
    const out = new Array(trB.length);
    for (let k = 0; k < trB.length; k++) {
      const pA = trA[k], pB = trB[k];
      out[k] = {
        ...pB,
        e: pA.e + (pB.e - pA.e) * alpha,
        n: pA.n + (pB.n - pA.n) * alpha,
        psi: lerpAngle(pA.psi ?? 0, pB.psi ?? 0, alpha),
        a: (pA.a !== undefined && pB.a !== undefined) ? (pA.a + (pB.a - pA.a) * alpha) : pB.a,
        b: (pA.b !== undefined && pB.b !== undefined) ? (pA.b + (pB.b - pA.b) * alpha) : pB.b,
        ang: (pA.ang !== undefined && pB.ang !== undefined) ? lerpAngle(pA.ang, pB.ang, alpha) : pB.ang,
      };
    }
    return out;
  };

  const outOwn = {
    ...ownB,
    e: ownA.e + (ownB.e - ownA.e) * alpha,
    n: ownA.n + (ownB.n - ownA.n) * alpha,
    psi: lerpAngle(ownA.psi, ownB.psi, alpha),
    cog: lerpAngle(ownA.cog ?? ownA.psi, ownB.cog ?? ownB.psi, alpha),
    trajectory: interpTraj(ownA.trajectory, ownB.trajectory),
    layers: ownB.layers ? {
      cv: interpTraj(ownA.layers?.cv, ownB.layers.cv),
      ctrv: interpTraj(ownA.layers?.ctrv, ownB.layers.ctrv),
      physics: interpTraj(ownA.layers?.physics, ownB.layers.physics),
      plan_cond: interpTraj(ownA.layers?.plan_cond, ownB.layers.plan_cond),
    } : undefined,
  };

  const outTargets = (sB.raw.targets || []).map(tgB => {
    const tgA = sA.targetMap.get(tgB.id);
    if (!tgA) return tgB;
    return {
      ...tgB,
      e: tgA.e + (tgB.e - tgA.e) * alpha,
      n: tgA.n + (tgB.n - tgA.n) * alpha,
      psi: lerpAngle(tgA.psi, tgB.psi, alpha),
      cog: lerpAngle(tgA.cog ?? tgA.psi, tgB.cog ?? tgB.psi, alpha),
      trajectory: interpTraj(tgA.trajectory, tgB.trajectory),
    };
  });

  const syncState = ageMs > 1500 ? 'stale' : (sB.raw.stale_output ? 'stale' : 'live');
  return { raw: sB.raw, own: outOwn, targets: outTargets, syncState, ageMs, extrapSec: 0 };
}

// ============================================================================
// Camera & Screen-World Projection
// ============================================================================

function getCanvasRotRad(own) {
  if (orientationMode === 'heading') return -(own?.psi || 0);
  if (orientationMode === 'course') return -(own?.cog || own?.psi || 0);
  return 0;
}

function worldToScreen(e, n, W, H, camObj) {
  const de = e - camObj.e, dn = n - camObj.n;
  const ca = Math.cos(camObj.angle), sa = Math.sin(camObj.angle);
  const rx = de * ca - dn * sa, ry = de * sa + dn * ca;
  return [W * 0.5 + rx * camObj.scale, H * 0.56 - ry * camObj.scale];
}

function screenToWorld(sx, sy, W, H, camObj) {
  const rx = (sx - W * 0.5) / camObj.scale;
  const ry = -(sy - H * 0.56) / camObj.scale;
  const ca = Math.cos(camObj.angle), sa = Math.sin(camObj.angle);
  return [camObj.e + rx * ca + ry * sa, camObj.n - rx * sa + ry * ca];
}

function setFollowMode(on) {
  followOwn = on;
  document.getElementById('btnFollowOwn')?.classList.toggle('is-ok', followOwn);
}

function setOrientation(mode) {
  orientationMode = mode;
  document.getElementById('btnOrientNorth')?.classList.toggle('is-ok', mode === 'north');
  document.getElementById('btnOrientCourse')?.classList.toggle('is-ok', mode === 'course');
  document.getElementById('btnOrientHdg')?.classList.toggle('is-ok', mode === 'heading');
}

function fitAllTargets() {
  const cur = snapBuf[snapBuf.length - 1]?.raw;
  if (!cur) return;
  let minE = cur.ownship.e, maxE = cur.ownship.e, minN = cur.ownship.n, maxN = cur.ownship.n;
  for (const t of cur.targets || []) {
    minE = Math.min(minE, t.e); maxE = Math.max(maxE, t.e);
    minN = Math.min(minN, t.n); maxN = Math.max(maxN, t.n);
  }
  const c = document.getElementById('tacticalCanvas');
  const W = c.clientWidth || 800, H = c.clientHeight || 500;
  setFollowMode(false);
  cam.e = 0.5 * (minE + maxE);
  cam.n = 0.5 * (minN + maxN);
  cam.scale = Math.max(0.04, Math.min(0.8, Math.min(W / Math.max(400, maxE - minE + 400), H / Math.max(400, maxN - minN + 400)) * 0.84));
}

function fitSelectedEncounter() {
  const cur = snapBuf[snapBuf.length - 1]?.raw;
  if (!cur) return;
  const tgt = (cur.targets || []).find(t => t.id === selectedTargetId) || (cur.targets || [])[0];
  if (!tgt) return;
  selectedTargetId = tgt.id;
  setFollowMode(false);
  cam.e = 0.5 * (cur.ownship.e + tgt.e);
  cam.n = 0.5 * (cur.ownship.n + tgt.n);
  const c = document.getElementById('tacticalCanvas');
  const dist = Math.max(500, Math.hypot(tgt.e - cur.ownship.e, tgt.n - cur.ownship.n) + 500);
  cam.scale = Math.max(0.06, Math.min(0.8, Math.min(c.clientWidth || 800, c.clientHeight || 500) / dist * 0.72));
}

function toggleRuler() {
  rulerActive = !rulerActive;
  if (!rulerActive) { rulerP1 = null; rulerP2 = null; }
  document.getElementById('btnRuler')?.classList.toggle('is-warn', rulerActive);
}
function toggleMinimap() {
  showMinimap = !showMinimap;
  document.getElementById('btnMinimap')?.classList.toggle('is-ok', showMinimap);
}
function toggleFullscreenTactical() {
  document.getElementById('tacticalPanel')?.classList.toggle('fullscreen');
}

function toggleLayer(name, btn) {
  layers[name] = !layers[name];
  if (btn) {
    btn.classList.toggle('is-active', layers[name]);
    btn.classList.toggle('is-ok', layers[name]);
  }
  document.querySelectorAll(`[data-layer="${name}"]`).forEach(el => el.classList.toggle('is-active', layers[name]));
  if (name === 'plan_cond') {
    const b2 = document.getElementById('btnPlanCond');
    if (b2) b2.classList.toggle('is-ok', layers[name]);
  }
}

function initCanvasInteractions() {
  const canvas = document.getElementById('tacticalCanvas');
  if (!canvas) return;

  canvas.addEventListener('wheel', (ev) => {
    ev.preventDefault();
    const rect = canvas.getBoundingClientRect();
    const sx = ev.clientX - rect.left, sy = ev.clientY - rect.top;
    const [we, wn] = screenToWorld(sx, sy, rect.width, rect.height, cam);
    cam.scale = Math.max(0.03, Math.min(2.2, cam.scale * (ev.deltaY < 0 ? 1.14 : 0.875)));
    if (!followOwn) {
      const [ne, nn] = screenToWorld(sx, sy, rect.width, rect.height, cam);
      cam.e += we - ne;
      cam.n += wn - nn;
    }
  }, { passive: false });

  canvas.addEventListener('mousedown', (ev) => {
    const rect = canvas.getBoundingClientRect();
    const sx = ev.clientX - rect.left, sy = ev.clientY - rect.top;
    const [we, wn] = screenToWorld(sx, sy, rect.width, rect.height, cam);

    const cur = snapBuf[snapBuf.length - 1]?.raw;
    if (ev.button === 0 && !rulerActive && !addWpMode && cur?.route_plan?.waypoints) {
      for (const wp of cur.route_plan.waypoints) {
        const [wx, wy] = worldToScreen(wp.e, wp.n, rect.width, rect.height, cam);
        if (Math.hypot(sx - wx, sy - wy) < 12) {
          dragWpId = wp.id;
          cam.dragging = true;
          cam.movedDuringDrag = false;
          return;
        }
      }
    }

    if (addWpMode) {
      postControl({ action: 'route_add_wp', e: we, n: wn, speed: currentPlannedSpeed });
      toggleAddWpMode();
      return;
    }

    if (rulerActive) {
      if (!rulerP1 || rulerP2) { rulerP1 = { e: we, n: wn }; rulerP2 = null; }
      else rulerP2 = { e: we, n: wn };
      return;
    }

    cam.dragging = true;
    cam.dragStartX = ev.clientX;
    cam.dragStartY = ev.clientY;
    cam.dragCamE = cam.e;
    cam.dragCamN = cam.n;
    cam.movedDuringDrag = false;
  });

  window.addEventListener('mousemove', (ev) => {
    const rect = canvas.getBoundingClientRect();
    const sx = ev.clientX - rect.left, sy = ev.clientY - rect.top;
    cursorWorld.inside = sx >= 0 && sy >= 0 && sx <= rect.width && sy <= rect.height;
    if (cursorWorld.inside) {
      const [we, wn] = screenToWorld(sx, sy, rect.width, rect.height, cam);
      cursorWorld.e = we;
      cursorWorld.n = wn;
      if (rulerActive && rulerP1 && !rulerP2) rulerP2 = { e: we, n: wn };
    }
    if (!cam.dragging) return;
    if (dragWpId !== null && cursorWorld.inside) {
      cam.movedDuringDrag = true;
      return;
    }
    const dx = ev.clientX - cam.dragStartX, dy = ev.clientY - cam.dragStartY;
    if (Math.hypot(dx, dy) > 4) {
      cam.movedDuringDrag = true;
      setFollowMode(false);
    }
    const ca = Math.cos(cam.angle), sa = Math.sin(cam.angle);
    const rx = -dx / cam.scale, ry = dy / cam.scale;
    cam.e = cam.dragCamE + rx * ca + ry * sa;
    cam.n = cam.dragCamN - rx * sa + ry * ca;
  });

  window.addEventListener('mouseup', (ev) => {
    const rect = canvas.getBoundingClientRect();
    if (dragWpId !== null) {
      const sx = ev.clientX - rect.left, sy = ev.clientY - rect.top;
      const [we, wn] = screenToWorld(sx, sy, rect.width, rect.height, cam);
      if (cam.movedDuringDrag) postControl({ action: 'route_move_wp', id: dragWpId, e: we, n: wn });
      dragWpId = null;
      cam.dragging = false;
      return;
    }
    if (cam.dragging && !cam.movedDuringDrag) {
      const sx = ev.clientX - rect.left, sy = ev.clientY - rect.top;
      if (sx >= 0 && sy >= 0 && sx <= rect.width && sy <= rect.height) pickTargetAt(sx, sy, rect.width, rect.height);
    }
    cam.dragging = false;
  });
}

function pickTargetAt(sx, sy, W, H) {
  const cur = snapBuf[snapBuf.length - 1]?.raw;
  if (!cur) return;
  let bestId = null, bestD = 20;
  for (const t of cur.targets || []) {
    const [tx, ty] = worldToScreen(t.e, t.n, W, H, cam);
    const d = Math.hypot(sx - tx, sy - ty);
    if (d < bestD) { bestD = d; bestId = t.id; }
  }
  if (bestId !== null) {
    selectedTargetId = bestId;
    renderEncounterPanel(cur);
  }
}

// ============================================================================
// High-Contrast Canvas 2D Maritime ECDIS/ARPA Renderer
// ============================================================================

function drawTrajectoryCurve(ctx, ox, oy, traj, col, width, dash, horizonLim, W, H, haloCol = null) {
  if (!traj || traj.length === 0) return;
  if (haloCol) {
    ctx.save();
    ctx.strokeStyle = haloCol;
    ctx.lineWidth = width + 2.2;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    if (dash) ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(ox, oy);
    for (let i = 0; i < traj.length; i++) {
      const p = traj[i];
      if (p.t > horizonLim) break;
      const [px, py] = worldToScreen(p.e, p.n, W, H, cam);
      ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.restore();
  }
  ctx.save();
  ctx.strokeStyle = col;
  ctx.lineWidth = width;
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';
  if (dash) ctx.setLineDash(dash);
  ctx.beginPath();
  ctx.moveTo(ox, oy);
  for (let i = 0; i < traj.length; i++) {
    const p = traj[i];
    if (p.t > horizonLim) break;
    const [px, py] = worldToScreen(p.e, p.n, W, H, cam);
    ctx.lineTo(px, py);
  }
  ctx.stroke();
  ctx.restore();
}

function chartPalette() {
  if (isNightMode) {
    return {
      sea: '#06080B', grid: 'rgba(116, 128, 142, 0.08)', gridText: 'rgba(116, 128, 142, 0.45)',
      ring: 'rgba(116, 128, 142, 0.14)', ownHalo: 'rgba(6, 8, 11, 0.90)',
      causal: '#A4B0BE', causalFill: 'rgba(164, 176, 190, 0.08)', causalStroke: 'rgba(164, 176, 190, 0.36)',
      e4: '#4A8E6E', route: 'rgba(169, 131, 60, 0.78)', routeDim: 'rgba(169, 131, 60, 0.35)',
      trail: 'rgba(76, 117, 158, 0.72)', accent: '#4C759E', ok: '#4A8E6E', warn: '#A9833C', crit: '#B34B4B',
    };
  }
  return {
    sea: '#0C1117', grid: 'rgba(155, 167, 181, 0.08)', gridText: 'rgba(155, 167, 181, 0.46)',
    ring: 'rgba(155, 167, 181, 0.14)', ownHalo: 'rgba(12, 17, 23, 0.92)',
    causal: '#E2E8F0', causalFill: 'rgba(226, 232, 240, 0.09)', causalStroke: 'rgba(226, 232, 240, 0.45)',
    e4: '#65B891', route: 'rgba(217, 170, 82, 0.85)', routeDim: 'rgba(217, 170, 82, 0.36)',
    trail: 'rgba(96, 148, 199, 0.76)', accent: '#6094C7', ok: '#65B891', warn: '#D9AA52', crit: '#DF6262',
  };
}

function drawTacticalScene(sample, dtFrameSec) {
  const canvas = document.getElementById('tacticalCanvas');
  if (!canvas) return;
  const W = canvas.clientWidth, H = canvas.clientHeight;
  if (W <= 10 || H <= 10) return;

  const dpr = Math.min(2, window.devicePixelRatio || 1);
  if (canvas.width !== Math.round(W * dpr) || canvas.height !== Math.round(H * dpr)) {
    canvas.width = Math.round(W * dpr);
    canvas.height = Math.round(H * dpr);
  }

  const ctx = canvas.getContext('2d');
  const pal = chartPalette();
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  labelBoxes.length = 0;

  const { raw, own, targets, syncState, ageMs, extrapSec } = sample;
  if (!cam.initialized) {
    cam.e = own.e;
    cam.n = own.n + 340;
    cam.initialized = true;
  }

  const damp = 1 - Math.exp(-8.0 * dtFrameSec);
  if (followOwn && !cam.dragging) {
    cam.e += (own.e - cam.e) * damp;
    cam.n += (own.n + 260 * Math.cos(own.psi) - cam.n) * damp;
  }
  const targetRot = getCanvasRotRad(own);
  cam.angle = lerpAngle(cam.angle, targetRot, damp);

  // 1. Sea Background & Subdued Adaptive Metric Grid
  ctx.fillStyle = pal.sea;
  ctx.fillRect(0, 0, W, H);

  const pxPerStepTarget = 105;
  const rawMeters = pxPerStepTarget / cam.scale;
  const pow10 = Math.pow(10, Math.floor(Math.log10(rawMeters)));
  const norm = rawMeters / pow10;
  const gridStep = (norm < 2 ? 1 : (norm < 5 ? 2 : 5)) * pow10;

  const c00 = screenToWorld(0, 0, W, H, cam);
  const c10 = screenToWorld(W, 0, W, H, cam);
  const c01 = screenToWorld(0, H, W, H, cam);
  const c11 = screenToWorld(W, H, W, H, cam);
  const minWE = Math.min(c00[0], c10[0], c01[0], c11[0]);
  const maxWE = Math.max(c00[0], c10[0], c01[0], c11[0]);
  const minWN = Math.min(c00[1], c10[1], c01[1], c11[1]);
  const maxWN = Math.max(c00[1], c10[1], c01[1], c11[1]);

  ctx.strokeStyle = pal.grid;
  ctx.lineWidth = 1;
  ctx.font = '10.5px "IBM Plex Mono", monospace';
  ctx.fillStyle = pal.gridText;

  const eStart = Math.floor(minWE / gridStep) * gridStep;
  for (let ge = eStart; ge <= maxWE; ge += gridStep) {
    const [x0, y0] = worldToScreen(ge, minWN, W, H, cam);
    const [x1, y1] = worldToScreen(ge, maxWN, W, H, cam);
    ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
    if (x0 > 35 && x0 < W - 45) ctx.fillText(`${Math.round(ge)}E`, x0 + 3, H - 12);
  }
  const nStart = Math.floor(minWN / gridStep) * gridStep;
  for (let gn = nStart; gn <= maxWN; gn += gridStep) {
    const [x0, y0] = worldToScreen(minWE, gn, W, H, cam);
    const [x1, y1] = worldToScreen(maxWE, gn, W, H, cam);
    ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
    if (y0 > 24 && y0 < H - 30) ctx.fillText(`${Math.round(gn)}N`, 8, y0 - 3);
  }

  // Ownship Range Rings (subtle neutral radar circles)
  const [ox, oy] = worldToScreen(own.e, own.n, W, H, cam);
  const ringMeters = useMaritimeUnits ? [926, 1852, 3704] : [500, 1000, 2000];
  ctx.strokeStyle = pal.ring;
  ctx.setLineDash([4, 6]);
  for (const rm of ringMeters) {
    const rr = rm * cam.scale;
    if (rr < 18 || rr > Math.max(W, H) * 1.4) continue;
    ctx.beginPath(); ctx.arc(ox, oy, rr, 0, Math.PI * 2); ctx.stroke();
    ctx.fillStyle = pal.gridText;
    ctx.fillText(useMaritimeUnits ? `${(rm / 1852).toFixed(1)} NM` : `${rm} m`, ox + 5, oy - rr + 12);
  }
  ctx.setLineDash([]);

  // Layer 0.5: Procedural World Corridors & Organic Polygon Hazard Zones
  if (layers.world) {
    ctx.save();
    ctx.font = '10px "IBM Plex Sans", sans-serif';
    for (const z of worldFeatures.zones || []) {
      const pts = z.pts || [];
      if (pts.length < 3) continue;
      const fillCol = z.type === 'SHOAL' ? 'rgba(223, 98, 98, 0.08)'
        : (z.type === 'ANCHORAGE' ? 'rgba(217, 170, 82, 0.07)' : 'rgba(96, 148, 199, 0.07)');
      const strCol = z.type === 'SHOAL' ? 'rgba(223, 98, 98, 0.36)'
        : (z.type === 'ANCHORAGE' ? 'rgba(217, 170, 82, 0.34)' : 'rgba(96, 148, 199, 0.34)');
      ctx.beginPath();
      for (let i = 0; i < pts.length; i++) {
        const [zx, zy] = worldToScreen(pts[i][0], pts[i][1], W, H, cam);
        if (i === 0) ctx.moveTo(zx, zy); else ctx.lineTo(zx, zy);
      }
      ctx.closePath();
      ctx.fillStyle = fillCol;
      ctx.fill();
      ctx.strokeStyle = strCol;
      ctx.lineWidth = 1.1;
      ctx.setLineDash([5, 4]);
      ctx.stroke();
      ctx.setLineDash([]);
      if (z.ce !== undefined) {
        const [cx, cy] = worldToScreen(z.ce, z.cn, W, H, cam);
        if (cx > 20 && cx < W - 40 && cy > 20 && cy < H - 20) {
          ctx.fillStyle = strCol;
          ctx.fillText(z.label || z.type, cx - 22, cy);
        }
      }
    }
    for (const c of worldFeatures.corridors || []) {
      const dE = c.e1 - c.e0, dN = c.n1 - c.n0;
      const len = Math.max(1.0, Math.hypot(dE, dN));
      const pE = dN / len, pN = -dE / len;
      const hw = c.half_width_m || 450;
      ctx.strokeStyle = 'rgba(101, 184, 145, 0.16)';
      ctx.lineWidth = 1;
      ctx.setLineDash([6, 8]);
      for (const sgn of [-1, 1]) {
        const [ax, ay] = worldToScreen(c.e0 + pE * hw * sgn, c.n0 + pN * hw * sgn, W, H, cam);
        const [bx, by] = worldToScreen(c.e1 + pE * hw * sgn, c.n1 + pN * hw * sgn, W, H, cam);
        ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
      }
      ctx.setLineDash([2, 10]);
      ctx.strokeStyle = 'rgba(101, 184, 145, 0.12)';
      const [cx0, cy0] = worldToScreen(c.e0, c.n0, W, H, cam);
      const [cx1, cy1] = worldToScreen(c.e1, c.n1, W, H, cam);
      ctx.beginPath(); ctx.moveTo(cx0, cy0); ctx.lineTo(cx1, cy1); ctx.stroke();
      const mx = 0.5 * (cx0 + cx1), my = 0.5 * (cy0 + cy1);
      if (mx > 30 && mx < W - 50 && my > 30 && my < H - 30) {
        ctx.fillStyle = 'rgba(101, 184, 145, 0.45)';
        ctx.fillText(c.label || 'TSS', mx + 4, my - 4);
      }
    }
    ctx.restore();
  }

  // Layer 1: Planned Voyage Route (drawn UNDER causal prediction so causal curve is always unmistakable)
  const rplan = raw.route_plan;
  const rprog = raw.route_progress;
  if (layers.route && rplan?.waypoints?.length >= 2) {
    const wps = rplan.waypoints;
    const legIdx = rprog?.active_leg_idx ?? 0;

    if (legIdx < wps.length - 1) {
      const wa = wps[legIdx], wb = wps[legIdx + 1];
      const dE = wb.e - wa.e, dN = wb.n - wa.n;
      const len = Math.max(1.0, Math.hypot(dE, dN));
      const pE = dN / len, pN = -dE / len;
      const xLim = wb.xtd_limit_m || 120;
      ctx.save();
      ctx.strokeStyle = 'rgba(217, 170, 82, 0.22)';
      ctx.lineWidth = 1;
      ctx.setLineDash([2, 6]);
      for (const sgn of [-1, 1]) {
        const [a0x, a0y] = worldToScreen(wa.e + pE * xLim * sgn, wa.n + pN * xLim * sgn, W, H, cam);
        const [b0x, b0y] = worldToScreen(wb.e + pE * xLim * sgn, wb.n + pN * xLim * sgn, W, H, cam);
        ctx.beginPath(); ctx.moveTo(a0x, a0y); ctx.lineTo(b0x, b0y); ctx.stroke();
      }
      ctx.restore();
    }

    for (let i = 0; i < wps.length - 1; i++) {
      const [ax, ay] = worldToScreen(wps[i].e, wps[i].n, W, H, cam);
      const [bx, by] = worldToScreen(wps[i + 1].e, wps[i + 1].n, W, H, cam);
      ctx.save();
      ctx.strokeStyle = (i === legIdx) ? pal.route : pal.routeDim;
      ctx.lineWidth = (i === legIdx) ? 1.8 : 1.1;
      ctx.setLineDash((i === legIdx) ? [10, 5] : [5, 5]);
      ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
      ctx.restore();
    }

    if (rprog?.wo_e !== undefined) {
      const [wox, woy] = worldToScreen(rprog.wo_e, rprog.wo_n, W, H, cam);
      ctx.save();
      ctx.strokeStyle = pal.warn;
      ctx.lineWidth = 1.3;
      ctx.strokeRect(wox - 4, woy - 4, 8, 8);
      ctx.restore();
    }

    ctx.font = '11px "IBM Plex Sans", sans-serif';
    for (let i = 0; i < wps.length; i++) {
      const wp = wps[i];
      const [wx, wy] = worldToScreen(wp.e, wp.n, W, H, cam);
      if (wx < -30 || wx > W + 30 || wy < -30 || wy > H + 30) continue;
      const isAct = (i === legIdx + 1) || (legIdx >= wps.length - 1 && i === wps.length - 1);
      ctx.save();
      ctx.strokeStyle = isAct ? pal.warn : pal.route;
      ctx.fillStyle = isAct ? pal.warn : pal.sea;
      ctx.lineWidth = 1.6;
      ctx.beginPath(); ctx.arc(wx, wy, isAct ? 4.5 : 3.5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      const lbl = wp.label || `WP${i}`;
      const lw = ctx.measureText(lbl).width + 6;
      if (!rectOverlaps(wx + 7, wy - 14, lw, 13)) {
        ctx.fillStyle = isAct ? pal.warn : pal.gridText;
        ctx.fillText(lbl, wx + 8, wy - 4);
      }
      ctx.restore();
    }
  }

  // Landmarks & RACONs
  ctx.font = '10.5px "IBM Plex Sans", sans-serif';
  for (const lm of raw.landmarks || []) {
    const [lx, ly] = worldToScreen(lm.e, lm.n, W, H, cam);
    if (lx < -40 || lx > W + 40 || ly < -40 || ly > H + 40) continue;
    ctx.strokeStyle = 'rgba(217, 170, 82, 0.45)';
    ctx.lineWidth = 1.1;
    ctx.beginPath(); ctx.moveTo(lx, ly - 5); ctx.lineTo(lx + 4, ly + 3); ctx.lineTo(lx - 4, ly + 3); ctx.closePath(); ctx.stroke();
    ctx.fillStyle = 'rgba(217, 170, 82, 0.72)';
    const ltxt = `${lm.label}`;
    if (!rectOverlaps(lx + 6, ly + 3, ctx.measureText(ltxt).width + 4, 12)) ctx.fillText(ltxt, lx + 7, ly + 4);
  }

  // Layer 2: Historical Tracks (strictly clean without jump chords)
  if (layers.trails && ownTrail.length > 1) {
    ctx.save();
    ctx.strokeStyle = pal.trail;
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    for (let i = 0; i < ownTrail.length; i++) {
      const [tx, ty] = worldToScreen(ownTrail[i].e, ownTrail[i].n, W, H, cam);
      if (i === 0) ctx.moveTo(tx, ty); else ctx.lineTo(tx, ty);
    }
    ctx.stroke();
    ctx.restore();
  }
  if (layers.truth && truthTrail.length > 1) {
    ctx.save();
    ctx.strokeStyle = 'rgba(101, 184, 145, 0.50)';
    ctx.setLineDash([3, 3]);
    ctx.lineWidth = 1.3;
    ctx.beginPath();
    for (let i = 0; i < truthTrail.length; i++) {
      const [tx, ty] = worldToScreen(truthTrail[i].e, truthTrail[i].n, W, H, cam);
      if (i === 0) ctx.moveTo(tx, ty); else ctx.lineTo(tx, ty);
    }
    ctx.stroke();
    ctx.restore();
  }

  // Ownship safety domain + instantaneous DO-EKF 1σ/2σ estimation uncertainty circle
  ctx.save();
  ctx.translate(ox, oy);
  ctx.rotate(own.psi + cam.angle);
  ctx.strokeStyle = 'rgba(155, 167, 181, 0.25)';
  ctx.setLineDash([3, 5]);
  ctx.lineWidth = 1.0;
  ctx.beginPath();
  ctx.ellipse(0, -40 * cam.scale, 40 * cam.scale, 120 * cam.scale, 0, 0, Math.PI * 2);
  ctx.stroke();
  ctx.restore();

  if (layers.ellipses && own.pos_std_m > 0) {
    const gnssDenied = raw.sensor_health?.gnss_denied_mode || raw.sensor_health?.gnss_corrupted_active;
    const estSig = Math.max(2, own.pos_std_m * (confMode === '2sigma' ? 2.0 : 1.0) * cam.scale);
    ctx.save();
    ctx.strokeStyle = gnssDenied ? pal.warn : pal.ok;
    ctx.fillStyle = gnssDenied ? 'rgba(217, 170, 82, 0.14)' : 'rgba(101, 184, 145, 0.10)';
    ctx.lineWidth = 1.2;
    ctx.setLineDash([2, 2]);
    ctx.beginPath(); ctx.arc(ox, oy, estSig, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    ctx.restore();
  }

  // Layer 3 & 4: Selectable Comparison Models & Opt-In E4 Plan-Conditioned Preview
  const ly = own.layers || {};
  if (layers.cv && ly.cv) drawTrajectoryCurve(ctx, ox, oy, ly.cv, '#788493', 1.3, [3, 4], horizonLimit, W, H);
  if (layers.ctrv && ly.ctrv) drawTrajectoryCurve(ctx, ox, oy, ly.ctrv, pal.warn, 1.5, [6, 3], horizonLimit, W, H);
  if (layers.physics && ly.physics) drawTrajectoryCurve(ctx, ox, oy, ly.physics, pal.ok, 1.7, [8, 3], horizonLimit, W, H);
  if (layers.plan_cond && ly.plan_cond && raw.plan_cond_preview_enabled !== false) {
    drawTrajectoryCurve(ctx, ox, oy, ly.plan_cond, pal.e4, 1.9, [5, 4], horizonLimit, W, H, pal.ownHalo);
  }

  // Layer 5: Primary Unmodified Causal Trajectory Prediction (ALWAYS drawn ABOVE Route!)
  const traj = (own.prediction_valid !== false && !raw.stale_output) ? (own.trajectory || []) : [];
  if (layers.hybrid && traj.length > 0) {
    const fallbackActive = (own.validity_bits & (1 << 4)) !== 0 || own.ood_abstain || (own.model_tier && !own.model_tier.includes('TIER4'));
    if (layers.ellipses) {
      const confMult = confMode === '1sigma' ? 0.92 : (confMode === '2sigma' ? 1.85 : 1.0);
      for (let i = 0; i < traj.length; i++) {
        const p = traj[i];
        if (p.t > horizonLimit) continue;
        if (p.t === 15 || p.t === 30 || p.t === 60 || p.t === 120) {
          const [ex, ey] = worldToScreen(p.e, p.n, W, H, cam);
          let rx = Math.max(2, (p.b || 6) * cam.scale);
          let ry = Math.max(2, (p.a || 6) * cam.scale);
          if (confMode !== 'p3' && p.p3 > 0.1) { rx = (rx / p.p3) * confMult; ry = (ry / p.p3) * confMult; }
          ctx.save();
          ctx.translate(ex, ey);
          ctx.rotate((p.ang || 0) + cam.angle);
          ctx.fillStyle = fallbackActive ? 'rgba(217, 170, 82, 0.12)' : pal.causalFill;
          ctx.strokeStyle = fallbackActive ? 'rgba(217, 170, 82, 0.52)' : pal.causalStroke;
          ctx.lineWidth = 1.05;
          ctx.beginPath(); ctx.ellipse(0, 0, rx, ry, 0, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
          ctx.restore();
        }
      }
    }

    const priCol = fallbackActive ? pal.warn : pal.causal;
    drawTrajectoryCurve(ctx, ox, oy, traj, priCol, 2.4, null, horizonLimit, W, H, pal.ownHalo);

    ctx.font = '600 11px "IBM Plex Sans", sans-serif';
    for (let i = 0; i < traj.length; i++) {
      const p = traj[i];
      if (p.t > horizonLimit) continue;
      if (p.t === 15 || p.t === 30 || p.t === 60 || p.t === 120) {
        const [ex, ey] = worldToScreen(p.e, p.n, W, H, cam);
        ctx.fillStyle = pal.ownHalo;
        ctx.fillRect(ex - 4.5, ey - 4.5, 9, 9);
        ctx.fillStyle = priCol;
        ctx.beginPath();
        ctx.moveTo(ex, ey - 4.2); ctx.lineTo(ex + 4.2, ey); ctx.lineTo(ex, ey + 4.2); ctx.lineTo(ex - 4.2, ey); ctx.closePath();
        ctx.fill();
        const tag = `${p.t}s`;
        if (!rectOverlaps(ex + 6, ey - 8, 24, 12)) {
          ctx.strokeStyle = pal.ownHalo;
          ctx.lineWidth = 3;
          ctx.strokeText(tag, ex + 7, ey + 3);
          ctx.fillStyle = priCol;
          ctx.fillText(tag, ex + 7, ey + 3);
        }
      }
    }
  }

  // Layer 6: HELMFISH Escape Corridors, Alternatives & Strategic Avoidance Candidate Path
  const exp = raw.experimental_plan;
  if (exp?.enabled && raw.nav_mode === 'EXPERIMENTAL_AVOIDANCE') {
    if (layers.corridors && Array.isArray(exp.corridors)) {
      for (const corr of exp.corridors) {
        const ang = (corr.abs_bearing_rad ?? 0) + cam.angle;
        const hw = Math.max(0.08, ((corr.width_deg ?? 10) * 0.5) * Math.PI / 180);
        const radPx = Math.min(260, Math.max(70, (corr.clear_dist_m ?? 400) * cam.scale * 0.65));
        ctx.save();
        ctx.translate(ox, oy);
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.arc(0, 0, radPx, ang - hw - Math.PI * 0.5, ang + hw - Math.PI * 0.5);
        ctx.closePath();
        ctx.fillStyle = corr.selected ? 'rgba(101, 184, 145, 0.20)' : (corr.reachable ? 'rgba(65, 165, 195, 0.10)' : 'rgba(190, 90, 90, 0.08)');
        ctx.fill();
        ctx.strokeStyle = corr.selected ? 'rgba(101, 184, 145, 0.65)' : 'rgba(65, 165, 195, 0.35)';
        ctx.lineWidth = 1;
        ctx.stroke();
        const lx = Math.sin(ang) * (radPx + 8), ly = -Math.cos(ang) * (radPx + 8);
        ctx.fillStyle = corr.selected ? '#65B891' : '#7CA6BD';
        ctx.font = '9.5px "IBM Plex Mono", monospace';
        ctx.fillText(`C ${Math.round(corr.clear_dist_m)}m (${Math.round(corr.start_t_s)}-${Math.round(corr.open_until_s)}s)`, lx, ly);
        ctx.restore();
      }
    }
    if (layers.alt_plans && Array.isArray(exp.alt_plans)) {
      for (let ai = 0; ai < exp.alt_plans.length; ai++) {
        const ap = exp.alt_plans[ai];
        if (!ap.trajectory?.length) continue;
        ctx.save();
        ctx.strokeStyle = ai === 0 ? 'rgba(130, 165, 225, 0.65)' : 'rgba(165, 145, 210, 0.45)';
        ctx.lineWidth = 1.25;
        ctx.setLineDash([2, 4]);
        ctx.beginPath();
        ctx.moveTo(ox, oy);
        for (const pt of ap.trajectory) {
          const [cx, cy] = worldToScreen(pt.e, pt.n, W, H, cam);
          ctx.lineTo(cx, cy);
        }
        ctx.stroke();
        const lp = ap.trajectory[ap.trajectory.length - 1];
        const [lx, ly] = worldToScreen(lp.e, lp.n, W, H, cam);
        ctx.fillStyle = 'rgba(155, 185, 235, 0.85)';
        ctx.font = '9.5px "IBM Plex Mono", monospace';
        ctx.fillText(`Alt${ai + 1}: ${ap.pv_short || ''}`, lx + 5, ly);
        ctx.restore();
      }
    }
  }
  if (exp?.enabled && exp.trajectory?.length > 0 && raw.nav_mode === 'EXPERIMENTAL_AVOIDANCE') {
    const expCol = exp.emergency_action_active ? pal.warn : (exp.infeasible ? pal.crit : '#C97A9E');
    const extCol = exp.emergency_action_active ? pal.warn : (exp.infeasible ? pal.crit : '#65B891');
    const nearPts = exp.trajectory.filter(p => p.t <= 120.5);
    const farPts = exp.trajectory.filter(p => p.t >= 119.5);
    if (nearPts.length > 0) {
      ctx.save();
      ctx.strokeStyle = expCol;
      ctx.lineWidth = 2.0;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.moveTo(ox, oy);
      for (const cp of nearPts) {
        const [cx, cy] = worldToScreen(cp.e, cp.n, W, H, cam);
        ctx.lineTo(cx, cy);
      }
      ctx.stroke();
      ctx.restore();
      const bPt = nearPts[nearPts.length - 1];
      const [bx, by] = worldToScreen(bPt.e, bPt.n, W, H, cam);
      ctx.fillStyle = expCol;
      ctx.fillRect(bx - 3, by - 3, 6, 6);
      ctx.font = '10px "IBM Plex Mono", monospace';
      ctx.fillText('120s boundary', bx + 6, by + 3);
    }
    if (farPts.length > 1) {
      ctx.save();
      ctx.strokeStyle = extCol;
      ctx.lineWidth = 1.4;
      ctx.setLineDash([2, 5]);
      ctx.beginPath();
      for (let fi = 0; fi < farPts.length; fi++) {
        const [cx, cy] = worldToScreen(farPts[fi].e, farPts[fi].n, W, H, cam);
        if (fi === 0) ctx.moveTo(cx, cy); else ctx.lineTo(cx, cy);
      }
      ctx.stroke();
      ctx.restore();
    }
    const lastCp = exp.trajectory[exp.trajectory.length - 1];
    const [lcx, lcy] = worldToScreen(lastCp.e, lastCp.n, W, H, cam);
    ctx.fillStyle = farPts.length > 1 ? extCol : expCol;
    ctx.font = '600 10.5px "IBM Plex Sans", sans-serif';
    ctx.fillText(
      exp.emergency_action_active
        ? `EMERGENCY MIN-RISK (${exp.course_offset_deg > 0 ? '+' : ''}${Math.round(exp.course_offset_deg)}° @ ${fmtSpeed(exp.cmd_speed_mps)})`
        : (exp.infeasible ? 'UNRESOLVED' : `HELMFISH [${exp.state || 'PLAN'}] ${exp.course_offset_deg > 0 ? '+' : ''}${Math.round(exp.course_offset_deg)}°`),
      lcx + 6, lcy
    );
    if ((exp.state === 'RECOVER' || exp.state === 'CLEAR' || exp.returning_to_route) &&
        Number.isFinite(exp.intercept_e_m) && Number.isFinite(exp.intercept_n_m)) {
      const [ix, iy] = worldToScreen(exp.intercept_e_m, exp.intercept_n_m, W, H, cam);
      ctx.save();
      ctx.strokeStyle = '#65B891';
      ctx.lineWidth = 1.4;
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      ctx.moveTo(ox, oy);
      ctx.lineTo(ix, iy);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.moveTo(ix, iy - 5); ctx.lineTo(ix + 5, iy);
      ctx.lineTo(ix, iy + 5); ctx.lineTo(ix - 5, iy);
      ctx.closePath();
      ctx.stroke();
      ctx.fillStyle = '#65B891';
      ctx.font = '9.5px "IBM Plex Mono", monospace';
      ctx.fillText('REC_INT', ix + 7, iy + 3);
      ctx.restore();
    }
  }

  // Layer 7: Raw GNSS Fix & Ground Truth Overlay
  if (layers.raw_gnss && own.raw_gnss?.valid) {
    const [gx, gy] = worldToScreen(own.raw_gnss.e, own.raw_gnss.n, W, H, cam);
    ctx.strokeStyle = pal.warn;
    ctx.lineWidth = 1.3;
    ctx.beginPath(); ctx.moveTo(gx - 4, gy - 4); ctx.lineTo(gx + 4, gy + 4); ctx.moveTo(gx + 4, gy - 4); ctx.lineTo(gx - 4, gy + 4); ctx.stroke();
  }
  if (layers.truth && own.truth) {
    const [tx, ty] = worldToScreen(own.truth.e, own.truth.n, W, H, cam);
    ctx.save();
    ctx.translate(tx, ty); ctx.rotate(own.truth.psi + cam.angle);
    ctx.strokeStyle = pal.ok; ctx.lineWidth = 1.3;
    ctx.beginPath(); ctx.moveTo(0, -10); ctx.lineTo(5, 8); ctx.lineTo(-5, 8); ctx.closePath(); ctx.stroke();
    ctx.restore();
  }

  // Layer 8: Ownship Symbol (clean vessel icon + heading vector)
  ctx.save();
  ctx.translate(ox, oy);
  ctx.rotate(own.psi + cam.angle);
  ctx.fillStyle = pal.causal;
  ctx.strokeStyle = pal.ownHalo;
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  ctx.moveTo(0, -13); ctx.lineTo(6.5, 4); ctx.lineTo(4.5, 10); ctx.lineTo(-4.5, 10); ctx.lineTo(-6.5, 4);
  ctx.closePath();
  ctx.fill(); ctx.stroke();
  ctx.strokeStyle = pal.causal;
  ctx.lineWidth = 1.3;
  ctx.beginPath(); ctx.moveTo(0, -13); ctx.lineTo(0, -28); ctx.stroke();
  ctx.restore();

  // Layer 8.5: Shadow Clone Regional Background Mesh (<= 512 distant vessels outside top 256 tracked window)
  const bgList = raw.bg_markers || [];
  if (layers.bg_traffic && bgList.length > 0) {
    ctx.save();
    for (let bi = 0; bi < bgList.length; bi++) {
      const m = bgList[bi];
      const [bx, by] = worldToScreen(m[0], m[1], W, H, cam);
      if (bx < -12 || bx > W + 12 || by < -12 || by > H + 12) continue;
      ctx.save();
      ctx.translate(bx, by);
      ctx.rotate((m[2] ?? 0) + cam.angle);
      ctx.fillStyle = m[4] ? '#E09145' : '#536579';
      ctx.beginPath();
      ctx.moveTo(0, -4.2); ctx.lineTo(2.8, 3.2); ctx.lineTo(-2.8, 3.2); ctx.closePath();
      ctx.fill();
      ctx.restore();
    }
    ctx.restore();
  }

  // Traffic Vessels: Priority-ordered, frustum-culled, decluttered for 256+ vessels
  const prio = { CRITICAL: 3, HIGH: 2, MODERATE: 1, LOW: 0 };
  const sortedTargets = [...targets].sort((a, b) => {
    if (a.id === selectedTargetId) return 1;
    if (b.id === selectedTargetId) return -1;
    return (prio[a.risk_tier] || 0) - (prio[b.risk_tier] || 0);
  });

  const denseTraffic = sortedTargets.length > 32;
  ctx.font = '10.5px "IBM Plex Sans", sans-serif';
  for (const t of sortedTargets) {
    const [tx, ty] = worldToScreen(t.e, t.n, W, H, cam);
    if (tx < -45 || tx > W + 45 || ty < -45 || ty > H + 45) continue;

    const isSel = t.id === selectedTargetId;
    const isCrit = t.risk_tier === 'CRITICAL';
    const isHigh = t.risk_tier === 'HIGH';
    const col = isCrit ? pal.crit : (isHigh ? pal.warn : (t.risk_tier === 'MODERATE' ? pal.accent : '#788493'));

    // Predicted target curve (only show for CRITICAL/HIGH/Selected or sparse traffic to eliminate spaghetti in 128 mode)
    const showTgtPred = !t.is_stress && t.trajectory?.length > 0 && (!denseTraffic || isCrit || isHigh || isSel);
    if (showTgtPred) {
      drawTrajectoryCurve(ctx, tx, ty, t.trajectory, col, isSel ? 1.8 : 1.15, [4, 4], horizonLimit, W, H);
    }

    // AIS CPA marker for selected threat
    if (isSel && t.own_cpa_e !== undefined && t.tgt_cpa_e !== undefined) {
      const [c1x, c1y] = worldToScreen(t.own_cpa_e, t.own_cpa_n, W, H, cam);
      const [c2x, c2y] = worldToScreen(t.tgt_cpa_e, t.tgt_cpa_n, W, H, cam);
      ctx.save();
      ctx.strokeStyle = col;
      ctx.setLineDash([2, 3]);
      ctx.lineWidth = 1.1;
      ctx.beginPath(); ctx.moveTo(c1x, c1y); ctx.lineTo(c2x, c2y); ctx.stroke();
      ctx.restore();
    }

    // Shape-based accessibility marker (color is NEVER the sole threat signal)
    if (isCrit) {
      ctx.strokeStyle = col;
      ctx.lineWidth = 1.3;
      ctx.beginPath();
      ctx.moveTo(tx, ty - 13); ctx.lineTo(tx + 13, ty); ctx.lineTo(tx, ty + 13); ctx.lineTo(tx - 13, ty); ctx.closePath();
      ctx.stroke();
    } else if (isHigh) {
      ctx.strokeStyle = col;
      ctx.lineWidth = 1.1;
      ctx.strokeRect(tx - 9, ty - 9, 18, 18);
    }
    if (isSel) {
      ctx.strokeStyle = pal.causal;
      ctx.lineWidth = 1.3;
      ctx.beginPath(); ctx.arc(tx, ty, 15, 0, Math.PI * 2); ctx.stroke();
    }

    // Hull & velocity vector
    ctx.save();
    ctx.translate(tx, ty);
    ctx.rotate((t.psi ?? 0) + cam.angle);
    ctx.fillStyle = col;
    ctx.strokeStyle = pal.ownHalo;
    ctx.lineWidth = 1.2;
    const sz = denseTraffic && !isCrit && !isHigh && !isSel ? 5.5 : 8;
    ctx.beginPath(); ctx.moveTo(0, -sz * 1.25); ctx.lineTo(sz * 0.72, sz * 0.85); ctx.lineTo(-sz * 0.72, sz * 0.85); ctx.closePath();
    ctx.fill(); ctx.stroke();
    ctx.strokeStyle = col;
    ctx.beginPath(); ctx.moveTo(0, -sz * 1.25); ctx.lineTo(0, -sz * 1.25 - Math.min(18, (t.sog || 0) * 1.8)); ctx.stroke();
    ctx.restore();

    // Zoom-dependent collision-free labels
    const allowLbl = isSel || isCrit || isHigh || (!denseTraffic) || (cam.scale > 0.35 && t.range_m < 1400);
    if (allowLbl && !t.is_stress) {
      const prefix = isCrit ? '◆ ' : (isHigh ? '□ ' : '');
      const lbl = `${prefix}${t.name}` + (t.nonlinear_cpa_m !== undefined && (isCrit || isHigh || isSel) ? ` (${Math.round(t.nonlinear_cpa_m)}m)` : '');
      const lw = ctx.measureText(lbl).width + 6;
      if (!rectOverlaps(tx + 11, ty - 11, lw, 13)) {
        ctx.fillStyle = col;
        ctx.fillText(lbl, tx + 11, ty);
      }
    }
  }

  // Ruler measurement
  if (rulerActive && rulerP1 && rulerP2) {
    const [r1x, r1y] = worldToScreen(rulerP1.e, rulerP1.n, W, H, cam);
    const [r2x, r2y] = worldToScreen(rulerP2.e, rulerP2.n, W, H, cam);
    const d = Math.hypot(rulerP2.e - rulerP1.e, rulerP2.n - rulerP1.n);
    const b = degTrue(Math.atan2(rulerP2.e - rulerP1.e, rulerP2.n - rulerP1.n));
    ctx.strokeStyle = pal.warn;
    ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(r1x, r1y); ctx.lineTo(r2x, r2y); ctx.stroke();
    ctx.fillStyle = pal.warn;
    ctx.font = '600 11px "IBM Plex Mono", monospace';
    ctx.fillText(`${b} / ${fmtDistShort(d)}`, (r1x + r2x) * 0.5 + 8, (r1y + r2y) * 0.5 - 6);
  }

  // Top-left & Top-right HUD Readouts
  const visTxt = raw.visibility === 'RESTRICTED_VISIBILITY' ? 'Restricted (R19)' : 'In sight';
  setText('hudTopLeft',
    `Mode: ${raw.operational_mode} | ${raw.ownship.executed_model || raw.ownship.model_tier} | ${visTxt} | Sync: ${syncState.toUpperCase()} (${Math.round(ageMs)} ms${extrapSec > 0.05 ? ` +${extrapSec.toFixed(2)}s` : ''})` +
    (modelTransitionMsg && performance.now() < modelTransitionUntilMs ? ` | ${modelTransitionMsg}` : '')
  );
  if (cursorWorld.inside) {
    const dCur = Math.hypot(cursorWorld.e - own.e, cursorWorld.n - own.n);
    const brgCur = degTrue(Math.atan2(cursorWorld.e - own.e, cursorWorld.n - own.n));
    setText('hudCursorReadout', `${Math.round(cursorWorld.e)}E, ${Math.round(cursorWorld.n)}N | BRG ${brgCur} RNG ${fmtDistShort(dCur)}`);
  }

  if (showMinimap) drawMinimap(ctx, W, H, own, targets, rplan, pal);
}

function drawMinimap(ctx, W, H, own, targets, rplan, pal) {
  const mw = 132, mh = 104, mx = W - mw - 10, my = H - mh - 10;
  ctx.save();
  ctx.fillStyle = isNightMode ? 'rgba(9, 11, 14, 0.88)' : 'rgba(17, 20, 24, 0.86)';
  ctx.strokeStyle = '#303842';
  ctx.lineWidth = 1;
  ctx.fillRect(mx, my, mw, mh);
  ctx.strokeRect(mx, my, mw, mh);

  const halfSpan = 4200;
  const toMini = (e, n) => [
    mx + mw * 0.5 + ((e - own.e) / (halfSpan * 2)) * mw,
    my + mh * 0.5 - ((n - own.n) / (halfSpan * 2)) * mh,
  ];

  ctx.beginPath(); ctx.rect(mx + 1, my + 1, mw - 2, mh - 2); ctx.clip();
  const wps = rplan?.waypoints || [];
  if (wps.length >= 2) {
    ctx.strokeStyle = pal.routeDim;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let i = 0; i < wps.length; i++) {
      const [px, py] = toMini(wps[i].e, wps[i].n);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }
    ctx.stroke();
  }
  for (const t of targets) {
    const [tx, ty] = toMini(t.e, t.n);
    ctx.fillStyle = t.risk_tier === 'CRITICAL' ? pal.crit : (t.risk_tier === 'HIGH' ? pal.warn : '#788493');
    ctx.fillRect(tx - 1.5, ty - 1.5, 3, 3);
  }
  ctx.fillStyle = pal.causal;
  ctx.fillRect(mx + mw * 0.5 - 2, my + mh * 0.5 - 2, 4, 4);
  ctx.restore();
}

// ============================================================================
// DOM Panels, Provenance, Traffic Matrix & COLREG Inspector Updates
// ============================================================================

function updateDomPanels(state) {
  const own = state.ownship || {};
  const sh = state.sensor_health || {};
  const fc = state.fault_controls || {};
  const rp = state.route_progress || {};

  setText('platformBadge', state.genuine_qnx ? 'QNX Neutrino 8.0 target' : `Host IPC (${state.runtime_platform || 'desktop'})`);
  setText('lblSimClock', `t=${(state.sim_time_s ?? 0).toFixed(1)} s`);
  setText('kvSogCog', `${fmtSpeed(own.sog)} / ${degTrue(own.cog ?? own.psi ?? 0)}`);
  setText('kvHdgRot', `${degTrue(own.psi ?? 0)} / ${((own.r ?? 0) * 180 / Math.PI).toFixed(2)}°/s`);
  setText('kvUv', `${(own.u ?? 0).toFixed(2)} / ${(own.v ?? 0).toFixed(2)} m/s`);
  setText('kvCtrl', `${(((own.az_l ?? 0) * 180) / Math.PI).toFixed(1)}° / ${(own.rps ?? 0).toFixed(1)} rps`);
  setText('lblEstUnc', `σ=${(own.pos_std_m ?? 0).toFixed(1)} m`);

  // Steering intent readout from C4_event_head_tcn
  const si = own.steering_intent;
  if (si?.valid) {
    const dir = si.dir_stbd_prob > Math.max(si.dir_port_prob, si.dir_steady_prob) ? 'Starboard'
      : (si.dir_port_prob > Math.max(si.dir_stbd_prob, si.dir_steady_prob) ? 'Port' : 'Steady');
    if (si.onset_prob >= 0.45 && dir !== 'Steady') {
      setText('lblSteeringIntent', `${dir} ~${Math.round(Math.abs(si.magnitude_deg))}° in ${Math.round(si.time_to_onset_s)}s (${Math.round(si.onset_prob * 100)}%)`);
    } else {
      setText('lblSteeringIntent', `Steady hold (${Math.round(si.dir_steady_prob * 100)}%)`);
    }
  } else {
    setText('lblSteeringIntent', 'Fallback kinematic');
  }

  // HELMFISH multi-stage strategic inspector + engineering diagnostics
  const exp = state.experimental_plan;
  if (state.nav_mode === 'EXPERIMENTAL_AVOIDANCE' && exp) {
    if (exp.emergency_action_active) setText('lblAvoidanceBrief', `Emergency min-risk (#${exp.blocking_target_id}), ${exp.course_offset_deg > 0 ? '+' : ''}${Math.round(exp.course_offset_deg)}° @ ${fmtSpeed(exp.cmd_speed_mps)}`);
    else if (exp.infeasible) setText('lblAvoidanceBrief', `Unresolved (ID=${exp.blocking_target_id}), slow ${fmtSpeed(exp.cmd_speed_mps)}`);
    else if (exp.manoeuvre_active) setText('lblAvoidanceBrief', `HELMFISH [${exp.state}] S${(exp.current_segment_idx ?? 0) + 1}/${exp.segment_count ?? 1} ${exp.course_offset_deg > 0 ? '+' : ''}${Math.round(exp.course_offset_deg)}°`);
    else setText('lblAvoidanceBrief', rp.returning_to_route ? `[${exp.state}] Returning to leg` : `[${exp.state || 'MONITOR'}] On planned track`);
  } else if (state.nav_mode === 'SCRIPTED_ENCOUNTER') {
    setText('lblAvoidanceBrief', 'Scripted trial open-loop');
  } else {
    setText('lblAvoidanceBrief', 'Open-loop voyage track');
  }

  const stName = exp?.state || 'MONITOR';
  const stPill = document.getElementById('stratStatePill');
  if (stPill) {
    stPill.textContent = exp?.emergency_action_active ? 'EMERG_RISK' : (exp?.infeasible ? 'UNRESOLVED' : stName);
    stPill.className = 's-badge ' + (exp?.infeasible ? 'crit' : ((stName === 'COMMIT' || stName === 'EXECUTE' || stName === 'VERIFY' || stName === 'PLAN') ? 'warn' : 'ok'));
  }
  const hw = state.helmfish;
  const profStr = hw?.effective_profile ?? (exp?.enabled ? (exp.snapshot_valid ? exp.search_profile : 'WAITING') : 'DISABLED');
  setText('hfProfileBadge', `HELMFISH · ${profStr}`);
  const ageStr = exp?.incumbent_age_s > 0 ? ` (${Math.round(exp.incumbent_age_s)}s)` : '';
  setText('stratPlanMeta', `P#${exp?.plan_generation ?? exp?.plan_id ?? 0}${ageStr} | R${exp?.replan_count ?? 0} S${exp?.plan_switch_count ?? 0}${exp?.corridor_exceeded ? ' · CORR!' : ''}`);
  setText('stratNoActCpa', exp?.no_action_cpa_m !== undefined && exp.no_action_cpa_m < 1e6 ? `${Math.round(exp.no_action_cpa_m)}m` : '--');
  const cpaStr = exp?.min_cpa_m !== undefined && exp.min_cpa_m < 1e6 ? `${Math.round(exp.min_cpa_m)}` : '--';
  const hullStr = exp?.min_hull_clearance_m !== undefined && exp.min_hull_clearance_m < 1e6 ? `${Math.round(exp.min_hull_clearance_m)}` : '--';
  setText('stratBestCpa', `${cpaStr} / ${hullStr}m`);
  setText('stratWorstHypCpa', `D${exp?.completed_depth ?? 1}/${exp?.requested_depth ?? 3} · B${exp?.beam_width_used ?? 10}`);
  const freePct = Math.round((exp?.remaining_manoeuvrability ?? 1) * 100);
  setText('stratSearchPerf', `${exp?.escape_corridor_count ?? 0} · ${freePct}%`);
  setText('stratReasonLine', `${exp?.termination_reason || exp?.replan_reason || 'NO_ACTION_SAFE'} (${Math.round(exp?.search_us ?? 0)}us)`);
  setText('stratDiagLine', exp?.diagnostic_text || 'Normal route monitoring');
  setText('stratPvLine', exp?.pv_text || exp?.summary || 'PV: Hold planned route');
  setText('stratSegBadge', `Seg ${(exp?.current_segment_idx ?? 0) + 1}/${exp?.segment_count ?? 1} (${Math.round(exp?.segment_remaining_s ?? 0)}s)`);

  // Right Engineering HELMFISH panel
  setText('hfEngProfBadge', profStr);
  setText('hfEngRequest', hw ? `${hw.requested_profile} / ${hw.effective_search_profile}` : '--');
  const plannerLabel = hw?.enabled ? 'Enabled' : (profStr === 'DISABLED' ? 'Disabled' : 'Waiting');
  const ecoLabel = !hw?.eco_requested ? 'Off' : hw.eco_active ? 'Active' : hw.eco_eligible ? 'Eligible' : 'Standby';
  setText('hfEngEcoState', `${plannerLabel} / ${ecoLabel}`);
  setText('hfEngEcoReason', hw ? `${hw.reason} / ${hw.last_transition}` : '--');
  setText('hfEngEcoSearches', `${hw?.searches_executed ?? 0} / ${hw?.searches_avoided ?? 0}`);
  setText('hfEngEcoReuse', `${hw?.plan_reuses ?? 0} / ${hw?.plan_invalidations ?? 0} / ${hw?.safety_overrides ?? 0}`);
  setText('hfEngEcoWall', hw?.searches_executed ? `${fmtUs(hw.last_execution_us)} / ${fmtUs(hw.p95_execution_us)}` : '--');
  setText('hfEngEcoCpu', hw?.planner_cpu_ms != null
    ? `${hw.planner_cpu_ms.toFixed(1)} ms / ${hw.eco_gate_cpu_ms != null ? hw.eco_gate_cpu_ms.toFixed(1) + ' ms' : '--'}` : '--');
  setText('hfEngEcoDelta', hw?.sampled_cpu_delta_cycles != null
    ? `${Math.round(hw.sampled_cpu_delta_cycles).toLocaleString()} cycles per sampled check`
    : (hw?.sampled_cpu_delta_us != null ? `${Math.round(hw.sampled_cpu_delta_us)} µs per sampled check` : '--'));
  setText('hfEngTerm', `${exp?.termination_reason || 'NO_ACTION_SAFE'}${exp?.search_budget_exhausted ? ' (BUDGET)' : ''}`);
  setText('hfEngDepthBeam', `${exp?.completed_depth ?? 1}/${exp?.requested_depth ?? 3} · L${exp?.refinement_level ?? 0} · B${exp?.beam_width_used ?? 10}`);
  setText('hfEngCands', `${exp?.candidates_generated ?? 0} / ${exp?.candidates_rejected ?? 0} (${exp?.completed_rollouts ?? 0} roll)`);
  setText('hfEngBudget', `${Math.round(exp?.search_us ?? 0)} / ${Math.round(exp?.search_budget_us ?? 6500)} us`);
  setText('hfEngTgtsCorrs', `${exp?.relevant_target_count ?? 0} / ${exp?.escape_corridor_count ?? 0}`);
  setText('hfEngFreeEntrap', `${freePct}% / ${Math.round((exp?.entrapment_risk ?? 0) * 100)}%`);
  setText('hfEngHullSec', `${hullStr}m / ${(exp?.secondary_risk_score ?? 0).toFixed(2)}`);
  const hdgModeShort = (exp?.heading_mode || 'DYNAMIC_ROUTE_LOS').replace('DYNAMIC_ROUTE_', 'DYN_');
  setText('hfEngHdgRec', `${hdgModeShort} · ${exp?.recovery_feasible === false ? 'DEFER' : 'OK'}`);
  setText('hfEngRouteRec', `${Math.round(exp?.max_route_deviation_m ?? 0)}m / ${Math.round(exp?.expected_recovery_time_s ?? 0)}s`);
  const chCount = exp?.challenger_count ?? 0;
  const bestChScore = chCount > 0 ? `${exp.best_challenger_score.toFixed(2)} (${exp.best_challenger_offset_deg >= 0 ? '+' : ''}${Math.round(exp.best_challenger_offset_deg)}°)` : '--';
  setText('hfEngScores', `${(exp?.incumbent_score ?? 0).toFixed(2)} / ${bestChScore}`);
  const se = exp?.strategy_evals || {};
  setText('hfEngEffort', `${chCount} · ${se.course ?? 0}/${se.speed ?? 0}/${se.multistage ?? 0}/${se.recovery ?? 0}/${se.nominal ?? 0}`);
  setText('hfEngChReason', `${exp?.safety_margin_satisfied === false ? 'BREACH' : 'SAFE'} · ${exp?.challenger_reason || 'NONE'}`);
  setText('hfEngMaintReason', exp?.maintain_reason || 'HOLD_INCUMBENT');
  const segList = Array.isArray(exp?.segments) ? exp.segments : [];
  if (segList.length > 0) {
    setText('hfEngSegList', segList.map((s, idx) =>
      `S${idx + 1}:${s.course_offset_deg >= 0 ? '+' : ''}${Math.round(s.course_offset_deg)}°[${(s.heading_mode || 'ABS').replace('DYNAMIC_ROUTE_', '').slice(0, 4)}]@${fmtSpeed(s.speed_mps)}(${Math.round(s.duration_s)}s${idx === (exp?.current_segment_idx ?? 0) ? '*' : ''})`
    ).join(' -> '));
  } else {
    setText('hfEngSegList', 'Hold route leg (no tactical segment active)');
  }

  // Environment / Speed / Seed / Director / Swarm controls sync
  setText('lblWorldEnvBadge', `${state.env_preset || 'port_approach'} (#${state.world_seed ?? 0})`);
  const spdVal = fc.sim_speed_multiplier ?? 1.0;
  for (const sVal of [0, 1, 2, 5, 10]) {
    document.getElementById(`btnSpd${sVal}`)?.classList.toggle('is-ok', Math.abs(spdVal - sVal) < 0.25);
  }
  const inpSeed = document.getElementById('inpWorldSeed');
  if (inpSeed && document.activeElement !== inpSeed && (fc.world_seed || state.world_seed)) {
    inpSeed.value = String(fc.world_seed || state.world_seed);
  }
  const bDir = document.getElementById('btnDirector');
  if (bDir) {
    const dirOn = fc.encounter_director_enabled !== false;
    bDir.classList.toggle('is-ok', dirOn);
    bDir.textContent = `Director: ${dirOn ? 'On' : 'Off'}`;
  }
  const selSw = document.getElementById('selSwarm');
  if (selSw && document.activeElement !== selSw) {
    const swVal = fc.swarm_enabled ? String(fc.swarm_ratio_pct ?? 0) : '0';
    if (selSw.value !== swVal) selSw.value = swVal;
  }

  // Honest Status Tags (NEVER display NOMINAL alongside T1/T3 fallback)
  const opMode = state.operational_mode || 'UNKNOWN';
  const pillMode = document.getElementById('pillMode');
  const pillTier = document.getElementById('pillTier');
  const pillOod = document.getElementById('pillOod');
  const modeFriendly = {
    NOMINAL_HYBRID: 'Nominal V4',
    WARMUP_KINEMATIC_CTRV: 'Warmup CTRV',
    WARMUP_KINEMATIC_CV: 'Warmup CV',
    DEGRADED_PHYSICS_FALLBACK: 'Physics fallback',
    DEGRADED_GNSS_DENIED_RADAR_DR: 'Radar/DR fallback',
    DEGRADED_GNSS_QUARANTINED: 'GNSS quarantined',
    OOD_CONSERVATIVE_PHYSICS: 'OOD abstention',
    STALE_INVALID: 'Stale / invalid',
  };
  if (pillMode) {
    pillMode.textContent = modeFriendly[opMode] || opMode;
    pillMode.className = 'status-tag ' + (opMode === 'NOMINAL_HYBRID' ? 'ok' : (opMode === 'STALE_INVALID' ? 'crit' : 'warn'));
  }
  if (pillTier) {
    const tLabel = own.model_tier === 'TIER4_HYBRID_V4' ? 'T4-V4'
      : own.model_tier === 'TIER3_PHYSICS_IMEX' ? 'T3-IMEX'
      : own.model_tier === 'TIER1_CTRV' ? 'T1-CTRV' : (own.model_tier || '--');
    pillTier.textContent = tLabel;
    pillTier.className = 'status-tag mono ' + (own.model_tier === 'TIER4_HYBRID_V4' ? 'ok' : 'warn');
  }
  if (pillOod) {
    const g = own.ood_gate ?? 0;
    pillOod.textContent = `Gate ${g.toFixed(2)}`;
    pillOod.className = 'status-tag mono ' + (own.ood_abstain ? 'crit' : (g < 0.35 ? 'warn' : 'ok'));
  }

  const syncBadge = document.getElementById('syncBadge');
  if (syncBadge) {
    syncBadge.textContent = state.stale_output ? 'Stale' : 'Live SSE';
    syncBadge.className = 'status-tag mono ' + (state.stale_output ? 'crit' : 'ok');
  }

  const warnBanner = document.getElementById('modeWarningBanner');
  if (warnBanner) {
    const showWarn = opMode !== 'NOMINAL_HYBRID' || (state.nav_mode === 'EXPERIMENTAL_AVOIDANCE' && exp?.infeasible);
    warnBanner.classList.toggle('hidden', !showWarn);
    warnBanner.classList.toggle('crit', opMode === 'STALE_INVALID' || (exp?.infeasible ?? false));
    if (exp?.infeasible && state.nav_mode === 'EXPERIMENTAL_AVOIDANCE') {
      warnBanner.textContent = `Avoidance conflict (blocker ID=${exp.blocking_target_id}) — speed reduced`;
    } else if (showWarn) {
      warnBanner.textContent = `${modeFriendly[opMode] || opMode} (${own.degradation_reason || 'degraded'})`;
    }
  }

  // Sensor Health Matrix
  const setSens = (id, text, cls) => {
    const el = document.getElementById(id);
    if (el) { el.textContent = text; el.className = 's-badge ' + cls; }
  };
  if (sh.gnss_corrupted_active) setSens('sGnss', 'Quarantined', 'crit');
  else if (sh.gnss_denied_mode || !sh.gnss_available) setSens('sGnss', 'Denied', 'warn');
  else setSens('sGnss', `NIS ${(sh.gnss_nis ?? 0).toFixed(2)}`, 'ok');

  if (!sh.radar_available) setSens('sRadar', 'Unavailable', 'warn');
  else setSens('sRadar', `${sh.radar_fixes_accepted ?? 0} fixes`, sh.gnss_denied_mode ? 'warn' : 'ok');

  setSens('sGyro', `${Math.round((sh.gyro_reliability ?? 1) * 100)}%`, (sh.gyro_reliability ?? 1) < 0.7 ? 'warn' : 'ok');
  setSens('sLog', `${Math.round((sh.log_reliability ?? 1) * 100)}%`, (sh.log_reliability ?? 1) < 0.7 ? 'warn' : 'ok');
  setText('kvEkfDiag', `Rejected: ${sh.gnss_rejected_count ?? 0} | Δv: ${(sh.vel_disagreement_mps ?? 0).toFixed(2)} m/s`);

  // Voyage Plan Readout
  currentPlannedSpeed = rp.planned_speed_mps ?? currentPlannedSpeed;
  setText('lblRouteStatus', rp.route_completed ? 'Complete' : `Leg ${(rp.active_leg_idx ?? 0) + 1}`);
  setText('rtWpDest', `${rp.active_wp_label || '--'} -> ${rp.final_dest_label || '--'}`);
  setText('rtBrgDtg', `${degTrue(rp.leg_course_rad ?? 0)} / ${fmtDistShort(rp.dist_to_next_wp_m ?? 0)}`);
  const xteVal = rp.xtd_m ?? rp.cross_track_error_m ?? 0;
  const xteDir = xteVal >= 0 ? 'Stbd' : 'Port';
  setText('rtXte', `${Math.abs(xteVal).toFixed(1)}m ${xteDir} / ${Math.round(rp.xtd_limit_m ?? 120)}m`);
  setText('rtAtdRem', `${fmtDistShort(rp.along_track_m ?? 0)} / ${fmtDistShort(rp.total_remaining_m ?? 0)}`);
  setText('rtEta', `${Math.round(rp.eta_next_s ?? 0)}s / ${Math.round(rp.eta_dest_s ?? 0)}s`);
  setText('rtSpdRad', `${fmtSpeed(rp.planned_speed_mps ?? 6)} / R ${Math.round(rp.turn_radius_m ?? 220)}m`);

  routeActiveFlag = state.route_plan?.active ?? true;
  document.getElementById('btnRouteActive')?.classList.toggle('is-ok', routeActiveFlag);
  if (document.getElementById('btnRouteActive')) document.getElementById('btnRouteActive').textContent = routeActiveFlag ? 'Route on' : 'Route off';

  restrictedVisFlag = state.visibility === 'RESTRICTED_VISIBILITY';
  const bVis = document.getElementById('btnVisToggle');
  if (bVis) {
    bVis.textContent = restrictedVisFlag ? 'Restricted (R19)' : 'In sight';
    bVis.classList.toggle('is-warn', restrictedVisFlag);
  }

  // Fault toggle states
  document.getElementById('btnGnssLoss')?.classList.toggle('active', !!fc.gnss_denied);
  document.getElementById('btnGnssSpoof')?.classList.toggle('active', !!fc.gnss_corrupted);
  document.getElementById('btnRadarLoss')?.classList.toggle('active', !!fc.radar_denied);
  document.getElementById('btnTelDelay')?.classList.toggle('active', !!fc.telemetry_delay_active);
  document.getElementById('btnNeuralFault')?.classList.toggle('active', !!fc.neural_fault);
  document.getElementById('btnCpuStress')?.classList.toggle('active', !!fc.cpu_stress_active);
  const bAd = document.getElementById('btnAdaptive');
  if (bAd) {
    bAd.classList.toggle('is-ok', !!fc.adaptive_scheduling_enabled);
    bAd.textContent = `Adaptive sched: ${fc.adaptive_scheduling_enabled ? 'On' : 'Off'}`;
  }
  const selT = document.getElementById('selTargets');
  if (selT && fc.target_vessel_count) selT.value = String(fc.target_vessel_count);

  // Engineering Provenance & B3 Attribution
  setText('pvConfig', own.configured_model || 'GRIFFITH_1.0');
  setText('pvExec', own.executed_model || '--');
  setText('pvContrib', own.actual_contributing_model || own.dominant_tier || '--');
  setText('pvFallback', own.fallback_model || 'none');
  setText('pvGateDk', `${(own.neural_gate_weight ?? own.ood_gate ?? 0).toFixed(3)} / dk ${(own.ood_dk ?? 0).toFixed(2)}`);
  setText('pvReason', own.degradation_reason || 'NONE');
  setText('lblDomTier', own.actual_contributing_model || own.dominant_tier || '--');

  setText('kvDu', fmtForce(own.d_u ?? 0, 'N'));
  setText('kvDv', fmtForce(own.d_v ?? 0, 'N'));
  setText('kvDr', fmtForce(own.d_r ?? 0, 'N·m'));
  setText('kvContRmse', `Cont: ${(state.continuity_rmse_m ?? 0).toFixed(2)} / ${(state.overall_continuity_rmse_m ?? state.continuity_rmse_m ?? 0).toFixed(2)} m`);
  setText('kvOscCnt', `${state.tier_switch_count ?? 0} / ${state.risk_oscillation_count ?? 0} / ${state.encounter_oscillation_count ?? 0}`);
  const sat = sh.do_surge_saturated || sh.do_sway_saturated || sh.do_yaw_saturated;
  setText('lblDoSat', sat ? 'SATURATED' : 'Unsaturated');

  const b3 = own.b3_shares || {};
  const sPh = Math.max(0, (b3.ph_v4 ?? b3.ph_v3 ?? 0) * 100);
  const sPy = Math.max(0, (b3.physics ?? 0) * 100);
  const sCt = Math.max(0, (b3.ctrv ?? 0) * 100);
  const sCv = Math.max(0, ((b3.cv ?? 0) + (b3.cacc ?? 0)) * 100);
  const sTot = Math.max(1e-6, sPh + sPy + sCt + sCv);
  if (document.getElementById('b3Ph')) document.getElementById('b3Ph').style.width = `${(sPh / sTot) * 100}%`;
  if (document.getElementById('b3Phys')) document.getElementById('b3Phys').style.width = `${(sPy / sTot) * 100}%`;
  if (document.getElementById('b3Ctrv')) document.getElementById('b3Ctrv').style.width = `${(sCt / sTot) * 100}%`;
  if (document.getElementById('b3Cv')) document.getElementById('b3Cv').style.width = `${(sCv / sTot) * 100}%`;

  // Process Topology (including exact crash-to-valid restoration telemetry)
  setText('lblSupPid', `SUP ${state.supervisor_pid ?? '--'}`);
  const pEl = document.getElementById('processTopology');
  if (pEl) {
    pEl.innerHTML = (state.processes || []).map(p => {
      const healthy = p.healthy !== undefined ? p.healthy : (p.alive && p.service_ready && !p.degraded);
      const cls = !p.alive ? 'crit' : (!healthy ? 'warn' : 'ok');
      const lbl = !p.alive ? 'Down' : (!p.service_ready ? 'Init' : (p.degraded ? 'Degraded' : 'Ready'));
      const recStr = p.last_recovery_ms > 0 ? ` | Rec ${Math.round(p.last_recovery_ms)} ms` : '';
      return `<div class="proc-row">
        <div>
          <div class="proc-name">${p.name} <span class="mono proc-meta">#${p.pid}</span></div>
          <div class="proc-meta mono">cyc ${p.cycles ?? p.cycles_completed ?? 0} | p99 ${fmtUs(p.timing?.p99_us)}${recStr}</div>
        </div>
        <span class="s-badge ${cls}">${lbl}</span>
      </div>`;
    }).join('');
  }

  // Timing Readout
  const tm = state.predictor_timing || {};
  setText('lblDeadlineBadge', `${tm.deadline_misses ?? 0} misses`);
  setText('tmCycles', tm.cycle_count ?? 0);
  setText('tmMisses', tm.deadline_misses ?? 0);
  setText('tmP50', fmtUs(tm.median_us));
  setText('tmP95', fmtUs(tm.p95_us));
  setText('tmP99', fmtUs(tm.p99_us));
  setText('tmP999', fmtUs(tm.p999_us));
  setText('tmMax', fmtUs(tm.max_us));
  setText('tmJitter', fmtUs(tm.jitter_us));

  const neural = state.neural_diagnostics;
  const neuralPanel = document.getElementById('neuralDiagnostics');
  if (neuralPanel) neuralPanel.hidden = !neural;
  if (neural) {
    setText('neuralMode', neural.active_mode.replaceAll('_', ' '));
    const reason = neural.reason === 'NONE' ? '' : ` · ${neural.reason}`;
    setText('neuralStatus', `${neural.service_state}${reason}`);
    setText('neuralCalibration', neural.uncertainty_profile === 'SINGLE_SEED_UNVALIDATED_FOR_ENSEMBLE'
      ? 'Reduced to one seed. Uncertainty coverage for this ensemble profile is unverified.' : '');
    setText('neuralBudget', fmtUs(neural.prediction_budget_us));
    for (const percentile of [50, 95, 99]) {
      setText(`neuralP${percentile}`, neural.inference_samples ? fmtUs(neural[`inference_p${percentile}_us`]) : '--');
    }
    setText('neuralTimeouts', neural.ipc_timeouts);
    setText('neuralFailures', neural.consecutive_failed_requests);
    setText('neuralReconnects', neural.reconnections);
    setText('neuralRestarts', neural.watchdog_restarts);
    setText('neuralLast', neural.last_success_seq ? `#${neural.last_success_seq} · ${Math.round(neural.last_success_age_ms)} ms` : '--');
    setText('neuralWeights', neural.weights_path);
    setText('neuralConfig', neural.config_path);
    setText('neuralManifest', neural.manifest_path);
  }

  const simPop = state.simulated_vessel_count ?? (state.targets || []).length;
  const trkPop = state.tracked_vessel_count ?? (state.targets || []).length;
  const mmgPop = state.mmg_active_count ?? trkPop;
  const neuPop = state.neural_active_count ?? 1;
  const rendPop = state.ui_rendered_count ?? trkPop;
  setText('lblBenchTarget', `World ${simPop} | Trk ${trkPop}`);
  setText('mfWorldSim', String(simPop));
  setText('mfTrackedIpc', String(trkPop));
  setText('mfMmgActive', String(mmgPop));
  setText('mfNeuralActive', String(neuPop));
  setText('mfRendered', String(rendPop));
  setText('mfChurn', `${state.spawn_events_total ?? 0} / ${state.despawn_events_total ?? 0}`);
  setText('rbFps', `${Math.round(currentFps)} / ${frameP95Ms.toFixed(1)}ms`);
  setText('rbFrameP99', `${frameP99Ms.toFixed(1)} ms`);
  setText('rbDropped', `${droppedFrames} / ${rejectedOooCount}`);
  setText('rbTgtCount', `${state.recorder_count ?? 0} frames`);

  const rcEl = document.getElementById('runtimeContractInfo');
  if (rcEl) {
    rcEl.innerHTML =
      `<div><span>Execution host</span><b>${state.runtime_platform || 'desktop'}</b></div>` +
      `<div><span>Kernel target</span><b>${state.genuine_qnx ? 'QNX Neutrino 8.0' : 'POSIX / Win32 Host'}</b></div>` +
      `<div><span>Traffic preset</span><b>${state.traffic_behavior || 'INDEPENDENT'}</b></div>` +
      `<div><span>Own-ship control</span><b>${state.nav_mode || 'ROUTE_FOLLOWING'}</b></div>` +
      `<div><span>Model bundle</span><b>${(own.executed_model && own.executed_model.startsWith('GRIFFITH_')) ? 'GRIFFITH Public 1.0 Bundle' : ((own.executed_model && own.executed_model.startsWith('V4_')) ? 'Custom V4 Runtime Bundle' : (own.configured_model || 'Open Synthetic Baseline'))}</b></div>`;
  }

  // Ranked Collision Risk Table (render top 36 sorted rows cleanly in DOM)
  const tgts = state.targets || [];
  const cs = state.encounter_overview || state.collision_summary || {};
  setText('lblRiskSummary', `${tgts.length} targets (${cs.critical ?? 0} Crit, ${cs.high ?? 0} High, GW:${cs.give_way ?? 0}, SO:${cs.stand_on ?? 0})`);

  const tbody = document.getElementById('riskTableBody');
  if (tbody) {
    const order = { CRITICAL: 4, HIGH: 3, MODERATE: 2, LOW: 1 };
    const sorted = [...tgts].sort((a, b) => (order[b.risk_tier] || 0) - (order[a.risk_tier] || 0) || (b.risk_score ?? 0) - (a.risk_score ?? 0));
    const maxRows = Math.min(sorted.length, 36);
    const rows = [];
    for (let i = 0; i < maxRows; i++) {
      const t = sorted[i];
      const selCls = t.id === selectedTargetId ? ' class="selected"' : '';
      const tierShort = (t.model_tier || '').replace('TIER3_PHYSICS_IMEX', 'T3-IMEX').replace('TIER2_MMG_COARSE', 'T2-MMG').replace('TIER1_CTRV', 'T1-CTRV').replace('TIER0_CV', 'T0-CV');
      rows.push(`<tr${selCls} onclick="selectedTargetId=${t.id}">
        <td>${t.name}${t.is_swarm ? ' ⚠' : ''}</td>
        <td>${t.encounter || 'SAFE'}</td>
        <td class="mono">${fmtDistShort(t.range_m)}</td>
        <td class="mono">${fmtDistShort(t.linear_cpa_m)}</td>
        <td class="mono">${fmtDistShort(t.nonlinear_cpa_m)}</td>
        <td class="mono">${Math.round(t.nonlinear_tcpa_s ?? t.linear_tcpa_s ?? 0)}s</td>
        <td class="mono">${Math.round((t.intrusion_prob ?? 0) * 100)}%</td>
        <td><span class="r-badge r-${t.risk_tier || 'LOW'}">${t.risk_tier || 'LOW'}</span></td>
        <td class="mono">${tierShort}/F${t.sim_fidelity ?? 2}</td>
      </tr>`);
    }
    tbody.innerHTML = rows.join('');
  }

  renderEncounterPanel(state);

  // Event Log
  const evs = (state.events || []).filter(e => eventFilter === 'ALL' || e.severity === eventFilter).slice(-24).reverse();
  const sig = evs.map(e => `${e.id ?? e.seq}:${e.severity}`).join(',');
  if (sig !== lastEventSig) {
    lastEventSig = sig;
    const tl = document.getElementById('eventTimeline');
    if (tl) {
      tl.innerHTML = evs.map(e => `<div class="ev-item ${e.severity}">
        <div class="ev-meta mono"><span>${e.category || e.source || 'SYSTEM'}</span><span>t=${Number(e.sim_time_s ?? 0).toFixed(1)}s</span></div>
        <div>${e.message}</div>
      </div>`).join('');
    }
  }

  setText('footerStatus', `${own.executed_model || '--'} | Cycle ${tm.last_us ? fmtUs(tm.last_us) : '--'} (P99 ${fmtUs(tm.p99_us)}) | Epoch ${state.reset_epoch} | ${Math.round(currentFps)} FPS`);
  if (uiMode === 'demo') updateDemoCompareBar(state);
}

function renderEncounterPanel(state) {
  const tgts = state.targets || [];
  let t = tgts.find(x => x.id === selectedTargetId);
  if (!t && tgts.length > 0) {
    t = [...tgts].sort((a, b) => (b.risk_score ?? 0) - (a.risk_score ?? 0))[0];
  }
  const body = document.getElementById('encounterBody');
  if (!body || !t) return;
  setText('encColregBadge', `Rules ${t.rules || '5, 7'}`);
  const pAge = t.freshness_age_s !== undefined ? `${t.freshness_age_s.toFixed(2)}s (${Math.round(t.eval_hz ?? 10)}Hz)` : '--';
  const fidStr = t.sim_fidelity === 2 ? 'F2 (MMG RK4)' : (t.sim_fidelity === 1 ? 'F1 (3-DOF SE2)' : 'F0 (Kinematic)');
  body.innerHTML = `
    <div class="enc-grid mono">
      <div><span>Target / LOA</span><b>${t.name} (${Math.round(t.loa ?? 90)}m)</b></div>
      <div><span>Archetype</span><b>${t.archetype || t.vessel_class || 'CARGO'}${t.is_swarm ? ' [SWARM]' : ''}</b></div>
      <div><span>Nav status</span><b>${t.nav_status || '--'}</b></div>
      <div><span>Policy / Sim</span><b>${t.behavior_policy || '--'} | ${fidStr}</b></div>
      <div><span>Encounter</span><b>${t.encounter || 'SAFE_MONITOR'} (${t.phase || '--'})</b></div>
      <div><span>Own / Target role</span><b>${t.own_role || '--'} / ${t.tgt_role || '--'}</b></div>
      <div><span>Lin / NL CPA</span><b>${fmtDistShort(t.linear_cpa_m)} / ${fmtDistShort(t.nonlinear_cpa_m)}</b></div>
      <div><span>TCPA / P(intr)</span><b>${Math.round(t.nonlinear_tcpa_s ?? 0)}s / ${Math.round((t.intrusion_prob ?? 0) * 100)}%</b></div>
      <div><span>Brg rel / Rate</span><b>${Math.round((t.brg_rel_rad ?? 0) * 180 / Math.PI)}° / ${((t.brg_rate_rps ?? 0) * 180 / Math.PI).toFixed(2)}°/s</b></div>
      <div><span>Pred freshness</span><b>${pAge}</b></div>
    </div>
    <div class="enc-reason">${t.reason || 'Standard lookout and radar/AIS tracking.'}</div>
    <div class="enc-limit">${t.limitations || 'Advisory deterministic evaluation.'}</div>
  `;
}

function drawLatencyChart() {
  const c = document.getElementById('latencyCanvas');
  if (!c) return;
  const ctx = c.getContext('2d');
  const W = c.width, H = c.height;
  ctx.clearRect(0, 0, W, H);
  if (latencyHistory.length < 2) return;
  const maxUs = Math.max(10000, ...latencyHistory) * 1.1;
  ctx.strokeStyle = isNightMode ? '#4C759E' : '#6094C7';
  ctx.lineWidth = 1.4;
  ctx.beginPath();
  for (let i = 0; i < latencyHistory.length; i++) {
    const x = (i / (latencyHistory.length - 1)) * W;
    const y = H - 4 - (latencyHistory[i] / maxUs) * (H - 8);
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }
  ctx.stroke();
}

function setUiMode(m) {
  uiMode = m;
  document.body.className = `mode-${m === 'demo' ? 'demo' : (m === 'engineering' ? 'engineering' : 'tactical')}`;
  document.getElementById('tabTactical')?.classList.toggle('is-active', m === 'tactical');
  document.getElementById('tabEngineering')?.classList.toggle('is-active', m === 'engineering');
  document.getElementById('tabDemo')?.classList.toggle('is-active', m === 'demo');
  document.getElementById('demoBar')?.classList.toggle('hidden', m !== 'demo');
}

function toggleUnits() {
  useMaritimeUnits = !useMaritimeUnits;
  setText('btnUnits', useMaritimeUnits ? 'NM / kn' : 'm / m·s⁻¹');
}
function setEventFilter(sev, btn) {
  eventFilter = sev;
  document.querySelectorAll('.seg-mini-btn').forEach(b => b.classList.remove('is-active'));
  if (btn) btn.classList.add('is-active');
}

// ============================================================================
// 12-Stage Interactive System Demonstration Sequence
// ============================================================================

const DEMO_STAGES = [
  { title: 'Procedural port approach & V4', desc: 'C4-TCN steering forecaster + 3-seed Port-Hamiltonian A5 ensemble + B3 causal gating active.', sec: 5, act: () => { postControl({ action: 'set_scenario', scenario: 'port_approach' }); } },
  { title: 'TSS corridors & hazard polygons', desc: 'Procedural shipping corridors and organic polygon zones with spatial target-to-target COLREG flow.', sec: 5, act: () => { postControl({ action: 'set_scenario', scenario: 'shipping_corridors' }); } },
  { title: 'HELMFISH strategic avoidance (180–600s)', desc: 'Multi-step beam search + iterative deepening + dynamic space-time escape corridors (incumbent-challenger anytime planner).', sec: 6, act: () => { postControl({ action: 'set_scenario', scenario: 'crossing_lanes' }); postControl({ action: 'nav_mode', mode: 'experimental' }); } },
  { title: 'Plan E4 vs causal V4 separation', desc: 'Causal V4 stays bit-exact independent of operational plan while E4-E1 previews proposed avoidance turn.', sec: 5, act: () => { if (!layers.plan_cond) toggleLayer('plan_cond', null); } },
  { title: 'Fishing grounds & cooperation', desc: 'Testing mixed vessel archetypes, fishing erratic policies, and cooperative COLREG give-way flow.', sec: 5, act: () => { postControl({ action: 'set_scenario', scenario: 'fishing_grounds' }); changeTrafficBehavior('cooperative'); } },
  { title: 'Restricted visibility (Rule 19)', desc: 'Engaging radar-only Rule 19 classification across all encounters inside restricted sector.', sec: 5, act: () => { injectFault('restricted_visibility', true); } },
  { title: 'GNSS blackout dead-reckoning', desc: 'Denying GNSS measurements: DO-EKF smoothly transitions to radar landmarks + Doppler speed log.', sec: 6, act: () => { injectFault('restricted_visibility', false); injectFault('gnss_denied', true); } },
  { title: 'GNSS spoofing quarantine', desc: 'Injecting step-spoof jump; NIS χ² gate quarantines GNSS while radar fixes keep track anchored.', sec: 6, act: () => { injectFault('gnss_denied', false); injectFault('gnss_corrupted', true); } },
  { title: '10,000-vessel multi-fidelity world', desc: 'Real backend multi-fidelity simulation of 10,000 vessels with 256 tracked IPC & 512 background contacts.', sec: 7, act: () => { injectFault('gnss_corrupted', false); postControl({ action: 'set_scenario', scenario: 'mixed_maritime' }); setTargetCount(10000); } },
  { title: 'Adversarial swarm & adaptive load', desc: 'Activating 50% pursuing swarm targets + CPU contention while holding <100 ms cycle deadline.', sec: 6, act: () => { postControl({ action: 'swarm_mode', enabled: true, ratio_pct: 50 }); injectFault('cpu_stress', true); } },
  { title: 'Hard OS PID crash & respawn', desc: 'Issuing OS kill on nereus_neural; Tier-3 IMEX bridges continuity seamlessly until Tier-4 restores.', sec: 7, act: () => { postControl({ action: 'swarm_mode', enabled: false, ratio_pct: 0 }); injectFault('cpu_stress', false); setTargetCount(24); setTimeout(() => injectFault('kill_neural', true), 450); } },
  { title: 'Full reset & nominal verification', desc: 'Resetting faults cleanly and returning to nominal causal V4 route operation.', sec: 8, act: () => postControl({ action: 'reset_all' }) },
];

const demoState = { playing: false, stage: 0, timer: null, fixedP99: 0, adaptiveP99: 0, lastNeuralRec: 0 };

function initDemoBar() {
  const host = document.getElementById('demoProgressSteps');
  if (!host) return;
  host.innerHTML = DEMO_STAGES.map((st, idx) =>
    `<div class="demo-step-pill" id="dpill_${idx}" onclick="jumpDemoStage(${idx})">${idx + 1}. ${st.title}</div>`
  ).join('');
  updateDemoStageUI();
}

function updateDemoStageUI() {
  const st = DEMO_STAGES[demoState.stage];
  setText('demoStageTitle', `Stage ${demoState.stage + 1}/12: ${st.title}`);
  setText('demoStageDesc', st.desc);
  for (let i = 0; i < DEMO_STAGES.length; i++) {
    const el = document.getElementById(`dpill_${i}`);
    if (el) el.className = 'demo-step-pill' + (i === demoState.stage ? ' active' : (i < demoState.stage ? ' done' : ''));
  }
}

function runCurrentDemoStage() {
  updateDemoStageUI();
  DEMO_STAGES[demoState.stage].act();
  if (demoState.timer) clearTimeout(demoState.timer);
  if (demoState.playing && demoState.stage < DEMO_STAGES.length - 1) {
    demoState.timer = setTimeout(() => { demoState.stage++; runCurrentDemoStage(); }, DEMO_STAGES[demoState.stage].sec * 1000);
  } else if (demoState.playing && demoState.stage === DEMO_STAGES.length - 1) {
    demoState.timer = setTimeout(() => { demoState.playing = false; setText('btnDemoPlay', 'Play sequence'); }, 8000);
  }
}

function demoTogglePlay() {
  demoState.playing = !demoState.playing;
  setText('btnDemoPlay', demoState.playing ? 'Pause' : 'Play sequence');
  if (demoState.playing) runCurrentDemoStage();
  else if (demoState.timer) clearTimeout(demoState.timer);
}
function demoStep(d) {
  demoState.stage = Math.max(0, Math.min(DEMO_STAGES.length - 1, demoState.stage + d));
  if (demoState.playing) runCurrentDemoStage();
  else { updateDemoStageUI(); DEMO_STAGES[demoState.stage].act(); }
}
function jumpDemoStage(idx) {
  demoState.stage = Math.max(0, Math.min(DEMO_STAGES.length - 1, idx));
  if (demoState.playing) runCurrentDemoStage();
  else { updateDemoStageUI(); DEMO_STAGES[demoState.stage].act(); }
}
function demoRestart() {
  demoState.stage = 0; demoState.fixedP99 = 0; demoState.adaptiveP99 = 0; demoState.playing = true;
  setText('btnDemoPlay', 'Pause');
  runCurrentDemoStage();
}

function updateDemoCompareBar(state) {
  const tm = state.predictor_timing || {};
  const fc = state.fault_controls || {};
  if (!fc.adaptive_scheduling_enabled && fc.cpu_stress_active && tm.last_us) demoState.fixedP99 = Math.max(demoState.fixedP99, tm.last_us);
  if (fc.adaptive_scheduling_enabled && fc.cpu_stress_active && tm.last_us) demoState.adaptiveP99 = tm.last_us;
  const nProc = (state.processes || []).find(p => p.name === 'nereus_neural');
  if (nProc?.last_recovery_ms > 0) demoState.lastNeuralRec = nProc.last_recovery_ms;
  const cmp = document.getElementById('demoMetricsSummary');
  if (cmp) {
    cmp.innerHTML =
      `<span>Deadlines missed: <b>${tm.deadline_misses ?? 0}</b></span>` +
      `<span>Continuity RMSE: <b>${(state.continuity_rmse_m ?? 0).toFixed(2)} m</b></span>` +
      `<span>Last neural recovery: <b>${demoState.lastNeuralRec > 0 ? demoState.lastNeuralRec.toFixed(0) + ' ms' : '--'}</b></span>` +
      `<span>Executed tier: <b>${state.ownship?.executed_model || '--'}</b></span>`;
  }
}

function animationLoop(nowMs) {
  const dtMs = lastRafMs > 0 ? (nowMs - lastRafMs) : 16.667;
  lastRafMs = nowMs;
  if (dtMs > 34.0) droppedFrames++;
  frameDurations[frameIdx] = dtMs;
  frameIdx = (frameIdx + 1) % MAX_FRAME_SAMPLES;
  if (frameCount < MAX_FRAME_SAMPLES) frameCount++;

  if (frameCount >= 20 && (frameIdx % 20 === 0)) {
    const tmp = Array.from(frameDurations.subarray(0, frameCount)).sort((a, b) => a - b);
    const mean = tmp.reduce((s, v) => s + v, 0) / tmp.length;
    currentFps = mean > 0 ? Math.min(240, 1000.0 / mean) : 60;
    frameP95Ms = tmp[Math.min(tmp.length - 1, Math.floor(0.95 * tmp.length))];
    frameP99Ms = tmp[Math.min(tmp.length - 1, Math.floor(0.99 * tmp.length))];
  }

  if (replayState.active && replayState.frames.length > 0) {
    const fr = replayState.frames[replayState.idx];
    const snap = fr.snapshot || {};
    const curRaw = snapBuf[snapBuf.length - 1]?.raw || {};
    const repRaw = {
      ...curRaw,
      sim_time_s: snap.sim_time_s ?? 0,
      nav_mode: snap.nav_mode || 'EXPERIMENTAL_AVOIDANCE',
      ownship: { ...(curRaw.ownship || {}), ...(snap.own || {}) },
      targets: snap.targets || [],
      experimental_plan: {
        ...(curRaw.experimental_plan || {}),
        enabled: true,
        state: snap.exp?.state || 'COMMIT',
        course_offset_deg: snap.exp?.offset_deg ?? 0,
        trajectory: snap.exp?.traj || [],
      },
      bg_markers: [],
    };
    drawTacticalScene({
      raw: repRaw,
      own: repRaw.ownship,
      targets: repRaw.targets,
      syncState: 'replay',
      ageMs: 0,
      extrapSec: 0,
    }, Math.min(0.05, Math.max(0.001, dtMs / 1000.0)));
  } else if (clockInitialized && snapBuf.length > 0) {
    const dtSec = Math.min(0.05, Math.max(0.001, dtMs / 1000.0));
    const latest = snapBuf[snapBuf.length - 1];
    const spdMult = Math.max(0.0, latest.raw?.fault_controls?.sim_speed_multiplier ?? 1.0);
    const targetClock = latest.simTime - INTERP_DELAY_S * Math.min(2.0, Math.max(0.2, spdMult));
    renderSimTime += dtSec * spdMult;
    const err = targetClock - renderSimTime;
    const snapErrLim = Math.max(1.8, 0.8 * spdMult);
    if (Math.abs(err) > snapErrLim) renderSimTime = targetClock;
    else renderSimTime += err * (spdMult > 1.5 ? 0.25 : 0.08);
    const sample = computeRenderSample(nowMs);
    if (sample) drawTacticalScene(sample, dtSec);
  }
  requestAnimationFrame(animationLoop);
}

window.__nereusRenderStats = () => ({
  fps: currentFps,
  p95_ms: frameP95Ms,
  p99_ms: frameP99Ms,
  dropped_frames: droppedFrames,
  rejected_ooo: rejectedOooCount,
  buffer_len: snapBuf.length,
  targets_rendered: (snapBuf[snapBuf.length - 1]?.raw?.ui_rendered_count ?? (snapBuf[snapBuf.length - 1]?.raw?.targets || []).length),
  simulated_vessels: snapBuf[snapBuf.length - 1]?.raw?.simulated_vessel_count ?? 0,
  js_heap_mb: performance.memory ? +(performance.memory.usedJSHeapSize / 1048576).toFixed(2) : null,
});

applySavedNightMode();
initCanvasInteractions();
initDemoBar();
connectStream();
requestAnimationFrame(animationLoop);
