// rii mission control — the page. Plain JS, no build step, no network beyond this server.
// One SSE stream (/api/stream): a snapshot, then every change. Two planes, shown apart:
//   fleet  — the rii agents (state, health, events, payload output) and the rollout records;
//   flight — where the drones are: a replay of a twin run, or Zenoh telemetry (docs/telemetry.md).
'use strict';
(() => {
  // ───────── helpers ─────────
  const $ = (s, r = document) => r.querySelector(s);
  const $$ = (s, r = document) => Array.from(r.querySelectorAll(s));
  const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c]);
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  // The state of a toggle button or a tab: the look (.on) and what a screen reader is told with it.
  const setOn = (el, on, attr = 'aria-pressed') => { el.classList.toggle('on', on); el.setAttribute(attr, String(on)); };
  const pad2 = (n) => String(n).padStart(2, '0');

  const DRONE_RGB = { d1: [66, 135, 245], d2: [245, 166, 35], d3: [155, 89, 182], d4: [26, 188, 156] };
  const STATE_COLOR = {
    CHARGING: '#5b8def', TAKEOFF: '#a78bfa', TRANSIT: '#38bdf8', PATROL: '#34d399', INSPECT: '#f59e0b',
    HANDOVER: '#94a3b8', RETURN: '#e3b341', LAND: '#a78bfa', MANUAL: '#f472b6', OFFLINE: '#ef4444',
  };
  const STATE_NOTE = {
    CHARGING: 'on a pad', TAKEOFF: 'climbing', TRANSIT: 'to its sector', PATROL: 'surveying', INSPECT: 'circling an alarm',
    HANDOVER: 'leaving its sector', RETURN: 'way home', LAND: 'descending', MANUAL: 'a human flies it', OFFLINE: 'lost / silent',
  };
  const LEVELS = { debug: 0, info: 1, warn: 2, error: 3 };
  const LABEL = {
    min_landing_charge: 'landing', return_cost_error: 'ret.err', sector_age_p95: 'age p95', airborne_min: 'airborne',
    auction_conflicts: 'conflicts', empty_battery_landings: 'empty', false_alarms: 'false al.', golden_match: 'golden', model_latency_ms: 'latency',
  };
  // Every abbreviation the page shows: its full name and one sentence (tooltips).
  const TIP = {
    min_landing_charge: ['Lowest landing charge', 'The least battery any landing of the sortie ended with; the brain holds a 20 % reserve.'],
    return_cost_error: ['Way-home forecast error', 'Actual minus forecast battery cost of the flight home, worst return of the sortie, as a share of the battery; positive means the drone needed more than it expected.'],
    sector_age_p95: ['Sector age, 95th percentile', 'How long ago a camera last saw the stalest 5 % of the worst sector, in seconds.'],
    airborne_min: ['Fewest drones in the air', 'The lowest number of drones flying at once after the first minute.'],
    auction_conflicts: ['Auction conflicts', 'Seconds in which two drones both believed they owned one sector.'],
    empty_battery_landings: ['Battery ran out', 'One when the drone\'s battery ran out in the air and the drone was lost, else zero. A lost drone makes no landing, so the landing charge alone does not show it.'],
    false_alarms: ['False alarms', 'Boat alarms raised where there was no boat, per sortie.'],
    golden_match: ['Golden-case match', 'Share of the model\'s reference cases that reproduce within tolerance.'],
    model_latency_ms: ['Model latency', 'The 95th-percentile time of one inference, milliseconds.'],
  };
  const tipOf = (name) => (TIP[name] ? `${TIP[name][0]}: ${TIP[name][1]}` : name);
  const SRC = { agent: 'agent', payload: 'out', rollout: 'rii', replay: 'twin', zenoh: 'zenoh', ui: 'ui' };
  const SURVEY = new Set(['PATROL', 'TRANSIT', 'INSPECT']);
  const TRAIL_S = 240; // a trail is the last four minutes of flight (sim time)

  const S = {
    info: { devices: [], presets: [], bounds: {}, sources: {} },
    site: null,
    tel: {}, anim: {}, trails: {}, fleet: {}, logs: [], rollouts: {}, jobs: {}, hdr: {}, ages: null, marks: [],
    systems: {}, pull: {}, view: 'cards', invSort: { col: 'device', dir: 1 },
    sel: null, roSel: null, level: 'info', out: false, follow: true, unseen: 0, heat: true,
    hist: [], histAt: -1,
    live: { model: null, light: null }, liveJobs: {}, liveOut: {}, relSeen: {},
  };
  const dirty = { cards: true, ro: true, hdr: true, legend: true, job: true, presets: true };
  let pendingLogs = [];
  let rebuildLog = true;

  const rgb = (name, a = 1) => {
    const c = DRONE_RGB[name];
    return c ? `rgba(${c[0]},${c[1]},${c[2]},${a})` : `rgba(201,209,217,${a})`;
  };
  const devClass = (name) => (DRONE_RGB[name] ? name : String(name || '').startsWith('hub') ? 'hub' : 'x');
  const clock = (t) => {
    const d = new Date(t * 1000);
    return `${pad2(d.getHours())}:${pad2(d.getMinutes())}:${pad2(d.getSeconds())}`;
  };
  const simT = (s) => {
    if (s == null || !isFinite(s)) return '–';
    s = Math.max(0, Math.floor(s));
    const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), x = s % 60;
    return h ? `${h}:${pad2(m)}:${pad2(x)}` : `${pad2(m)}:${pad2(x)}`;
  };
  const ago = (t) => {
    const s = Date.now() / 1000 - t;
    if (s < 2) return 'now';
    if (s < 60) return `${Math.floor(s)} s ago`;
    if (s < 3600) return `${Math.floor(s / 60)} min ago`;
    if (s < 86400) return `${Math.floor(s / 3600)} h ago`;
    return `${Math.floor(s / 86400)} d ago`;
  };
  const dur = (s) => (s < 60 ? `${s.toFixed(1)} s` : `${Math.floor(s / 60)} min ${pad2(Math.round(s % 60))} s`);
  const mins = (s) => (s % 60 === 0 ? `${s / 60} min` : `${s} s`);
  const num = (v, d = 3) => {
    if (v == null || !isFinite(v)) return '—';
    if (Math.abs(v) >= 100) return String(Math.round(v));
    return String(+Number(v).toFixed(d));
  };
  const shortId = (id) => (id ? String(id).slice(0, 8) : '—');
  const modelName = (m) => (m ? String(m).replace(/^[0-9a-f]{16}-/, '').replace(/\.toml$/, '') : null);
  const modelHash = (m) => {
    const x = /^([0-9a-f]{16})-/.exec(m || '');
    return x ? x[1].slice(0, 8) : '';
  };
  const baseName = (p) => String(p || '').split('/').filter(Boolean).pop() || '';
  // "skipped: no pixi.lock" is normal for a payload that is a ready binary: say so.
  const NO_ENV = 'no environment of its own (the payload is a ready binary, nothing to install)';
  const plainEnv = (t) => (/^skipped\b.*no pixi\.lock/i.test(String(t)) ? NO_ENV : t);
  const libsLine = (libs) => {
    const k = Object.keys(libs || {});
    if (!k.length) return null;
    const rest = k.filter((x) => x !== 'python').sort((a, b) => (b === 'onnxruntime') - (a === 'onnxruntime') || a.localeCompare(b));
    const parts = rest.map((x) => `${x} ${libs[x]}`);
    if (libs.python) parts.push(`python ${libs.python}`);
    return parts.join(' · ');
  };
  const projectOf = (release) => {
    for (const r of Object.values(S.rollouts)) if (r.artifact === release && r.project) return baseName(r.project);
    return null;
  };
  const boundText = (b) => {
    if (!b) return '';
    if (b.min != null && b.max != null) return `${b.min}..${b.max}`;
    if (b.min != null) return `≥ ${b.min}`;
    if (b.max != null) return `≤ ${b.max}`;
    return '';
  };
  const FLEET_WIDE = new Set(['sector_age_p95', 'airborne_min', 'auction_conflicts']);
  const chipTitle = (c) => `${tipOf(c.name)}\n${c.name} = ${c.value}, must be ${boundText(c)} (payloads/fleet-policy.toml)`;
  const compactChips = (checks, empty) => {
    if (!checks || !checks.length) return `<span class="hc skip">${esc(empty || 'no health report yet')}</span>`;
    const shown = checks.filter((c) => c.verdict !== 'skipped');
    const own = shown.filter((c) => !FLEET_WIDE.has(c.name));
    const wide = shown.filter((c) => FLEET_WIDE.has(c.name));
    const skipped = checks.filter((c) => c.verdict === 'skipped');
    let h = own
      .map((c) => `<span class="hc ${c.verdict === 'red' ? 'red' : 'green'}" title="${esc(chipTitle(c))}">${esc(LABEL[c.name] || c.name)} <b>${esc(num(c.value))}</b>${c.verdict === 'red' ? ' <i>' + esc(boundText(c)) + '</i>' : ''}</span>`)
      .join('');
    if (wide.length) {
      const red = wide.filter((c) => c.verdict === 'red');
      const t = wide.map((c) => `${c.verdict === 'red' ? '✗' : '✓'} ${chipTitle(c)}`).join('\n');
      h += red.length
        ? `<span class="hc red" title="${esc(t)}">fleet ${red.map((c) => `${esc(LABEL[c.name] || c.name)} <b>${esc(num(c.value))}</b> <i>${esc(boundText(c))}</i>`).join(' · ')}</span>`
        : `<span class="hc green" title="${esc(t)}">fleet-wide ✓ ${wide.length}</span>`;
    }
    if (skipped.length) h += `<span class="hc skip" title="${esc(skipped.map((c) => c.name).join(', '))}: this payload reports no such number">${skipped.length} n/a</span>`;
    return h;
  };
  // The one health number to show on a compact card: a red one, else the one closest to its bound.
  const worstCheck = (checks) => {
    const shown = (checks || []).filter((c) => c.verdict !== 'skipped');
    const room = (c) => {
      const b = c; // a check carries its bound as min / max
      const v = Number(c.value);
      if (c.verdict === 'red') return -1;
      const r = [];
      if (b.max != null) r.push((b.max - v) / (Math.abs(b.max) || 1));
      if (b.min != null) r.push((v - b.min) / (Math.abs(b.min) || 1));
      return r.length ? Math.min(...r) : 9;
    };
    return shown.slice().sort((a, b) => room(a) - room(b))[0] || null;
  };
  const chipsHtml = (checks, empty) => {
    if (!checks || !checks.length) return `<span class="hc skip">${esc(empty || 'no health report yet')}</span>`;
    const shown = checks.filter((c) => c.verdict !== 'skipped');
    const skipped = checks.filter((c) => c.verdict === 'skipped');
    let h = shown
      .map((c) => `<span class="hc ${c.verdict === 'red' ? 'red' : 'green'}" title="${esc(chipTitle(c))}">${esc(LABEL[c.name] || c.name)} <b>${esc(num(c.value))}</b> ${esc(boundText(c))}</span>`)
      .join('');
    if (skipped.length) h += `<span class="hc skip" title="${esc(skipped.map((c) => c.name).join(', '))}: this payload reports no such number">+${skipped.length} n/a</span>`;
    return h;
  };
  const drones = () => S.info.devices.filter((d) => d.kind === 'drone').sort((a, b) => a.index - b.index);
  const hubs = () => S.info.devices.filter((d) => d.kind === 'hub');
  const bytes = (b) => {
    if (b == null || !isFinite(b)) return null;
    const u = ['B', 'KiB', 'MiB', 'GiB', 'TiB'];
    let x = b, i = 0;
    while (x >= 1024 && i < u.length - 1) { x /= 1024; i++; }
    return `${i === 0 || x >= 100 ? Math.round(x) : x.toFixed(1)} ${u[i]}`;
  };
  const upFor = (s) => {
    if (s == null || !isFinite(s)) return null;
    if (s < 60) return `${Math.floor(s)} s`;
    if (s < 3600) return `${Math.floor(s / 60)} min`;
    if (s < 86400) return `${Math.floor(s / 3600)} h ${Math.floor((s % 3600) / 60)} min`;
    return `${Math.floor(s / 86400)} d ${Math.floor((s % 86400) / 3600)} h`;
  };

  // ───────── device icons (icons.js) ─────────
  const Ico = window.RiiIcons;
  const kindOf = (name) => {
    const d = S.info.devices.find((x) => x.name === name);
    return d ? d.kind : (S.tel[name] && S.tel[name].kind) || null;
  };
  // The airframe, when something says it: the optional telemetry field `airframe`, else the payload's
  // vehicle report (GET /system). Never the telemetry `model`: that one is the detector model.
  const airframeOf = (name) => {
    const t = S.tel[name];
    if (t && typeof t.airframe === 'string' && t.airframe) return t.airframe;
    const sy = S.systems[name];
    const r = sy && sy.system && sy.system.vehicle && sy.system.vehicle.report;
    return r && typeof r.airframe === 'string' && r.airframe ? r.airframe : null;
  };
  const iconOf = (name) => Ico.pick(kindOf(name), airframeOf(name));
  const iconTitle = (name) => {
    const a = airframeOf(name);
    return `${name}: ${Ico.label(iconOf(name))} · ${a ? `airframe "${a}"` : `chosen by its kind "${kindOf(name) || '?'}" (no airframe reported)`}`;
  };
  // The icon of a device, tinted by its agent: its own colour while online, amber stale, red offline.
  const tintOf = (name) => {
    const f = S.fleet[name];
    if (f && f.presence === 'Offline') return 't-bad';
    if (f && f.presence === 'Stale') return 't-warn';
    const c = devClass(name);
    return c === 'hub' ? 't-hubi' : `t-${c}`;
  };
  const devIcon = (name, cls) => Ico.svg(iconOf(name), `${cls} ${tintOf(name)}`, iconTitle(name));
  const post = (url, body) =>
    fetch(url, { method: 'POST', headers: { 'content-type': 'application/json' }, body: JSON.stringify(body) }).then(async (r) => {
      let j = {};
      try { j = await r.json(); } catch (_) { /* not json */ }
      return { ok: r.ok, body: j };
    });

  // ───────── the stream ─────────
  function handle(t, d) {
    switch (t) {
      case 'snapshot': return snapshot(d);
      case 'tel': return onTel(d);
      case 'log':
        pendingLogs.push(d);
        if (d.src === 'agent' && /^(release|env|rollback)\./.test(d.kind || '')) { dirty.ro = true; dirty.cards = true; }
        return addLog(d);
      case 'fleet': S.fleet[d.device] = d; noteRelease(d); dirty.cards = true; dirty.hdr = true; return;
      case 'rollout': S.rollouts[d.n] = d; dirty.ro = true; dirty.cards = true; return;
      case 'rollouts_reset': S.rollouts = {}; S.roSel = null; dirty.ro = true; dirty.cards = true; return;
      case 'term': liveChunk(d); return termChunk(d, true);
      case 'job': S.jobs[d.id] = d; dirty.job = true; dirty.presets = true; liveJobEnded(d); return;
      case 'hdr': Object.assign(S.hdr, d); dirty.hdr = true; dirty.legend = true; return;
      case 'ages': S.ages = d; View.freshDirty = true; return;
      case 'mark': d._at = performance.now(); S.marks.push(d); if (S.marks.length > 40) S.marks.shift(); return;
      case 'flight_reset': S.trails = {}; S.marks = []; S.anim = {}; return;
      case 'pull': S.pull = d; dirty.cards = true; if (D.dev) pullLive(); return;
      case 'sys': S.systems[d.device] = d; dirty.cards = true; if (D.dev === d.device) sysLive(d); return;
      default: return;
    }
  }

  // The tooltip of the site name: which site this is, and the folder it was loaded from (--site / RII_SITE).
  function siteTip() {
    if (!S.site) return;
    const dir = S.info.site_dir ? `${S.info.site_dir}/site.json` : 'its site.json';
    $('#site-name').title = `The patrol site: ${S.site.name || 'unnamed'} (${dir})`;
  }

  function snapshot(d) {
    S.info = d.info || S.info;
    devMeta();
    siteTip();
    S.tel = {}; S.anim = {}; S.trails = {}; S.fleet = {}; S.rollouts = {}; S.jobs = {}; S.marks = [];
    // Job ids start again at 1 when the server restarts: what was pending on the old ones must not be taken for the new ones
    // (a model or light chosen by a job that is lost stays unconfirmed; "live status" reads the truth from the box).
    S.liveJobs = {}; S.liveOut = {};
    for (const v of d.telemetry || []) onTel(v);
    for (const [k, tr] of Object.entries(d.trails || {})) S.trails[k] = tr.map((p) => [p[0], p[1], p[2]]);
    for (const v of d.fleet || []) { S.fleet[v.device] = v; noteRelease(v); }
    for (const r of d.rollouts || []) S.rollouts[r.n] = r;
    for (const j of d.jobs || []) S.jobs[j.id] = j;
    S.pull = d.pull && d.pull.drones ? d.pull : {};
    S.systems = {};
    for (const v of d.systems || []) S.systems[v.device] = v;
    S.hdr = d.hdr || {};
    S.ages = d.ages && d.ages.age ? d.ages : null;
    for (const m of d.marks || []) { m._at = performance.now() - 60000; S.marks.push(m); }
    S.logs = (d.logs || []).slice();
    rebuildLog = true;
    pendingLogs = [];
    $('#term').textContent = '';
    for (const c of d.term || []) termChunk(c, false);
    if (!(d.term || []).length) {
      const t = termEl();
      t.appendChild(span('Type a rii command below, or press a button above (shift-click only fills the input).\n', 'hint'));
      t.appendChild(span('Only rii runs here, no shell: status · rollouts · rollout · preflight · health · logs · system · rollback · dock · stop · run · help.\n', 'hint'));
      t.appendChild(span('Rollouts started here show up in the rollout panel and in the log.\n\n', 'hint'));
      // checked once when the server started: the commands above cannot run without the rii command-line tool
      if (S.info.rii_missing) t.appendChild(span(`${S.info.rii_missing}\n\n`, 'err'));
    }
    termScroll(true);
    View.freshDirty = true;
    for (const k of Object.keys(dirty)) dirty[k] = true;
    flush();
  }

  function connect() {
    const es = new EventSource('/api/stream');
    es.onmessage = (ev) => {
      let m;
      try { m = JSON.parse(ev.data); } catch (_) { return; }
      handle(m.t, m.d);
    };
    es.onopen = () => { $('#conn').hidden = true; };
    es.onerror = () => { $('#conn').hidden = false; };
  }

  // ───────── telemetry & motion ─────────
  function animPos(a, now) {
    const k = a.dur > 0 ? clamp((now - a.t0) / a.dur, 0, 1) : 1;
    let dh = ((a.to.h - a.from.h + 540) % 360) - 180;
    return { x: a.from.x + (a.to.x - a.from.x) * k, y: a.from.y + (a.to.y - a.from.y) * k, h: a.from.h + dh * k };
  }

  // Telemetry comes off the network: what the page walks as a list or reads as an object must be one, whatever was sent.
  function cleanTel(v) {
    if (v.derived != null && !Array.isArray(v.derived)) v.derived = [];
    if (v.pads != null) v.pads = Array.isArray(v.pads) ? v.pads.filter((p) => p && typeof p === 'object') : [];
    for (const k of ['link', 'dist_hubs_m']) if (v[k] != null && (typeof v[k] !== 'object' || Array.isArray(v[k]))) v[k] = {};
    if (!(Array.isArray(v.pos_m) && Number.isFinite(v.pos_m[0]) && Number.isFinite(v.pos_m[1]))) v.pos_m = null;
    return v;
  }

  function onTel(v) {
    if (!v || typeof v !== 'object') return;
    const name = v.device;
    if (typeof name !== 'string' || !name || name === '__proto__') return;
    cleanTel(v);
    S.tel[name] = v;
    if (v.kind === 'drone' && v.pos_m) {
      const now = performance.now();
      const a = S.anim[name];
      const to = { x: v.pos_m[0], y: v.pos_m[1], h: v.heading_deg || 0 };
      const jump = a && Math.hypot(a.to.x - to.x, a.to.y - to.y) > 400;
      if (!a || jump) S.anim[name] = { from: to, to, t0: now, dur: 0 };
      else S.anim[name] = { from: animPos(a, now), to, t0: now, dur: clamp(now - a.t0, 50, 1500) };
      const tr = S.trails[name] || (S.trails[name] = []);
      if (jump) tr.length = 0;
      const clk = v.sim_t ?? v.t;
      tr.push([to.x, to.y, clk]);
      while (tr.length > 300 || (tr.length && tr[0][2] < clk - TRAIL_S)) tr.shift();
    }
    dirty.cards = true;
    dirty.legend = true;
  }

  // ───────── header ─────────
  function kpi(id, v, s, cls) {
    const e = $(id);
    e.querySelector('.v').textContent = v;
    e.querySelector('.s').textContent = s || '';
    e.classList.remove('good', 'warn', 'bad');
    if (cls) e.classList.add(cls);
  }

  function renderHdr() {
    const h = S.hdr;
    const fl = h.flight || {};
    if (h.drones) kpi('#k-air', `${h.airborne} / ${h.drones}`, 'in the air', h.airborne === 0 ? 'bad' : '');
    else kpi('#k-air', '–', 'no flight data');
    const fr = h.fresh;
    if (fr) {
      $('#k-fresh .k').textContent = `Fresh ≤ ${mins(fr.target_s)}`;
      const n = (fr.sectors || []).length;
      // Every cell starts "seen at T+0": until a full target has passed the number says nothing about the patrol.
      const warm = h.sim_t != null && h.sim_t < fr.target_s;
      if (warm) kpi('#k-fresh', '–', `warming up · ${simT(h.sim_t)} of ${mins(fr.target_s)}`);
      else kpi('#k-fresh', `${Math.round(fr.share * 100)} %`, `${fr.sectors_fresh}/${n} sectors ≥ 95 %`, fr.share >= 0.9 ? 'good' : fr.share >= 0.7 ? 'warn' : 'bad');
      $('#k-fresh').title = `Freshness: the share of the patrol area (weighted by priority) that a camera saw within the last ${mins(fr.target_s)}, the site's target.\nA sector counts as fresh when 95 % of it was seen within that time.\nThe first ${mins(fr.target_s)} of a run only warm the number up: every cell starts as just seen.`;
    } else kpi('#k-fresh', '–', '');
    if (h.alarms != null) kpi('#k-alarms', String(h.alarms), `${h.boats_found} boat · ${h.false_alarms} false`, h.false_alarms > 2 ? 'warn' : '');
    else kpi('#k-alarms', '–', '');
    if (h.wind) {
      kpi('#k-wind', `${h.wind.speed.toFixed(1)} m/s`, `from ${h.wind.from}`);
    } else kpi('#k-wind', '–', fl.source === 'zenoh' ? 'not in telemetry' : '');
    if (h.sim_t != null) {
      const of = fl.minutes ? ` of ${fl.minutes} min` : '';
      const st = fl.source === 'replay' ? (fl.state === 'paused' ? ' · paused' : fl.state === 'ended' ? ' · ended' : ` · ${fl.speed}×`) : '';
      kpi('#k-sim', `T+${simT(h.sim_t)}`, `${of.trim()}${st}`.replace(/^ · /, ''));
    } else kpi('#k-sim', '–', '');

    // Sources: one chip per plane, saying what the plane really is.
    const src = S.info.sources || {};
    const fd = $('#src-fleet');
    const all = S.info.devices.length;
    const on = Object.values(S.fleet).filter((f) => f.presence === 'Online').length;
    const dot = fd.querySelector('.dot');
    dot.className = 'dot';
    if (src.fleet === 'off') {
      fd.querySelector('.v').textContent = 'off';
      fd.title = 'Fleet plane: off (no token), the agents are not asked';
    } else {
      const local = S.info.devices.every((d) => /^https?:\/\/(127\.0\.0\.1|localhost|\[::1\])[:/]/.test(d.url || ''));
      const word = isBox() ? 'box agents' : local ? 'local agents' : 'fleet agents';
      fd.querySelector('.v').innerHTML = `${word} <span class="sv-n">${on}/${all} online</span>`;
      dot.classList.add(on === all && all ? 'ok' : on ? 'warn' : 'bad');
      fd.title = `Fleet plane: ${isBox() ? 'the rii agents on the box (two hubs, drones d2-d4), whose payload is the real brain' : local ? 'rii agents on this machine' : 'rii agents'} (${src.fleet_registry || 'fleet.toml'}) over HTTP, and the rollout records. ${on} of ${all} answer. Releases, health and logs come from here, not from the flight plane.`;
    }
    const ff = $('#src-flight');
    const fdot = ff.querySelector('.dot');
    fdot.className = 'dot';
    const tag = $('#twin-tag');
    const gz = isBox() && src.flight !== 'replay';
    tag.hidden = !(gz || src.flight === 'replay');
    tag.classList.toggle('box', gz);
    tag.textContent = gz ? 'GAZEBO · PX4 SITL' : 'SIMULATED · TWIN';
    tag.title = gz ? 'The flights are real PX4 flight software and the real brain, in the Gazebo simulator on the box: a simulated world, no real aircraft.\nd2, d3, d4 are PX4 vehicles 2, 3, 4 in QGroundControl; vehicle 1 belongs to a person.' : 'This page shows a replay of a twin run: a kinematic simulation with the real patrol brain. No real aircraft.';
    if (src.flight === 'replay') {
      fdot.classList.add('replay');
      ff.querySelector('.v').textContent = 'twin replay';
      ff.title = `Flight plane: a replay of the twin run in ${src.replay}, simulated: no aircraft. Positions, battery, phases and sector claims come from the trace; state names, heading, distances, link and pads are derived.`;
    } else if (src.flight === 'zenoh') {
      fdot.classList.add(fl.state === 'live' ? 'ok' : 'warn');
      ff.querySelector('.v').innerHTML = `live · zenoh <span class="sv-n">${esc(fl.state || 'waiting')}</span>`;
      ff.title = isBox() ? 'Flight plane: live telemetry from the Zenoh bus (rii/telemetry/*), as the real brains publish it while they fly PX4 in Gazebo on the box.' : 'Flight plane: live telemetry from the Zenoh bus (rii/telemetry/*), as the brains publish it.';
    } else {
      ff.querySelector('.v').textContent = 'none';
      ff.title = 'Flight plane: no source. Start with --replay DIR or --zenoh.';
    }
    const rc = $('#replay-ctl');
    rc.hidden = src.flight !== 'replay';
    if (!rc.hidden) {
      for (const b of $$('button[data-speed]', rc)) setOn(b, Number(b.dataset.speed) === fl.speed);
      const p = rc.querySelector('[data-act=pause]');
      p.textContent = fl.paused ? '▶' : '❚❚';
      setOn(p, !!fl.paused);
    }
  }

  // ───────── cards ─────────
  function lastEvent(name) {
    for (let i = S.logs.length - 1; i >= 0 && i > S.logs.length - 3000; i--) {
      const e = S.logs[i];
      if (e.device === name && e.src !== 'payload' && e.level !== 'debug') return e;
    }
    return null;
  }

  // What a rollout left on a device stops being news once something newer landed there. Two signals, both from this page:
  //  - a `rii run` that this page started and that ended with exit 0 after the rollout began, for that device (or `--node all`);
  //  - the device's release id seen to change after the rollout was over (a run from a shell; a drone that catches up
  //    after the rollout, `device.deferred`, is the rollout's own and does not count).
  function noteRelease(v) {
    const rel = v.state && v.state.release;
    const prev = S.relSeen[v.device];
    if (!prev) S.relSeen[v.device] = { rel, at: 0 };
    else if (prev.rel !== rel) S.relSeen[v.device] = { rel, at: Date.now() / 1000 };
  }
  function lastRunJob(name) {
    let t = 0;
    for (const j of Object.values(S.jobs)) {
      if (j.code !== 0 || !/^rii run /.test(j.line || '')) continue;
      const nodes = [...String(j.line).matchAll(/--node (\S+)/g)].map((m) => m[1]);
      if (nodes.includes(name) || nodes.includes('all')) t = Math.max(t, j.finished || 0);
    }
    return t;
  }
  function outdatedBy(name, r) {
    if (lastRunJob(name) > (r.started || 0)) return true;
    const seen = S.relSeen[name];
    const deferred = (r.steps || []).some((x) => x.kind === 'device.deferred' && x.device === name);
    return !!(seen && seen.at && r.finished > 0 && seen.at > r.finished && !deferred);
  }
  // A health report is about the release that flew it: not a number for another release, nor one older than a later install.
  function healthStale(f) {
    const h = f && f.health;
    if (!h) return false;
    if (f.state && f.state.release && h.release && h.release !== f.state.release) return true;
    return Math.max(lastRunJob(f.device), (S.relSeen[f.device] || {}).at || 0) > (h.at || 0);
  }
  const checksOf = (f) => (f && !healthStale(f) ? f.checks : null);

  function latestRollout() {
    const ns = Object.keys(S.rollouts).map(Number).sort((a, b) => a - b);
    return ns.length ? S.rollouts[ns[ns.length - 1]] : null;
  }

  function verdictOf(r) {
    if (!r) return null;
    if (r.verdict !== 'running') return r.verdict;
    // The rii process this page started is still running: the rollout is going, however long the record has been quiet.
    const lr = latestRollout();
    if (lr && lr.n === r.n && running().some((j) => /^rii (rollout|run)( |$)/.test(j.line))) return 'running';
    const last = (r.steps || []).reduce((m, s) => Math.max(m, s.at || 0), r.started || 0);
    return Date.now() / 1000 - last > quietLimit(r) ? 'interrupted' : 'running';
  }

  // How long a rollout record may stay unchanged before it counts as abandoned: the release's own timeouts (a wave waits for
  // the drone to dock AND for the sortie that proves the release) with a margin, else the profile's value.
  function quietLimit(r) {
    const own = (r.sortie_timeout_seconds || 0) + (r.dock_timeout_seconds || 0) + (r.install_timeout_seconds || 0);
    return own > 0 ? own + 120 : S.info.stale_after_s || 240;
  }

  // ───────── pull: what the hubs say a drone should run, against what it reports it runs ─────────
  // Reconcile states as the drone reports them (docs/rii.md "Pull"); `none` = no hub holds a report.
  const RECON = {
    converged: { cls: 'ok', icon: '✓', word: 'converged', tip: 'Converged: it runs what is desired and has reported it.' },
    pending: { cls: 'wait', icon: '…', word: 'pending', tip: 'Pending: a newer desired state exists and the drone has not applied it yet. It switches only while docked.' },
    installing: { cls: 'run', icon: '⇩', word: 'installing', tip: 'Installing: pixi is making the new release environment ready. The old payload keeps running.' },
    settling: { cls: 'run', icon: '◔', word: 'settling', tip: 'Settling: it has switched and waits for its first health report under the new release.' },
    'fetch-failed': { cls: 'bad', icon: '✗', word: 'fetch failed', tip: 'Fetch failed: no hub gave it the release (hub down, drone busy). It tries again on its next look.' },
    refused: { cls: 'bad', icon: '✗', word: 'refused', tip: 'Refused: the drone refused the new environment and kept what it had.' },
    'self-rollback': { cls: 'warn', icon: '↺', word: 'self-rollback', tip: 'Self-rollback: the new release failed on the drone, so it went back to the previous one by itself. That generation is not tried again.' },
    idle: { cls: 'idle', icon: '–', word: 'nothing desired', tip: 'No desired state was written for this drone.' },
    direct: { cls: 'idle', icon: '↧', word: 'installed directly', tip: 'Installed directly (rii run), not through the hubs: no desired state exists for it, so there is nothing for the hubs to compare. This is normal after a direct install.' },
    held: { cls: 'warn held', icon: '⊘', word: 'held', tip: 'Held by the compatibility gate: this device does not satisfy what the release requires, so it was not written a desired state and fetches nothing. It keeps running what it runs and will not converge until the device or the release changes. Not the same as pending (which catches up by itself) or deferred (away from the pad).' },
    none: { cls: 'idle', icon: '?', word: 'no report', tip: 'No hub holds a report from this drone yet.' },
    unread: { cls: 'idle', icon: '?', word: 'hubs not read', tip: 'This page could not read at least one hub, so it does not know what the hubs hold about this drone. Nothing is claimed about the drone itself; the hub cards say what failed.' },
  };
  const PRES_CLS = { Online: 'ok', Stale: 'warn', Offline: 'bad', Unknown: 'idle' };
  const PRES_TIP = 'Presence from the age of the drone\'s last report, as `rii status` does: Online up to a third of the presence window, Stale up to the window, Offline beyond it or with no report.';
  const ageWord = (s) => (s == null ? null : s < 90 ? `${Math.round(s)} s` : s < 5400 ? `${Math.round(s / 60)} min` : `${Math.round(s / 3600)} h`);
  const relName = (id) => (id ? `${shortId(id)}${projectOf(id) ? ' ' + projectOf(id) : ''}` : '—');

  function pullFacts(name) {
    const p = (S.pull.drones || {})[name];
    if (!p) return null;
    let d = p.desired;
    const r = p.report;
    const dr = d && d.rollout ? S.rollouts[d.rollout] : null;
    const superseded = !!(dr && outdatedBy(name, dr));
    if (superseded) d = null;
    let key = r ? (superseded ? 'idle' : RECON[r.state] ? r.state : 'idle') : 'none';
    // A report that is older than the desired state cannot say "converged" for it: the drone has not acted on that
    // generation yet (it is away, or silent). Shown as pending, and the tooltip says what the last report really said.
    const behind = !!(r && d && r.generation < d.generation && ['converged', 'idle', 'settling'].includes(key));
    const said = behind ? r.state : null;
    if (behind) key = 'pending';
    // A field the desired state leaves empty asks nothing: only a set field can differ.
    // The gate: the drone says so itself, or the latest rollout held it (it was then not written a desired state).
    const hold = heldReason(name);
    if (key === 'held' || (hold && ['idle', 'converged'].includes(key))) key = 'held';
    const relNe = !!(d && d.release && (!r || d.release !== r.release) && key !== 'held');
    // "none" is the desired state "run with no model": it differs only while a model is still reported.
    const modNe = !!(d && d.model && (d.model === 'none' ? !!(r && r.model) : (!r || d.model !== r.model)));
    const direct = (superseded || key === 'idle') && !d && !!(r && r.release);
    const unread = !r && p.presence === 'Unknown';
    return { unread, p, d, r, key, said, hold: key === 'held' ? (r && r.reason) || hold || '' : '', direct, superseded, rec: unread ? RECON.unread : direct ? RECON.direct : RECON[key], relNe, modNe: modNe && key !== 'held', drift: relNe || modNe, age: p.age, presence: r ? p.presence : unread ? 'Unknown' : 'Offline' };
  }

  // The unmet requirements the latest rollout held this drone for (None: it did not).
  function heldReason(name) {
    const lr = latestRollout();
    if (!lr) return '';
    const row = (lr.devices || []).find((x) => x.device === name && x.held);
    if (row) return row.held;
    const st = (lr.steps || []).filter((x) => x.kind === 'device.held' && x.device === name).pop();
    return st ? String(st.what || '').replace(/^(HELD, no desired state written|held): /, '') : '';
  }

  // What a device reports about itself (Report.facts), one line; a value that could not be read is `?`, a virtual package it was checked for and lacks is `none`.
  function factsLine(f) {
    if (!f) return '<span class="d">no facts reported</span>';
    const set = f.set || {};
    const pick = (k) => { for (const n of [k, `__${k}`]) if (set[n] !== undefined) return set[n] === 'unknown' ? null : set[n]; return undefined; };
    const virt = (k) => {
      const o = pick(k);
      if (o !== undefined) return o === null ? '?' : o;
      if (f.packages == null) return '?';
      return f.packages[`__${k}`] ?? 'none';
    };
    const plat = pick('platform');
    const parts = [['platform', plat === undefined ? f.platform || '?' : plat === null ? '?' : plat], ['glibc', virt('glibc')], ['cuda', virt('cuda')]];
    for (const k of ['osx', 'linux']) if (f.packages && f.packages[`__${k}`] != null) parts.push([k, virt(k)]);
    for (const [k, v] of Object.entries(set)) if (!['platform', 'glibc', 'cuda', 'osx', 'linux'].some((n) => k === n || k === `__${n}`)) parts.push([k, v === 'unknown' ? '?' : v]);
    return parts.map(([k, v]) => (k === 'platform' ? `<b>${esc(v)}</b>` : `${esc(k)} <b>${esc(v)}</b>`)).join(' <span class="d">·</span> ');
  }

  function presChip(pf) {
    const a = pf.age == null ? (pf.unread ? 'hubs not read' : 'no report') : ageWord(pf.age);
    return `<span class="pres ${PRES_CLS[pf.presence]}" title="${esc(`${pf.presence}: ${pf.unread ? 'the hubs could not be read, so there is no fact about this drone' : pf.age == null ? 'no hub holds a report from it' : 'last report ' + a + ' ago'}\n${PRES_TIP}`)}"><i class="dot ${PRES_CLS[pf.presence]}"></i>${esc(pf.presence)} · ${esc(a)}</span>`;
  }
  const reconChip = (pf) => `<span class="rc ${pf.rec.cls}" title="${esc(pf.rec.tip + (pf.said ? `\nIts last report (${pf.said}, generation ${pf.r.generation}) is older than the desired generation ${pf.d.generation}: it has not acted on the newer one yet.` : '') + (pf.r && pf.r.reason && !pf.superseded ? '\nReason: ' + pf.r.reason : pf.hold ? '\nUnmet: ' + pf.hold : ''))}">${pf.rec.icon} ${esc(pf.rec.word)}</span>`;
  const genChip = (pf) => (pf.d ? `<span class="gen" title="${esc(`Generation ${pf.d.generation} of the desired state${pf.r ? `; the drone has acted on ${pf.r.generation} and seen ${pf.r.seen_generation}` : ''}. It only goes up; the highest one wins.`)}">gen ${pf.d.generation}${pf.r && pf.r.generation !== pf.d.generation ? `<i> · acted ${pf.r.generation}</i>` : ''}</span>` : '');

  // desired against actual, readable without words: equal = one green tick, different = amber "want ≠ runs".
  function wantRuns(pf, long) {
    if (pf.unread) return '<span class="wr idle" title="The hubs could not be read, so what is desired and what runs is not known to this page">hubs not read: desired and installed unknown</span>';
    if (!pf.d) return pf.key === 'held' ? `<span class="wr idle" title="${esc(pf.hold)}">held: nothing was written for it</span>` : pf.direct ? '<span class="wr idle" title="rii run puts the release on the drone itself; the hubs hold no desired state for it">installed directly, not through the hubs</span>' : '<span class="wr idle">nothing desired, nothing installed</span>';
    const rel = (id) => `<span class="wv">${esc(long ? relName(id) : shortId(id))}</span>`;
    const mod = (m) => `<span class="wv">${esc(m ? modelName(m) : '—')}</span>`;
    const parts = [];
    if (pf.relNe) parts.push(`<span class="wr ne" title="Desired release ${esc(pf.d.release)}\nActual release ${esc((pf.r && pf.r.release) || 'none reported')}"><b>want</b> ${rel(pf.d.release)}<em>≠</em><b>runs</b> ${rel(pf.r && pf.r.release)}</span>`);
    else if (pf.d.release) parts.push(`<span class="wr eq" title="Desired and actual release are the same: ${esc(pf.d.release)}">✓ ${rel(pf.d.release)}</span>`);
    if (pf.modNe) parts.push(`<span class="wr ne" title="Desired model ${esc(pf.d.model)}\nActual model ${esc((pf.r && pf.r.model) || 'none reported')}"><b>model</b> ${mod(pf.d.model)}<em>≠</em> ${mod(pf.r && pf.r.model)}</span>`);
    else if (pf.d.model) parts.push(`<span class="wr eq" title="Desired and actual model are the same: ${esc(pf.d.model)}">✓ ${mod(pf.d.model)}</span>`);
    return parts.join('') || '<span class="wr idle">nothing to run</span>';
  }

  function pullCompact(name) {
    const pf = pullFacts(name);
    if (!pf) return '';
    return `<div class="pl">${reconChip(pf)}${genChip(pf)}${presChip(pf)}</div><div class="pw">${wantRuns(pf, false)}</div>`;
  }

  function fetchedText(r) {
    const f = r && r.fetched;
    if (!f) return null;
    return `${f.hub} · ${bytes(f.bytes)} · ${f.ms} ms${f.skipped && f.skipped.length ? ` · skipped ${f.skipped.join('; ')}` : ''}`;
  }

  // The rows of the expanded card and the inspector.
  function pullRows(name) {
    const pf = pullFacts(name);
    if (!pf) return '<div class="kv"><span class="k"></span><span class="v d">the fleet plane is off: the hubs are not read</span></div>';
    const { d, r } = pf;
    const row = (k, v, t) => `<div class="kv"><span class="k">${k}</span><span class="v wrap" ${t ? `title="${esc(t)}"` : ''}>${v}</span></div>`;
    let h = row('state', `${reconChip(pf)} ${presChip(pf)}`);
    if (pf.unread) return h + row('hubs', '<span class="tx-warn">not read: ' + esc(Object.entries(S.pull.hubs || {}).filter(([, x]) => !x.ok).map(([n, x]) => `${n}: ${x.error || 'no answer'}`).join(' · ')) + '</span>');
    h += row('desired', !d && pf.direct ? '<span class="d">none: installed directly, not through the hubs</span>' : d ? `${esc(relName(d.release))}${d.model ? ` · model ${esc(modelName(d.model))}` : ''} <span class="d">· gen ${d.generation}${d.rollout ? ` · rollout #${d.rollout}${d.wave ? ` wave ${d.wave}` : ''}` : ' · by hand'}</span>` : '<span class="d">none on any hub</span>', d && d.note);
    h += row('actual', r ? `${esc(relName(r.release))}${r.model ? ` · model ${esc(modelName(r.model))}` : ''} <span class="d">· ${r.running ? 'running' : 'stopped'} · ${r.docked ? 'on pad' : 'away'}</span>` : '<span class="d">no report</span>');
    h += row('match', wantRuns(pf, true));
    if (r) h += row('generation', `desired ${d ? d.generation : '—'} · acted on ${r.generation} · seen ${r.seen_generation}`, 'The generation of the desired state: the drone acted on the one it last applied, and has seen the highest one it read from any hub.');
    const why = pf.direct && pf.superseded ? '' : (r && r.reason) || pf.hold;
    if (why) h += row(pf.key === 'held' ? 'held for' : 'reason', `<span class="${/^(bad|warn)/.test(pf.rec.cls) ? 'tx-bad' : ''}">${esc(why)}</span>`);
    if (r) h += row('facts', factsLine(r.facts), r.facts ? `What the device reported about itself (the compatibility gate reads this).\nsource: ${r.facts.source || '?'}${r.facts.packages ? '\n' + Object.entries(r.facts.packages).map(([k, v]) => `${k}=${v}`).join('  ') : ''}` : 'This device has not reported facts (an older agent).');
    const ft = fetchedText(r);
    h += row('fetched', ft ? esc(ft) : '<span class="d">nothing fetched for this generation</span>', 'Where it got the release for this generation (home hub first, then the others).');
    if (r) h += row('seen by', `${esc(pf.p.reported_to || '—')} <span class="d">· report from ${esc(clock(r.at))}</span>`, 'The hub that holds the newest report of this drone.');
    return h;
  }

  function presenceDot(f) {
    if (!f) return '<i class="dot" title="not polled"></i>';
    const c = f.presence === 'Online' ? 'ok' : f.presence === 'Stale' ? 'warn' : 'bad';
    return `<i class="dot ${c}" title="agent ${esc(f.presence)}${f.error ? ': ' + esc(f.error) : ''}"></i>`;
  }

  const isBox = () => S.info.profile === 'box';
  const vehicle = (name) => { const d = S.info.devices.find((x) => x.name === name); return isBox() && d && d.kind === 'drone' && d.index ? d.index : null; };

  function flightLabel() {
    const s = (S.info.sources || {}).flight;
    return s === 'replay' ? 'Flight · twin replay' : s === 'zenoh' ? 'Flight · zenoh' : 'Flight · no source';
  }

  // A device that stopped publishing keeps its last frame on the server. Seconds since that frame arrived (by this machine's
  // clock, `rx`), once past the limit; 0 while it is fresh. Only the Zenoh source can go quiet: a replay is paused or over by its own controls.
  const NO_DATA_S = 10;
  function silentFor(t) {
    if (!t || (S.info.sources || {}).flight !== 'zenoh' || !(t.rx > 0)) return 0;
    const s = Date.now() / 1000 - t.rx;
    return s > NO_DATA_S ? s : 0;
  }
  const noDataBadge = (t) => {
    const q = silentFor(t);
    return q ? `<span class="badge nodata" title="No frame from this device for ${esc(Math.round(q))} s: what the card shows is its last one">no data for ${esc(dur(Math.round(q)))}</span>` : '';
  };

  function droneCard(d) {
    const name = d.name;
    const t = S.tel[name];
    const f = S.fleet[name];
    const st = f && f.state;
    const lr = latestRollout();
    // The badge says what this drone is doing in a rollout that is going. Once the rollout is over (done, rolled back,
    // interrupted) the drone is a drone again: the rollout panel keeps the record, the card does not wear it.
    const canary = !!(lr && lr.canary === name && verdictOf(lr) === 'running' && !outdatedBy(name, lr));
    const human = t && (t.human === true || t.state === 'MANUAL');
    let h = `<div class="card-h">${devIcon(name, 'di-card')}<span class="name">${esc(name)}</span>`;
    h += t && t.state ? `<span class="badge bs-${esc(t.state)}" title="${esc(STATE_NOTE[t.state] || '')}">${esc(t.state)}</span>` : '<span class="badge ghost">no flight data</span>';
    h += noDataBadge(t);
    if (canary) h += `<span class="badge canary" title="the canary of rollout ${lr.n}, which is still running">CANARY</span>`;
    if (human) h += '<span class="badge human" title="a person flies this drone">HUMAN IN CONTROL</span>';
    if (t && t.battery != null) {
      const b = t.battery;
      h += `<span class="batt ${b < 0.2 ? 'crit' : b < 0.35 ? 'low' : ''}" title="battery"><span class="bar"><i data-w="${clamp(b, 0, 1)}"></i></span>${Math.round(b * 100)}%</span>`;
    }
    h += sysButton(name) + '</div>';
    if (S.sel !== name) return h + compactBody(name, f, t);

    const derived = t && t.derived ? `derived here: ${t.derived.join(', ')}` : '';
    h += `<div class="sect" title="${esc(derived)}">${esc(flightLabel())}</div>`;
    if (t) {
      const sec = t.sector != null ? `S${t.sector}${t.sector_owned ? '' : ' (bid)'}` : 'no sector';
      // The home hub first: "home beach 239 m · hill 911 m".
      const dh = Object.entries(t.dist_hubs_m || {}).sort((a, b) => (b[0] === t.home_hub) - (a[0] === t.home_hub));
      const hubsTxt = dh.map(([k, v]) => `${esc(k.replace(/^hub-/, ''))} ${Math.round(v)} m${k === t.home_hub ? ' ⌂' : ''}`).join(' · ');
      const hubsTitle = dh.map(([k, v]) => `${k}: ${Math.round(v)} m${k === t.home_hub ? ' (home)' : ''}`).join('\n');
      h += `<div class="kv"><span class="k">where</span><span class="v" title="${esc(`sector ${t.sector ?? '—'}${t.sector_owned ? ' (owned)' : ''}\n${hubsTitle}`)}">${esc(sec)} · ${hubsTxt || 'home ' + esc(t.home_hub || '—')}</span></div>`;
      const link = t.link || {};
      const word = (v) => (v == null ? '—' : String(v).replace(/^none \(.*\)$/, 'none'));
      h += `<div class="kv"><span class="k">link</span><span class="v" title="px4: ${esc(link.px4 ?? '—')}\ngcs: ${esc(link.gcs ?? '—')}">peers ${esc(link.peers ?? '—')} · px4 ${esc(word(link.px4))} · gcs ${esc(word(link.gcs))}</span></div>`;
      const alt = Array.isArray(t.pos_m) && t.pos_m[2] != null ? ` · alt ${Math.round(t.pos_m[2])} m` : '';
      const rc = t.return_cost != null ? ` · return ${Math.round(t.return_cost * 100)} %` : '';
      h += `<div class="kv"><span class="k">motion</span><span class="v" title="speed · heading · altitude above the sea · return = the share of the battery the way home takes in the mean wind">${num(t.vel_mps, 1)} m/s · ${Math.round(t.heading_deg || 0)}°${alt}${esc(rc)}</span></div>`;
    } else {
      h += '<div class="kv"><span class="k"></span><span class="v d">no telemetry for this drone</span></div><div class="kv"><span class="k"></span><span class="v"></span></div><div class="kv"><span class="k"></span><span class="v"></span></div>';
    }

    h += `<div class="sect" title="What the hubs say this drone should run, against what it reports it runs">Pull · desired vs actual</div>${pullRows(name)}`;
    const hl = f && f.health;
    const sortie = hl ? `<span class="sx" title="the last health report of the payload">sortie ${esc(hl.sortie)}${hl.stub ? ' · stub' : ''} · ${esc(ago(hl.at))}</span>` : '';
    h += `<div class="sect">Agent · ${f ? esc(f.presence.toLowerCase()) : 'not polled'} ${presenceDot(f)}${sortie}</div>`;
    if (st) {
      const proj = projectOf(st.release);
      const run = st.running ? 'running' : 'stopped';
      const dock = st.docked ? 'on pad' : 'away';
      h += `<div class="kv"><span class="k">release</span><span class="v" title="${esc(st.release || '')}">${esc(shortId(st.release))}${proj ? ' ' + esc(proj) : ''} <span class="d">· ${run} · ${dock}</span></span></div>`;
      const m = st.model ? `${esc(modelName(st.model))} <span class="d">${esc(modelHash(st.model))}</span>` : '<span class="d">—</span>';
      const env = libsLine(st.libs) || (st.env ? plainEnv(st.env) : '—');
      h += `<div class="kv"><span class="k">model</span><span class="v">${m}</span></div>`;
      h += `<div class="kv"><span class="k">env</span><span class="v" title="${esc(st.env || '')}">${esc(env)}</span></div>`;
    } else {
      h += `<div class="kv"><span class="k">release</span><span class="v d">${f ? esc(f.error || 'no answer') : 'the fleet plane is off'}</span></div><div class="kv"><span class="k"></span><span class="v"></span></div><div class="kv"><span class="k"></span><span class="v"></span></div>`;
    }
    h += `<div class="chips">${compactChips(checksOf(f), 'no health report yet')}</div>`;
    h += lastHtml(name);
    return h;
  }

  // The compact card: the state, the battery (header) and ONE health number, plus the rollout line while one runs.
  function compactBody(name, f, t) {
    const w = worstCheck(checksOf(f));
    let h = '<div class="cmp">';
    if (w) h += `<span class="hc ${w.verdict === 'red' ? 'red' : 'green'}" title="${esc(chipTitle(w))}">${esc(LABEL[w.name] || w.name)} <b>${esc(num(w.value))}</b>${w.verdict === 'red' ? ' <i>' + esc(boundText(w)) + '</i>' : ''}</span>`;
    else h += '<span class="hc skip" title="the payload has not reported its health yet">no health report</span>';
    const loc = t && t.state === 'CHARGING' ? 'on pad' : t && t.sector != null ? `S${t.sector}${t.sector_owned ? '' : ' (bid)'}` : '';
    if (loc) h += `<span class="cmp-loc" title="${esc(t && t.state === 'CHARGING' ? 'On a pad, charging: it flies when charged.' : `Sector ${t.sector}: the part of the map this drone patrols${t.sector_owned ? '' : '. (bid) = it has bid for the sector and does not own it yet'}.`)}">${esc(loc)}</span>`;
    if (f && f.presence && f.presence !== 'Online') h += `<span class="cmp-loc bad">agent ${esc(f.presence.toLowerCase())}</span>`;
    h += '</div>';
    h += pullCompact(name);
    const lr = latestRollout();
    if (lr && verdictOf(lr) === 'running') {
      const p = progressOf(lr, name);
      h += `<div class="cmp-ro ${p.bad ? 'bad' : ''}" title="${esc(p.text)}">${esc(p.text)}</div>`;
    }
    return h;
  }

  function sysButton(name) {
    return `<button type="button" class="sysb" data-sys="${esc(name)}" title="System: what ${esc(name)} is and runs — host, drivers, environment, packages">sys</button>`;
  }

  function lastHtml(name) {
    const e = lastEvent(name);
    if (!e) return '<div class="last">—</div>';
    return `<div class="last" title="${esc(e.text)}"><span class="kind">${esc(e.kind)}</span> ${esc(e.text)} · ${esc(ago(e.t))}</div>`;
  }

  // A hub as the distribution point: the desired records and reports it holds, its release cache, who fetched from it,
  // and which drones' records it holds in an older generation than another hub (read repair has not reached it yet).
  function hubPull(name) {
    const hp = (S.pull.hubs || {})[name];
    if (!hp) return null;
    const newest = {};
    for (const x of Object.values(S.pull.hubs)) for (const [dv, g] of Object.entries(x.gens || {})) newest[dv] = Math.max(newest[dv] || 0, g);
    const behind = Object.keys(newest).sort().filter((dv) => hp.gens[dv] == null || hp.gens[dv] < newest[dv]).map((dv) => ({ dev: dv, has: hp.gens[dv] ?? null, newest: newest[dv] }));
    const fetchedBy = drones().map((x) => x.name).filter((n) => { const r = ((S.pull.drones || {})[n] || {}).report; return r && r.fetched && r.fetched.hub === name; });
    return { hp, behind, fetchedBy };
  }

  function hubCard(d) {
    const name = d.name;
    const t = S.tel[name];
    const f = S.fleet[name];
    const st = f && f.state;
    const site = S.site && S.site.hubs.find((h) => h.device === name);
    let h = `<div class="card-h">${devIcon(name, 'di-card')}<span class="name"${vehicle(name) ? ` title="${esc(`${name} is PX4 vehicle ${vehicle(name)} in QGroundControl`)}"` : ''}>${esc(name)}${vehicle(name) ? `<i class="veh">PX4 #${vehicle(name)}</i>` : ''}</span><span class="badge ghost">HUB</span>`;
    h += noDataBadge(t) + sysButton(name) + '</div>';
    if (S.sel !== name) {
      const nn = site ? site.pads : 2;
      const pp = t && t.pads ? t.pads : [];
      const used = pp.filter((p) => p.occupied_by).length;
      const cache = st ? (st.releases || []).length : null;
      let c = `<div class="cmp"><span class="hc green" title="pads in use of the pads this hub has">pads ${used}/${nn}</span>`;
      if (cache != null) c += `<span class="cmp-loc" title="releases kept in this hub's cache: the bytes the drones fetch from here">cache ${cache}</span>`;
      c += '</div>';
      const hpl = hubPull(name);
      if (hpl) {
        const { hp, behind } = hpl;
        c += hp.ok
          ? `<div class="pl"><span class="rc idle" title="Desired-state records this hub holds, one per drone. The CLI writes them to every hub; the drones read them.">${hp.desired} desired</span><span class="rc idle" title="Reports this hub holds: what each drone says it runs. Drones write them to their hubs.">${hp.reports} reports</span>${behind.length ? `<span class="rc warn" title="${esc('Older or missing records here, against another hub: ' + behind.map((b) => `${b.dev} has ${b.has ?? 'none'}, newest ${b.newest}`).join('; ') + '. A drone that reads both hubs writes the newest back (read repair).')}">↺ ${behind.length} behind</span>` : ''}</div>`
          : `<div class="pl"><span class="rc bad" title="${esc((hp.error || 'no reason given') + '\nThe hub was asked for its desired records and reports and the answer could not be used.')}">✗ hub not read</span></div>`;
      }
      const lr = latestRollout();
      if (lr && verdictOf(lr) === 'running') {
        const p = progressOf(lr, name);
        c += `<div class="cmp-ro ${p.bad ? 'bad' : ''}" title="${esc(p.text)}">${esc(p.text)}</div>`;
      }
      return h + c;
    }
    h += `<div class="sect">${esc(flightLabel().replace('Flight', 'Pads'))}</div>`;
    const n = site ? site.pads : 2;
    const pads = t && t.pads ? t.pads : Array.from({ length: n }, (_, i) => ({ pad: i + 1, occupied_by: null }));
    h += '<div class="kv"><span class="k">pads</span><span class="v"><span class="pads">';
    for (const p of pads) {
      h += p.occupied_by
        ? `<span class="pad occ t-${devClass(p.occupied_by)}">${esc(p.pad)} ${esc(p.occupied_by)}${p.charging ? ' ⚡' : ''}</span>`
        : `<span class="pad">${esc(p.pad)} free</span>`;
    }
    h += '</span></span></div>';
    if (site) {
      const secs = (S.site.sector_info || []).filter((s) => s.hub === name).map((s) => `S${s.id}`).join(' ');
      const other = S.site.hubs.filter((x) => x.device !== name).map((x) => `${x.name} ${Math.round(Math.hypot(x.x - site.x, x.y - site.y))} m`).join(' · ');
      h += `<div class="kv"><span class="k">site</span><span class="v" title="at (${Math.round(site.x)}, ${Math.round(site.y)}) m, ${site.z} m above the sea; home of ${esc(secs)}">${esc(secs)} · z ${Math.round(site.z)} m · ${esc(other)}</span></div>`;
    }
    h += `<div class="sect">Agent · ${f ? esc(f.presence.toLowerCase()) : 'not polled'} ${presenceDot(f)}</div>`;
    if (st) {
      const cache = st.releases || [];
      const named = cache.map((r) => projectOf(r) || shortId(r));
      h += `<div class="kv"><span class="k">cache</span><span class="v" title="${esc(cache.join('\n'))}">${cache.length} release${cache.length === 1 ? '' : 's'}${cache.length ? ': ' + esc(named.slice(-4).reverse().join(' · ')) : ''}</span></div>`;
      h += `<div class="kv"><span class="k">payload</span><span class="v">${st.release ? esc(shortId(st.release)) + (st.running ? ' · running' : ' · stopped') : '<span class="d" title="a hub stores the releases for its drones; it runs no payload">none (cache only)</span>'}</span></div>`;
    } else {
      h += `<div class="kv"><span class="k">cache</span><span class="v d">${f ? esc(f.error || 'no answer') : 'the fleet plane is off'}</span></div>`;
    }
    const hpl = hubPull(name);
    h += '<div class="sect" title="A hub holds what the drones read and fetch: it is the distribution point of the pull path">Pull · distribution point</div>';
    if (hpl) {
      const { hp, behind, fetchedBy } = hpl;
      const row = (k, v, t) => `<div class="kv"><span class="k">${k}</span><span class="v wrap" ${t ? `title="${esc(t)}"` : ''}>${v}</span></div>`;
      if (!hp.ok) h += row('hub', `<span class="tx-bad">${esc(hp.error || 'no answer')}</span>`);
      h += row('holds', `${hp.desired} desired record${hp.desired === 1 ? '' : 's'} · ${hp.reports} report${hp.reports === 1 ? '' : 's'}`, 'Desired-state records (written by the CLI) and reports (written by the drones) kept on this hub, as files.');
      const ci = st && st.cache;
      if (ci) h += row('releases', `${ci.releases} release${ci.releases === 1 ? '' : 's'} · ${ci.models} model${ci.models === 1 ? '' : 's'} · ${esc(bytes(ci.bytes))}`, 'The release cache: what the drones fetch from this hub, byte for byte.');
      h += row('served', fetchedBy.length ? esc(fetchedBy.join(' · ')) : '<span class="d">no drone fetched from here for its current generation</span>', 'Drones whose last fetch came from this hub.');
      h += row('repair', behind.length ? `<span class="tx-warn">${esc(behind.map((b) => `${b.dev} has gen ${b.has ?? 'none'}, newest ${b.newest}`).join(' · '))}</span>` : '<span class="d">in step with the other hubs</span>', 'Read repair: a hub that is behind another one is caught up by the next drone that reads both.');
    } else h += '<div class="kv"><span class="k"></span><span class="v d">the fleet plane is off: the hubs are not read</span></div>';
    h += lastHtml(name);
    return h;
  }

  function renderCards() {
    const box = $('#cards');
    const order = [...drones(), ...hubs()];
    if (box.children.length !== order.length) {
      box.textContent = '';
      for (const d of order) {
        const c = document.createElement('div');
        c.className = 'card';
        c.dataset.dev = d.name;
        c.tabIndex = 0;
        c.setAttribute('role', 'button');
        c.addEventListener('click', (e) => {
          if (e.target.closest('[data-sys]')) return openSys(d.name);
          select(S.sel === d.name ? null : d.name);
        });
        c.addEventListener('keydown', (e) => {
          if (e.target !== c) return;
          if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); select(S.sel === d.name ? null : d.name); }
        });
        box.appendChild(c);
      }
    }
    for (const c of box.children) {
      const d = order.find((x) => x.name === c.dataset.dev);
      if (!d) continue;
      // Only a card whose markup changed is rebuilt: a rebuild every 200 ms dropped clicks, tooltips and focus.
      const html = d.kind === 'drone' ? droneCard(d) : hubCard(d);
      if (c._html !== html) {
        c._html = html;
        c.innerHTML = html;
        for (const i of c.querySelectorAll('[data-w]')) i.style.width = `${Number(i.dataset.w) * 100}%`;
      }
      const f = S.fleet[d.name];
      c.classList.toggle('sel', S.sel === d.name);
      c.setAttribute('aria-expanded', String(S.sel === d.name));
      c.classList.toggle('open', S.sel === d.name);
      c.classList.toggle('off', !!f && f.presence === 'Offline');
      c.classList.toggle('nodata', silentFor(S.tel[d.name]) > 0);
      const pf = d.kind === 'drone' ? pullFacts(d.name) : null;
      c.classList.toggle('drift', !!pf && pf.drift);
    }
  }

  function select(name) {
    S.sel = name;
    const chip = $('#log-dev');
    chip.textContent = name ? `${name} ✕` : 'whole fleet';
    setOn(chip, !!name);
    S.out = !!name;
    $('#log-out').checked = S.out;
    rebuildLog = true;
    dirty.cards = true;
    flush();
  }

  // ───────── rollout panel ─────────
  function stepsOf(r, dev) {
    return (r.steps || []).filter((s) => s.device === dev);
  }

  function devStatus(r, dev) {
    let s = 'pending';
    for (const x of stepsOf(r, dev)) {
      switch (x.kind) {
        case 'device.updated': s = 'updated'; break;
        case 'health.green': s = 'green'; break;
        case 'health.red': case 'device.refused': s = s === 'selfback' ? 'selfback' : 'red'; break;
        case 'device.deferred': s = 'deferred'; break;
        case 'device.held': s = 'held'; break;
        case 'rollback.self': s = 'selfback'; break;
        case 'rollback.pending': s = 'back-pending'; break;
        case 'rollback.done': s = s === 'selfback' ? 'selfback' : s === 'red' ? 'red-back' : 'back'; break;
        case 'rollback.verified': s = s === 'selfback' ? 'selfback' : s.startsWith('red') ? 'red-back-ok' : 'back-ok'; break;
        case 'rollback.failed': s = 'red'; break;
        default: break;
      }
    }
    return s;
  }

  const DEV_ICON = { pending: '', updated: ' ↑', green: ' ✓', red: ' ✗', back: ' ↺', 'back-ok': ' ↺✓', 'red-back': ' ✗↺', 'red-back-ok': ' ✗↺✓', deferred: ' ◷', held: ' ⊘', selfback: ' ↺ self', 'back-pending': ' ↺ ◷' };
  const DEV_CLASS = { pending: '', updated: 'updated', green: 'green', red: 'red', back: 'back', 'back-ok': 'back', 'red-back': 'red', 'red-back-ok': 'red', deferred: 'deferred', held: 'held', selfback: 'back', 'back-pending': 'deferred' };
  const DEV_TITLE = {
    held: 'held by the compatibility gate: it does not satisfy the release, so nothing was written for it and it keeps what it runs',
    pending: 'not touched', updated: 'updated, flying its sortie', green: 'health green', red: 'health RED',
    deferred: 'away from the pad: not gated. The desired state waits on the hubs and it catches up when it docks', selfback: 'the new release failed on the drone, so it went back to the previous one by itself',
    'back-pending': 'away from the pad while the rollout was rolled back: the hubs hold the old release for it, it never fetches the rejected one',
    back: 'rolled back', 'back-ok': 'rolled back; the old release reports again', 'red-back': 'RED, rolled back', 'red-back-ok': 'RED, rolled back; the old release reports again',
  };

  // What a device is doing for the latest rollout, from the rollout record (steps) and the agents' own events
  // (release.fetch, env.install, env.installed ...). Nothing here is guessed: a stage is lit by an event that happened.
  const STAGES = [['pack', 'packing'], ['hubs', 'uploading to hubs'], ['fetch', 'fetching'], ['env', 'installing environment'], ['switch', 'switching'], ['sortie', 'sortie'], ['health', 'health']];
  function agentEvents(dev, since) {
    const out = [];
    for (let i = S.logs.length - 1; i >= 0 && i > S.logs.length - 4000; i--) {
      const e = S.logs[i];
      if (e.t < since - 2) break;
      if (e.device === dev && e.src === 'agent' && /^(release|env|rollback)\./.test(e.kind || '')) out.push(e);
    }
    return out.reverse();
  }
  function progressOf(r, dev) {
    const steps = r.steps || [];
    const final = verdictOf(r) !== 'running';
    const isHub = dev.startsWith('hub');
    const hasK = (k) => steps.some((x) => x.kind === k);
    const mine = steps.filter((x) => x.device === dev);
    const mk = (k) => mine.some((x) => x.kind === k);
    const hubSteps = steps.filter((x) => x.kind === 'hub.cached' || x.kind === 'hub.failed');
    const preflighting = hasK('preflight.start') && !(r.preflight === 'green' || r.preflight === 'red');
    const packed = hasK('rollout.start');
    const hubsDone = hubSteps.length >= hubs().length || hasK('wave.start');
    const inWave = steps.some((x) => x.kind === 'wave.start' && new RegExp(`[ ,:]${dev}(,|$)`).test(x.what || ''));
    const ev = isHub ? [] : agentEvents(dev, r.started || 0);
    const evK = (re) => ev.find((e) => re.test(e.kind));
    const fetched = evK(/^release\.fetch$/) || mine.find((x) => x.kind === 'release.fetch');
    const fetchFailed = evK(/^release\.fetch_failed$/);
    const envStart = evK(/^env\.install$/);
    const envDone = evK(/^env\.(installed|skipped|ready)$/);
    const updated = mk('device.updated');
    const healthStep = mine.find((x) => /^health\.(green|red)$/.test(x.kind) || x.kind === 'device.refused');
    const rolled = mine.find((x) => /^rollback\./.test(x.kind));
    const direct = packed && hubsDone && hubSteps.length === 0 && hasK('wave.start');
    const home = (S.tel[dev] && S.tel[dev].home_hub) || null;
    // Per stage: done | active | skip | pending | red
    const st = { pack: 'pending', hubs: 'pending', fetch: 'pending', env: 'pending', switch: 'pending', sortie: 'pending', health: 'pending' };
    st.pack = packed ? 'done' : 'active';
    if (packed) st.hubs = direct ? 'skip' : hubsDone ? 'done' : 'active';
    let text = preflighting ? 'pre-flight in the twin' : !packed ? (r.preflight === 'red' ? 'pre-flight RED, nothing was packed' : 'packing the release') : '';
    if (isHub) {
      const hs = hubSteps.find((x) => x.device === dev);
      if (packed && !hs && !final) text = 'uploading to hubs · receiving the release';
      else if (hs) { st.hubs = hs.kind === 'hub.cached' ? 'done' : 'red'; text = hs.kind === 'hub.cached' ? 'release stored in the hub\'s cache' : 'could not store the release'; }
      else if (packed) text = 'the rollout ended before the upload';
      return { st, text, pips: ['pack', 'hubs'], bad: hs && hs.kind === 'hub.failed' };
    }
    if (packed && !hubsDone && !final) text = 'uploading to hubs';
    if (hubsDone && !inWave && !updated) text = final ? 'not reached' : `queued · waiting for its wave`;
    let bad = false;
    if (inWave || updated) {
      st.fetch = fetched || updated ? 'done' : fetchFailed ? 'red' : 'active';
      st.env = envDone || updated ? (envStart || envDone ? 'done' : 'skip') : envStart ? 'active' : 'pending';
      st.switch = updated ? 'done' : st.fetch === 'done' && st.env !== 'active' && st.env !== 'pending' ? 'active' : 'pending';
      if (st.fetch === 'done' && st.env === 'pending' && !updated) st.switch = 'active';
      st.sortie = updated ? (healthStep ? 'done' : 'active') : 'pending';
      st.health = healthStep ? (healthStep.kind === 'health.green' ? 'done' : 'red') : 'pending';
      const hubOf = fetched ? (fetched.data && fetched.data.hub) || (/from (hub-[a-z0-9]+)/.exec(fetched.text || fetched.what || '') || [])[1] : null;
      if (healthStep) { bad = healthStep.kind !== 'health.green'; text = bad ? `health RED · ${(healthStep.what || '').replace(/^health RED — /, '').slice(0, 80)}` : 'health green'; }
      else if (updated) text = 'sortie · flying the new release, waiting for its health report';
      else if (st.switch === 'active') text = 'switching to the new release';
      else if (st.env === 'active') text = 'installing the environment (pixi install --locked)';
      else if (fetchFailed && !fetched) { bad = true; text = `fetching: ${(fetchFailed.text || '').slice(0, 90)}`; }
      else text = `fetching from ${hubOf || home || 'a hub'}${hubOf ? ' ✓' : ''}`;
      if (fetched && !healthStep && !updated && st.env !== 'active') text = `fetched from ${hubOf || 'a hub'} · switching`;
    }
    if (mk('device.current')) return { st, text: 'already runs it · nothing was written to it, nothing was judged', pips: STAGES.map((x) => x[0]), bad: false };
    const heldStep = mine.find((x) => x.kind === 'device.held');
    if (heldStep) return { st, text: `held by the compatibility gate · ${String(heldStep.what || '').replace(/^(HELD, no desired state written|held): /, '')}`, pips: STAGES.map((x) => x[0]), bad: false };
    if (mk('device.deferred') && !rolled) { text = 'away from the pad · will catch up when it docks'; bad = false; }
    const pend = mine.find((x) => x.kind === 'rollback.pending');
    const selfb = mine.find((x) => x.kind === 'rollback.self');
    if (pend) return { st, text: 'away while the rollout was rolled back · gets the old release when it docks', pips: STAGES.map((x) => x[0]), bad: false };
    if (selfb) return { st, text: `went back by itself · ${(selfb.what || '').replace(/^the drone judged itself and went back on its own: /, '').slice(0, 80)}`, pips: STAGES.map((x) => x[0]), bad: true };
    if (rolled) { text = rolled.kind === 'rollback.verified' ? 'rolled back · the old release reports again' : rolled.kind === 'rollback.failed' ? 'ROLLBACK FAILED' : 'rolling back'; bad = bad || rolled.kind === 'rollback.failed'; }
    return { st, text, pips: STAGES.map((x) => x[0]), bad };
  }
  function progressRows(r) {
    const rows = [];
    for (const d of [...hubs(), ...drones()]) {
      const p = progressOf(r, d.name);
      const pips = p.pips.map((k) => {
        const lab = STAGES.find((x) => x[0] === k)[1];
        return `<i class="pip ${p.st[k]}" title="${esc(lab)}: ${esc(p.st[k])}"></i>`;
      }).join('');
      rows.push(`<div class="rp-row ${p.bad ? 'bad' : ''}"><span class="rp-n t-${devClass(d.name)}">${esc(d.name)}</span><span class="rp-pips">${pips}</span><span class="rp-t" title="${esc(p.text)}">${esc(p.text)}</span></div>`);
    }
    return `<div class="rp" title="One line per device: packing → uploading to hubs → fetching → installing environment → switching → sortie → health. Each stage lights when the rollout record or the agent reports it.">${rows.join('')}</div>`;
  }

  // [device, unmet requirements] the gate held in this rollout.
  const heldList = (r) => {
    const out = [];
    for (const x of r.devices || []) if (x.held) out.push([x.device, x.held]);
    for (const x of r.steps || []) if (x.kind === 'device.held' && !out.some((o) => o[0] === x.device)) out.push([x.device, String(x.what || '').replace(/^(HELD, no desired state written|held): /, '')]);
    return out;
  };
  const devsDeferred = (r) => (r.steps || []).filter((x) => x.kind === 'device.deferred').map((x) => x.device);

  // The pull steps in plain words. The record's own sentence stays in the tooltip.
  const genOf = (s) => (/generation (\d+)/.exec(s.what || '') || [])[1];
  const PLAIN = {
    'release.desired': (s) => `${s.device} is now meant to run ${(/release (\w+)/.exec(s.what || '') || [])[1] ? shortId((/release (\w+)/.exec(s.what))[1]) : 'the new release'}${genOf(s) ? ` (generation ${genOf(s)})` : ''}; written to the hubs`,
    'device.deferred': (s) => `${s.device} was away from the pad. It will catch up when it docks; this is not a failure`,
    'device.current': (s) => `${s.device} already runs it. Nothing was written to it and it was not judged`,
    'rollback.self': (s) => `${s.device} went back to its previous release by itself: ${String(s.what || '').replace(/^the drone judged itself and went back on its own: /, '')}`,
    'rollback.pending': (s) => `${s.device} is away. The rollback waits for it on the hubs; it goes back when it docks and never fetches the rejected release`,
    'rollout.partial': (s) => `Partial: ${partialWords(s)}`,
    'rollout.requires': (s) => `The release needs: ${String(s.what || '').replace(/^the release needs: /, '')}`,
    'device.held': (s) => `${s.device} is held: ${String(s.what || '').replace(/^(HELD, no desired state written|held): /, '')}. It was not written a desired state and keeps running what it runs`,
    'rollout.held': (s) => `The rollout is held: ${String(s.what || '').replace(/^rollout HELD: /, '')}`,
  };
  const devsDeferredText = (s) => (/PARTIAL: (.+?) not on the pad/.exec(s.what || '') || [])[1] || 'the drones that were away';
  // The partial verdict's two kinds of "not green everywhere", told apart: deferred (away from the pad, converges by itself)
  // and held (the gate: does not converge until the device or the release changes).
  function partialWords(s) {
    const t = String(s.what || '');
    const def = /not gated, converging when they dock: ([^;]+)/.exec(t);
    const hold = /HELD, will not converge[^:]*: (.+)$/.exec(t);
    const parts = ['every drone that may run it is green'];
    if (def) parts.push(`deferred (away from the pad, they catch up by themselves when they dock): ${def[1]}`);
    if (hold) parts.push(`held (the gate: they do NOT converge until the device or the release changes): ${hold[1]}`);
    return parts.join('; ');
  }
  const PLAIN_ICON = { 'release.desired': '→', 'device.current': '=', 'device.deferred': '◷', 'rollback.self': '↺', 'rollback.pending': '◷', 'rollout.partial': '◐', 'rollout.requires': '≥', 'device.held': '⊘', 'rollout.held': '⊘' };
  const PLAIN_CLS = { 'release.desired': '', 'device.current': '', 'device.deferred': 'wait', 'rollback.self': 'warn', 'rollback.pending': 'wait', 'rollout.partial': 'wait', 'rollout.requires': '', 'device.held': 'warn', 'rollout.held': 'warn' };
  function stepsHtml(r) {
    const all = (r.steps || []).filter((s) => PLAIN[s.kind]);
    if (!all.length) return '';
    // Of the desired records only the last one per drone is news; the earlier generations are in the log.
    // They fold into one line, the notable steps come first.
    const notable = all.filter((s) => s.kind !== 'release.desired');
    const des = all.filter((s, i) => s.kind === 'release.desired' && !all.slice(i + 1).some((x) => x.kind === 'release.desired' && x.device === s.device));
    const li = (cls, ic, t, text) => `<li class="${cls}" title="${esc(t)}"><i>${ic}</i><span>${esc(text)}</span></li>`;
    let rows = notable.map((s) => li(PLAIN_CLS[s.kind], PLAIN_ICON[s.kind], `${s.kind}: ${s.what}`, PLAIN[s.kind](s))).join('');
    if (des.length) {
      const rel = (/release (\w+)/.exec(des[des.length - 1].what || '') || [])[1];
      rows += li('', '→', des.map((s) => `${s.kind}: ${s.device}: ${s.what}`).join('\n'), `Desired state on the hubs${rel ? ' for ' + shortId(rel) : ''}: ${des.map((s) => `${s.device} generation ${genOf(s) || '?'}`).join(' · ')}`);
    }
    return `<ul class="steps-pull" title="The pull steps of this rollout in plain words (hover a line for the record's own sentence)">${rows}</ul>`;
  }

  // What the hubs say about each drone at the end of the rollout (the record's devices[]).
  function deviceRows(r) {
    const ds = r.devices || [];
    if (!ds.length) return '';
    const rows = ds.map((x) => {
      const relNe = !!(x.desired_release && x.desired_release !== x.actual_release);
      const modNe = !!(x.desired_model && (x.desired_model === 'none' ? !!x.actual_model : x.desired_model !== x.actual_model));
      let key = x.held ? 'held' : RECON[x.state] ? x.state : 'idle';
      // desired is not actual and the drone's last word was "converged": it has not acted on the newer state yet
      if ((relNe || modNe) && ['converged', 'idle', 'settling'].includes(key)) key = 'pending';
      const rc = RECON[key];
      const rel = relNe ? `<span class="wr ne"><b>want</b> <span class="wv">${esc(shortId(x.desired_release))}</span><em>≠</em><b>runs</b> <span class="wv">${esc(shortId(x.actual_release))}</span></span>` : `<span class="wr eq">✓ <span class="wv">${esc(shortId(x.desired_release || x.actual_release))}</span></span>`;
      const mod = modNe ? `<span class="wr ne"><b>model</b> <span class="wv">${esc(modelName(x.desired_model))}</span><em>≠</em> <span class="wv">${esc(modelName(x.actual_model) || '—')}</span></span>` : x.desired_model ? `<span class="wr eq">✓ <span class="wv">${esc(modelName(x.desired_model))}</span></span>` : '';
      return `<div class="dt-row ${relNe || modNe ? 'drift' : ''}"><span class="dt-n t-${devClass(x.device)}">${esc(x.device)}</span><span class="rc ${rc.cls}" title="${esc(rc.tip)}">${rc.icon} ${esc(rc.word)}</span><span class="dt-wr">${rel}${mod}</span><span class="gen" title="Generation ${x.generation} of this drone's desired state: the number goes up with every write and the highest one wins">gen ${x.generation}</span><span class="dt-f" title="${esc(`where it fetched the release from · its last report was at ${clock(x.last_seen)}`)}">${x.fetched_from ? '⇣ ' + esc(x.fetched_from.replace(/^hub-/, '')) : ''}</span>${x.reason || x.held ? `<span class="dt-r" title="${esc(x.reason || x.held)}">${esc(x.reason || x.held)}</span>` : ''}</div>`;
    }).join('');
    return `<div class="dt" title="Each drone as the hubs showed it when the rollout ended: desired state against what the drone reported">${rows}</div>`;
  }

  function stepBox(cls, icon, title, body) {
    return `<div class="st ${cls}"><div class="t"><span class="ic">${icon}</span>${esc(title)}</div>${body}</div>`;
  }

  function renderRollout() {
    const list = Object.values(S.rollouts).sort((a, b) => b.n - a.n);
    const hist = $('#ro-hist');
    hist.innerHTML = list
      .map((r) => {
        const v = verdictOf(r);
        const what = r.kind === 'model' ? modelName(r.artifact) : baseName(r.project) || shortId(r.artifact);
        return `<li data-n="${r.n}" class="${S.roSel === r.n ? 'sel' : ''}" title="${esc(r.project || '')} ${esc(r.artifact)}"><span class="n">#${r.n}</span><span class="badge v-${esc(v)}">${esc(v.toUpperCase())}</span><span class="p">${esc(r.kind === 'model' ? 'model ' : '')}${esc(what)}</span></li>`;
      })
      .join('') || '<li class="empty">—</li>';
    const cur = S.roSel != null && S.rollouts[S.roSel] ? S.rollouts[S.roSel] : list[0];
    const meta = $('#ro-meta');
    const vb = $('#ro-verdict');
    const box = $('#ro-current');
    if (!cur) {
      meta.textContent = '';
      vb.innerHTML = '';
      box.innerHTML = '<div class="empty">No rollout yet. Run one from the terminal below, or with <code>pixi run rii rollout …</code>.</div>';
      return;
    }
    const v = verdictOf(cur);
    if (v === 'unreadable') {
      // The file is on the disk and cannot be read: there is no record to draw, only the reason.
      meta.textContent = `#${cur.n} · its record cannot be read`;
      vb.innerHTML = `<span class="badge v-unreadable">UNREADABLE</span>`;
      box.innerHTML = `<div class="reason bad" title="${esc(cur.reason || '')}"><span class="rk">reason</span> ${esc(cur.reason || '—')}. The file is left as it is, and rii does not number a rollout over it.</div>`;
      return;
    }
    const end = cur.finished > 0 ? cur.finished : Date.now() / 1000;
    const what = cur.kind === 'model' ? `model ${modelName(cur.artifact)} on ${baseName(cur.project) || '?'}` : `code ${baseName(cur.project) || ''} ${shortId(cur.artifact)}`;
    meta.textContent = `#${cur.n} · ${what} · ${clock(cur.started)} · ${dur(end - cur.started)}${S.roSel != null ? ' · (picked from history)' : ''}`;
    vb.innerHTML = `<span class="badge v-${esc(v)}">${esc(v.toUpperCase())}</span>`;

    const steps = cur.steps || [];
    const has = (k) => steps.some((s) => s.kind === k);
    const final = v !== 'running';
    // Pre-flight
    let pf;
    const pfStep = steps.filter((s) => s.kind && s.kind.startsWith('preflight.')).pop();
    if (cur.preflight === 'green') pf = stepBox('green', '✓', 'Pre-flight · twin', `<div class="x" title="${esc(pfStep && pfStep.what)}">${esc(((pfStep && /on all (\d+) runs/.exec(pfStep.what)) || [])[1] ? `green on all ${/on all (\d+) runs/.exec(pfStep.what)[1]} runs` : 'green')}</div>`);
    else if (cur.preflight === 'red') pf = stepBox('red', '✗', 'Pre-flight · twin', `<div class="x" title="${esc(pfStep && pfStep.what)}">${esc(pfStep ? pfStep.what.replace(/^pre-flight /, '') : 'RED')}</div>`);
    else if (String(cur.preflight || '').startsWith('not run')) pf = stepBox('skipped', '–', 'Pre-flight · twin', `<div class="x" title="${esc(cur.preflight)}">skipped · ${esc(cur.kind === 'model' ? 'model only' : 'not asked for')}</div>`);
    else if (has('preflight.start')) pf = stepBox(final ? 'red' : 'active', final ? '✗' : '…', 'Pre-flight · twin', `<div class="x">${esc(final ? 'did not finish' : 'flying the candidate in the twin…')}</div>`);
    else pf = stepBox(final ? 'skipped' : 'pending', '–', 'Pre-flight · twin', '<div class="x">—</div>');

    // Waves
    const ds = drones().map((d) => d.name);
    let off = 0;
    const started = steps.filter((s) => s.kind === 'wave.start').length;
    const waves = (cur.waves || []).map((size, k) => {
      const devs = ds.slice(off, off + size);
      off += size;
      const st = devs.map((d) => devStatus(cur, d));
      let cls, icon;
      if (st.some((s) => s.startsWith('red'))) { cls = 'red'; icon = '✗'; }
      else if (st.some((s) => s === 'selfback' || s === 'back' || s.startsWith('back-ok'))) { cls = 'back'; icon = '↺'; }
      else if (st.some((s) => s === 'held')) { cls = 'held'; icon = '⊘'; }
      else if (st.some((s) => s === 'deferred' || s === 'back-pending')) { cls = 'deferred'; icon = '◷'; }
      else if (st.length && st.every((s) => s === 'green')) { cls = 'green'; icon = '✓'; }
      else if (started > k) { cls = final ? 'skipped' : 'active'; icon = final ? '–' : '…'; }
      else { cls = final ? 'skipped' : 'pending'; icon = '–'; }
      const chips = devs.map((d, i) => `<span class="dv ${DEV_CLASS[st[i]]}" title="${esc(DEV_TITLE[st[i]])}">${esc(d)}${DEV_ICON[st[i]]}</span>`).join('');
      const note = final && started <= k && cls === 'skipped' ? '<span class="dv" title="the rollout stopped before this wave">not started</span>' : '';
      return stepBox(cls, icon, k === 0 ? `Wave 1 · canary` : `Wave ${k + 1}`, `<div class="devs">${chips}${note}</div>`);
    });
    const vIcon = { green: '✓', partial: '◐', held: '⊘', 'rolled-back': '↺', 'red-preflight': '✗', failed: '✗', running: '…', interrupted: '?' }[v] || '';
    const vCls = { green: 'green', partial: 'deferred', held: 'held', 'rolled-back': 'back', 'red-preflight': 'red', failed: 'red', running: 'active', interrupted: 'skipped' }[v] || '';
    const verdict = stepBox(vCls, vIcon, 'Verdict', `<div class="x"><b>${esc(v.toUpperCase())}</b></div>`);

    let reason;
    if (v === 'green') reason = `<div class="reason"><span class="rk">result</span> the whole fleet runs ${esc(cur.kind === 'model' ? modelName(cur.artifact) : shortId(cur.artifact))}</div>`;
    else if (v === 'partial') {
      const held = heldList(cur);
      const def = devsDeferred(cur).filter((d) => !held.some((h) => h[0] === d));
      const bits = ['green on every drone that may run it'];
      if (def.length) bits.push(`<b>deferred</b> (away from the pad, catches up by itself when it docks): ${esc(def.join(', '))}`);
      if (held.length) bits.push(`<b>held</b> by the compatibility gate (does NOT converge until the device or the release changes): ${held.map(([d, w]) => `${esc(d)}: ${esc(w)}`).join(' | ')}`);
      reason = `<div class="reason wrapr" title="${esc(cur.reason || '')}"><span class="rk">partial</span> ${bits.join('; ')}.${held.length ? '' : ' Not a failure.'}</div>`;
    } else if (v === 'held') reason = `<div class="reason wrapr" title="${esc(cur.reason || '')}"><span class="rk">held</span> ${esc(cur.reason || 'the canary cannot run this release')}. Nothing was written to any hub and no device was touched.</div>`;
    else if (v === 'running') {
      const last = steps[steps.length - 1];
      reason = `<div class="reason"><span class="rk">now</span> ${esc(last ? (last.device ? last.device + ': ' : '') + last.what : 'starting…')}</div>`;
    } else if (v === 'interrupted') reason = `<div class="reason bad"><span class="rk">reason</span> the record has not changed for over ${esc(dur(quietLimit(cur)))} while it was running, and no rii of this page is running (was rii stopped?)</div>`;
    else reason = `<div class="reason bad" title="${esc(cur.reason || '')}"><span class="rk">reason</span> ${esc(cur.reason || '—')}</div>`;
    const hubsSteps = steps.filter((s) => s.kind === 'hub.cached' || s.kind === 'hub.failed');
    const hubLine = hubsSteps.length ? ` <span class="rk">· hub cache</span> ${hubsSteps.map((s) => `${esc(s.device.replace(/^hub-/, ''))} ${s.kind === 'hub.cached' ? '✓' : '✗'}`).join(' ')}` : '';
    const checks = (cur.canary_checks || []).length ? `<div class="chips ro-checks"><span class="hc skip">canary ${esc(cur.canary || '')}</span>${chipsHtml(cur.canary_checks)}</div>` : '';
    box.innerHTML = `<div class="stepper">${pf}${waves.join('')}${verdict}</div>${reason.replace('</div>', hubLine + '</div>')}${(cur.devices || []).length && v !== 'running' ? '' : progressRows(cur)}${deviceRows(cur)}${stepsHtml(cur)}${checks}`;
  }

  // ───────── log ─────────
  function passes(e) {
    if (S.sel) {
      if (e.device !== S.sel) {
        const mention = e.device === 'fleet' && e.src === 'rollout' && new RegExp(`\\b${S.sel}\\b`).test(e.text);
        if (!mention) return false;
      }
    }
    if (e.src === 'payload' && !S.out) return false;
    return (LEVELS[e.level] ?? 1) >= LEVELS[S.level];
  }

  function logRow(e) {
    const r = document.createElement('div');
    r.className = `lr ${e.level}${e.src === 'payload' ? ' out' : ''}`;
    const sim = e.sim_t != null ? ` · T+${simT(e.sim_t)}` : '';
    r.title = `${new Date(e.t * 1000).toLocaleString()}${sim} · ${e.src}`;
    const ic = kindOf(e.device) ? Ico.use(iconOf(e.device), 'di-log') : '<i class="di di-log"></i>';
    const boat = e.data && e.data.boat === true ? Ico.use('boat', 'di-log t-boat', 'a boat (twin truth)') : '';
    r.innerHTML = `<span class="ts">${esc(clock(e.t))}</span><span class="dv-n t-${devClass(e.device)}">${ic}${esc(e.device)}</span><span class="src">${esc(SRC[e.src] || e.src)}</span><span class="kd">${esc(e.kind)}</span><span class="tx">${boat}${esc(e.kind === 'env.skipped' ? plainEnv('skipped: no pixi.lock') + ` (${shortId((e.data || {}).release)})` : e.text)}</span>`;
    return r;
  }

  function addLog(e) {
    S.logs.push(e);
    if (S.logs.length > 6000) S.logs.splice(0, 1000);
    if (e.device && e.src !== 'payload') dirty.cards = true;
  }

  function flushLog() {
    const box = $('#log');
    if (rebuildLog) {
      rebuildLog = false;
      pendingLogs = [];
      box.textContent = '';
      const frag = document.createDocumentFragment();
      const rows = [];
      for (let i = S.logs.length - 1; i >= 0 && rows.length < 1500; i--) if (passes(S.logs[i])) rows.push(S.logs[i]);
      rows.reverse().forEach((e) => frag.appendChild(logRow(e)));
      box.appendChild(frag);
      if (!rows.length) box.innerHTML = '<div class="empty">Nothing at this level yet.</div>';
      S.unseen = 0;
      setFollow(true);
      return;
    }
    if (!pendingLogs.length) return;
    const add = pendingLogs.filter(passes);
    pendingLogs = [];
    if (!add.length) return;
    const emptyEl = box.querySelector('.empty');
    if (emptyEl) emptyEl.remove();
    const frag = document.createDocumentFragment();
    add.forEach((e) => frag.appendChild(logRow(e)));
    box.appendChild(frag);
    while (box.children.length > 2000) box.removeChild(box.firstChild);
    if (S.follow) box.scrollTop = box.scrollHeight;
    else {
      S.unseen += add.length;
      const more = $('#log-more');
      more.hidden = false;
      more.textContent = `${S.unseen} new ↓`;
    }
  }

  let programmaticScroll = false;
  function setFollow(on) {
    S.follow = on;
    const b = $('#log-follow');
    setOn(b, on);
    b.textContent = on ? '● follow' : '❚❚ paused';
    if (on) {
      S.unseen = 0;
      $('#log-more').hidden = true;
      const box = $('#log');
      programmaticScroll = true;
      box.scrollTop = box.scrollHeight;
      requestAnimationFrame(() => { programmaticScroll = false; });
    }
  }

  // ───────── terminal ─────────
  const termEl = () => $('#term');
  const ANSI = /\x1b\[([0-9;]*)m/g;

  function highlight(parent, text, cls) {
    // The verdict words of rii, coloured; the text itself stays as rii wrote it.
    const re = /\b(GREEN|ROLLED-BACK|RED-PREFLIGHT|FAILED|RED)\b/g;
    let last = 0, m;
    while ((m = re.exec(text))) {
      if (m.index > last) parent.appendChild(span(text.slice(last, m.index), cls));
      parent.appendChild(span(m[0], m[0] === 'GREEN' ? 'w-green' : m[0] === 'ROLLED-BACK' ? 'w-amber' : 'w-red'));
      last = m.index + m[0].length;
    }
    if (last < text.length) parent.appendChild(span(text.slice(last), cls));
  }

  function span(text, cls) {
    const s = document.createElement('span');
    if (cls) s.className = cls;
    s.textContent = text;
    return s;
  }

  function ansi(parent, text, base) {
    // SGR colours only; any other escape sequence is dropped.
    text = text.replace(/\x1b\[[0-9;?]*[A-Za-ln-z]/g, '');
    let st = { fg: null, b: false, d: false };
    let last = 0, m;
    ANSI.lastIndex = 0;
    const emit = (s) => {
      if (!s) return;
      if (!st.fg && !st.b && !st.d) return highlight(parent, s, base);
      parent.appendChild(span(s, [base, st.fg ? `a${st.fg}` : '', st.b ? 'a-b' : '', st.d ? 'a-d' : ''].filter(Boolean).join(' ')));
    };
    while ((m = ANSI.exec(text))) {
      emit(text.slice(last, m.index));
      for (const c of (m[1] || '0').split(';').map(Number)) {
        if (c === 0) st = { fg: null, b: false, d: false };
        else if (c === 1) st.b = true;
        else if (c === 2) st.d = true;
        else if (c === 22) { st.b = false; st.d = false; }
        else if ((c >= 30 && c <= 37) || (c >= 90 && c <= 97)) st.fg = c;
        else if (c === 39) st.fg = null;
      }
      last = ANSI.lastIndex;
    }
    emit(text.slice(last));
  }

  function nearBottom(el) {
    return el.scrollTop + el.clientHeight >= el.scrollHeight - 40;
  }

  function termScroll(force) {
    const t = termEl();
    if (force || t._stick !== false) t.scrollTop = t.scrollHeight;
  }

  // The terminal follows its output until the user scrolls up (t._stick, set by the scroll listener);
  // the pane changing height (the presets arriving) must not count as scrolling away.
  function termChunk(c, live) {
    const t = termEl();
    const stick = t._stick !== false;
    const frag = document.createDocumentFragment();
    if (c.s === 'cmd') frag.appendChild(span(c.x, 'cmd'));
    else if (c.s === 'sys') frag.appendChild(span(c.x, 'sys'));
    else ansi(frag, c.x, c.s === 'err' ? 'err' : '');
    t.appendChild(frag);
    while (t.childNodes.length > 6000) t.removeChild(t.firstChild);
    if (live && stick) t.scrollTop = t.scrollHeight;
  }

  function termLocal(line, error, pre = 'rii ') {
    const t = termEl();
    t.appendChild(span(`$ ${pre}${line}\n`, 'cmd'));
    t.appendChild(span(`refused: ${error}\n`, 'refused'));
    t.scrollTop = t.scrollHeight;
  }

  function running() {
    return Object.values(S.jobs).filter((j) => j.state === 'running').sort((a, b) => a.id - b.id);
  }

  async function runLine(line) {
    line = line.trim();
    if (!line) return;
    if (S.hist[S.hist.length - 1] !== line) S.hist.push(line);
    S.histAt = S.hist.length;
    const r = await post('/api/term', { line }).catch((e) => ({ ok: false, body: { error: String(e) } }));
    if (!r.ok) termLocal(line.replace(/^(pixi run )?rii\s+/, ''), r.body.error || 'refused');
  }

  function renderJob() {
    const run = running();
    const el = $('#job');
    $('#term-stop').disabled = !run.length;
    if (run.length) {
      const j = run[run.length - 1];
      el.className = 'job run';
      el.textContent = `running: ${j.line} · ${dur(Date.now() / 1000 - j.started)}${run.length > 1 ? ` (+${run.length - 1})` : ''}`;
      el.title = run.map((x) => x.line).join('\n');
    } else {
      const last = Object.values(S.jobs).sort((a, b) => b.id - a.id)[0];
      el.className = 'job';
      el.textContent = last ? `${last.code != null ? 'exit ' + last.code : last.state} · ${last.line}` : '';
      el.title = last ? `the last command: rii ${last.line}` : '';
      el.classList.toggle('bad', !!last && last.code !== 0);
    }
  }

  // The action buttons by CATEGORY: one picture and one colour per category, the same on every button of it (and in the
  // legend), so a glance says what a click does. The category name comes first in every tooltip.
  const CATS = {
    look: 'Look only',
    direct: 'Direct install',
    rollout: 'Rollout',
    world: 'Simulated world',
    hotswap: 'Hot swap on drone 1',
    viewer: 'Open a viewer',
    flight: 'Flight command',
  };
  const CAT_HELP = {
    look: 'reads state, changes nothing',
    direct: 'rii run: straight onto the named devices, no hubs, no waves, no rollback',
    rollout: 'rii rollout: through the hubs, canary wave first, health gates, automatic rollback',
    world: 'changes the Gazebo world or the scene, not the fleet\'s software',
    hotswap: 'replaces the live detector model on the camera drone, outside rii',
    viewer: 'starts or opens another program',
    flight: 'commands drones directly, outside rii',
  };
  const CAT_SHORT = { look: 'look only', direct: 'direct install', rollout: 'rollout', world: 'simulated world', hotswap: 'hot swap · drone 1', viewer: 'open a viewer', flight: 'flight command' };
  const LIVE_CAT = { qgc: 'viewer', rerun: 'viewer', 'model-none': 'hotswap', 'model-good': 'hotswap', 'model-blind': 'hotswap', 'light-day': 'world', 'light-evening': 'world', status: 'look', 'fleet-home': 'flight', 'fleet-resume': 'flight', 'fleet-status': 'flight', 'fleet-release-1': 'flight', 'fleet-take-1': 'flight' };
  const CONFIRM_MS = 5000;
  const TERM_HINT = { box: 'rollout payloads/brain-px4-demo-high --skip-preflight --wind=0,0 --gust 0', local: 'status · rollouts · rollout payloads/brain-v2 --waves 1,3 · --help' };

  // Runs a fixed server-side action (POST /api/live). With `confirm`, the first click only arms the button for CONFIRM_MS
  // ("click again to confirm"); the second click sends {id, confirm: true}. Returns the job id, or null when refused/armed.
  async function runLive(b, a, label) {
    if (a.confirm && !b.dataset.armed) {
      b.dataset.armed = '1';
      b.classList.add('armed');
      const pl = $('.pl', b);
      pl.textContent = 'click again to confirm';
      b._arm = setTimeout(() => disarm(b, label), CONFIRM_MS);
      return null;
    }
    disarm(b, label);
    const body = a.confirm ? { id: a.id, confirm: true } : { id: a.id };
    const r = await post('/api/live', body).catch((e) => ({ ok: false, body: { error: String(e) } }));
    if (!r.ok) { termLocal(label, r.body.error || 'refused', /^live\b/.test(label) ? '' : 'live '); return null; }
    return r.body.job;
  }
  function disarm(b, label) {
    clearTimeout(b._arm);
    if (!b.dataset.armed) return;
    delete b.dataset.armed;
    b.classList.remove('armed');
    $('.pl', b).textContent = label;
  }

  function presetButton(cat, label, title, extra = '') {
    const b = document.createElement('button');
    b.type = 'button';
    b.className = `pb c-${cat}`;
    b.dataset.cat = cat;
    b.title = `${CATS[cat]} · ${title}`.replace(/\n/g, ' · ');
    b.innerHTML = `${Ico.action(cat)}<span class="pl">${esc(label)}</span>${extra}`;
    return b;
  }

  function renderPresets() {
    const box = $('#presets');
    const busy = running().some((j) => j.exclusive);
    const live = S.info.live;
    const want = `${S.info.profile}:${(S.info.presets || []).length}:${live ? live.actions.length : 0}`;
    if (box.dataset.n !== want) {
      box.textContent = '';
      box.dataset.n = want;
      $('#term-in').placeholder = TERM_HINT[isBox() ? 'box' : 'local'];
      const used = new Set(['look']);
      // Without a box (RII_BOX) most of the LIVE row cannot run: those groups sit in one closed fold, their buttons off.
      const noBox = !!live && !live.host;
      let fold = null;
      const group = (label, cat) => {
        const el = document.createElement('div');
        el.className = `pg pg-${cat}`;
        el.innerHTML = `<span class="gl">${esc(label)}</span>`;
        let into = box;
        if (noBox && ['world', 'hotswap', 'viewer'].includes(cat)) {
          if (!fold) {
            fold = document.createElement('details');
            fold.className = 'pg-fold';
            fold.innerHTML = '<summary title="These buttons drive the box (the Linux machine that runs the simulator) or open a viewer of it. No box is set here: export RII_BOX=user@host and restart mission control.">box and viewers · need RII_BOX</summary><div class="pg-fold-body"></div>';
            box.appendChild(fold);
          }
          into = fold.lastChild;
        }
        into.appendChild(el);
        return el;
      };
      const liveBtn = (el, a) => {
        const cat = LIVE_CAT[a.id] || 'viewer';
        used.add(cat);
        const pick = /^(model|light)-/.test(a.id) ? ' The highlighted button is the last one chosen; "live status" asks the box and corrects it.' : '';
        const b = presetButton(cat, a.label, `${a.tip || a.label}${live.host ? ` (${live.host})` : ""}${pick}`);
        b.dataset.live = a.id;
        if (noBox && a.needs_box) {
          b.disabled = true;
          b.classList.add('needs-box');
          b.title = `Needs a box: export RII_BOX=user@host (the Linux machine that runs the simulator) and restart mission control. ${b.title}`;
        }
        b.addEventListener('click', async () => {
          const job = await runLive(b, a, a.label);
          const m = /^(model|light)-(.+)$/.exec(a.id);
          if (job != null && m) S.liveJobs[job] = { [m[1]]: m[2] }; // taken as chosen when the command ends with 0
        });
        el.appendChild(b);
      };
      // 1 · look only
      const quick = group('look', 'look');
      for (const [label, line, what] of [['status', 'status', 'every device: release, state, health · about 1 s'], ['rollouts', 'rollouts', 'the rollouts and their verdicts · about 1 s']]) {
        const b = presetButton('look', label, `${what} · rii ${line}`);
        b.addEventListener('click', () => runLine(line));
        quick.appendChild(b);
      }
      if (live) for (const a of live.actions.filter((x) => LIVE_CAT[x.id] === 'look')) liveBtn(quick, a);
      // 2 · direct install, 3 · rollouts (the presets, in the server's order and groups)
      const groups = [];
      for (const p of S.info.presets || []) {
        let g = groups.find((x) => x.name === p.group);
        if (!g) groups.push((g = { name: p.group, cat: p.kind === 'direct' ? 'direct' : 'rollout', items: [] }));
        g.items.push(p);
      }
      groups.sort((a, b) => (a.cat === b.cat ? 0 : a.cat === 'direct' ? -1 : 1));
      for (const g of groups) {
        const el = group(g.name, g.cat);
        for (const p of g.items) {
          const cat = p.kind === 'direct' ? 'direct' : 'rollout';
          used.add(cat);
          const ex = p.expect ? `<span class="ex v-${p.expect.toLowerCase()}">${esc(p.expect === 'RED-PREFLIGHT' ? 'RED' : p.expect === 'ROLLED-BACK' ? 'BACK' : p.expect)}</span>` : '';
          const b = presetButton(cat, p.label, `${p.tip} · rii ${p.line}${p.expect ? ` · expected ${p.expect}` : ''} · shift-click only fills the input`, ex);
          b.dataset.exclusive = '1';
          b.addEventListener('click', (e) => {
            if (e.shiftKey) {
              $('#term-in').value = p.line;
              $('#term-in').focus();
            } else if (p.action) {
              // a fixed sequence of the server (home, run, resume), not the one rii line
              const a = (live && live.actions.find((x) => x.id === p.action)) || { id: p.action };
              runLive(b, a, p.label);
            } else runLine(p.line);
          });
          el.appendChild(b);
        }
      }
      // 4 · simulated world, 5 · hot swap on drone 1, 6 · open a viewer (the LIVE row of the box, by category)
      if (live) {
        for (const [cat, label] of [['flight', 'Flight commands'], ['world', 'World'], ['hotswap', 'Hot swap · drone 1'], ['viewer', 'Viewers']]) {
          const acts = live.actions.filter((x) => LIVE_CAT[x.id] === cat);
          if (!acts.length) continue;
          const el = group(label, cat);
          for (const a of acts) liveBtn(el, a);
        }
      }
      // The legend: one line, only the categories this page has buttons for.
      const lg = document.createElement('div');
      lg.className = 'pk-legend';
      lg.title = 'What a click does, by the picture and colour of the button';
      lg.innerHTML = Object.keys(CATS).filter((c) => used.has(c)).map((c) => `<span class="pk c-${c}" title="${esc(`${CATS[c]}: ${CAT_HELP[c]}`)}">${Ico.action(c)}${esc(CAT_SHORT[c])}</span>`).join('');
      box.appendChild(lg);
    }
    for (const b of $$('button[data-live]', box)) {
      const m = /^(model|light)-(.+)$/.exec(b.dataset.live);
      b.classList.toggle('sel', !!m && S.live[m[1]] === m[2]);
    }
    for (const b of $$('button[data-exclusive]', box)) b.disabled = busy;
  }

  // The last chosen model and light are remembered in the browser; the box is the truth, so a reply to `live status`
  // ("model: boat-good.toml  light: day") overrides them.
  const LIVE_KEY = 'rii.live';
  function loadLive() {
    try {
      const v = JSON.parse(localStorage.getItem(LIVE_KEY) || 'null');
      if (v && typeof v === 'object') S.live = { model: ['none', 'good', 'blind'].includes(v.model) ? v.model : null, light: ['day', 'evening'].includes(v.light) ? v.light : null };
    } catch (_) { /* no storage */ }
  }
  function setLive(part) {
    Object.assign(S.live, part);
    try { localStorage.setItem(LIVE_KEY, JSON.stringify(S.live)); } catch (_) { /* no storage */ }
    dirty.presets = true;
  }
  function liveJobEnded(j) {
    const pend = S.liveJobs[j.id];
    if (!pend || j.state === 'running') return;
    delete S.liveJobs[j.id];
    if (j.state === 'exited' && j.code === 0) setLive(pend);
  }
  const modelWord = (t) => (/blind/.test(t) ? 'blind' : /good/.test(t) ? 'good' : /none/.test(t) ? 'none' : null);
  // Text of a finished or running `live status`: the part the page can read.
  function liveStatusText(text) {
    const m = /\bmodel:\s*(\S+)/.exec(text);
    const l = /\blight:\s*(day|evening)\b/.exec(text);
    const part = {};
    if (m && modelWord(m[1])) part.model = modelWord(m[1]);
    if (l) part.light = l[1];
    if (Object.keys(part).length) setLive(part);
  }
  function liveChunk(c) {
    const j = S.jobs[c.job];
    if (!j || !/run\.sh status$/.test(j.line || '') || (c.s !== 'out' && c.s !== 'err')) return;
    S.liveOut[c.job] = (S.liveOut[c.job] || '') + String(c.x).replace(/\x1b\[[0-9;]*m/g, '');
    liveStatusText(S.liveOut[c.job]);
  }

  // ───────── legend ─────────
  function renderLegend() {
    const el = $('#legend');
    const hdr = S.hdr;
    const T = hdr.fresh ? hdr.fresh.target_s : (S.site ? S.site.params.fresh_t : 600);
    let h = '<h3>Drones</h3>';
    for (const d of drones()) {
      const t = S.tel[d.name];
      h += `<div class="lg-row">${Ico.svg(iconOf(d.name), `di-lg t-${devClass(d.name)}`, iconTitle(d.name))}<span class="t-${devClass(d.name)}">${esc(d.name)}</span><span class="grow"></span><span>${t ? esc(t.state || '') + (t.battery != null ? ` ${Math.round(t.battery * 100)}%` : '') : '—'}</span></div>`;
    }
    h += '<h3>State</h3><div class="lg-states">';
    for (const s of ['CHARGING', 'TAKEOFF', 'TRANSIT', 'PATROL', 'INSPECT', 'HANDOVER', 'RETURN', 'LAND', 'MANUAL', 'OFFLINE']) {
      if (s === 'LAND') continue;
      h += `<div class="lg-row" title="${esc(STATE_NOTE[s])}"><i class="sw bs-${s}"></i>${esc(s === 'TAKEOFF' ? 'TAKEOFF/LAND' : s)}</div>`;
    }
    h += '</div>';
    h += `<h3>Freshness · cell age</h3><div class="ramp"></div><div class="ramp-l"><span>0</span><span>${esc(mins(T / 2))}</span><span>${esc(mins(T))}</span><span>≥${esc(mins(2 * T))}</span></div>`;
    h += '<h3>On the map</h3>';
    h += `<div class="lg-row" title="the icon of the device's type (docs/interfaces.md § Device icons), turned by its heading; the ring is its state">${Ico.svg('quad', 'di-lg t-hubi')}drone · ring = state</div>`;
    h += `<div class="lg-row">${Ico.svg('hub', 'di-lg t-hubi')}<svg class="sym" viewBox="0 0 16 12"><rect x="1" y="2" width="14" height="8" rx="1.5" fill="#0b0e12" stroke="#c9d1d9" stroke-opacity=".7"/><rect x="3" y="4" width="4" height="4" fill="rgb(66,135,245)"/><rect x="9" y="4" width="4" height="4" fill="none" stroke="#5c6773"/></svg>hub, its pads</div>`;
    h += `<div class="lg-row"><svg class="sym" viewBox="0 0 16 12"><circle cx="8" cy="6" r="5" fill="rgba(201,209,217,.08)" stroke="rgba(201,209,217,.35)"/></svg>camera footprint (${Math.round(S.site ? S.site.params.swath : 150)} m wide)</div>`;
    h += '<div class="lg-row"><svg class="sym" viewBox="0 0 16 12"><path d="M1 10 Q6 1 15 4" fill="none" stroke="rgba(201,209,217,.6)" stroke-width="1.5"/></svg>trail</div>';
    h += '<div class="lg-row"><svg class="sym" viewBox="0 0 16 12"><line x1="1" y1="6" x2="15" y2="6" stroke="#e3b341" stroke-dasharray="3 2"/></svg>way home</div>';
    h += `<div class="lg-row">${Ico.svg('boat', 'di-lg t-boat')}alarm: a boat (twin truth)</div>`;
    h += '<div class="lg-row"><svg class="sym" viewBox="0 0 16 12"><circle cx="8" cy="6" r="4.5" fill="none" stroke="#8b949e" stroke-width="1.2" stroke-dasharray="2 1.5"/></svg>alarm: nothing there</div>';
    h += '<div class="lg-row"><svg class="sym" viewBox="0 0 16 12"><circle cx="8" cy="6" r="4.5" fill="none" stroke="#e3b341" stroke-width="1.2" stroke-dasharray="2 1.5"/></svg>alarm: the source does not say what it was</div>';
    h += '<div class="lg-row"><svg class="sym" viewBox="0 0 16 12"><path d="M1 3 H8 V9 H15" fill="none" stroke="rgba(201,209,217,.5)"/></svg>sector boundary</div>';
    if (S.site) {
      h += '<h3>Sectors</h3><table class="sec-t"><tbody>';
      const fr = (hdr.fresh && hdr.fresh.sectors) || [];
      for (const s of S.site.sector_info) {
        const owner = Object.values(S.tel).find((t) => t.kind === 'drone' && t.sector === s.id && t.sector_owned);
        const f = fr.find((x) => x.id === s.id);
        h += `<tr title="hub ${esc(s.hub)} · fresh = share of its priority seen within ${esc(mins(S.site.params.fresh_t))}; p95 = the age under which 95 % of it lies"><td>S${s.id} <span class="t-hub">${esc((s.hub || '').replace(/^hub-/, ''))}</span></td><td class="t-${owner ? devClass(owner.device) : 'x'}">${owner ? esc(owner.device) : '—'}</td><td class="n">${f ? Math.round(f.fresh * 100) + '%' : '—'}</td><td class="n">${f ? simT(f.p95_age_s) : '—'}</td></tr>`;
      }
      h += '</tbody></table>';
    }
    el.innerHTML = h;
  }

  // ───────── the map ─────────
  const View = {
    cv: null, ctx: null, w: 0, h: 0, dpr: 1, side: 0, ox: 0, oy: 0,
    base: null, fresh: null, freshDirty: true, coast: [], borders: [], lastDraw: 0,
    init() {
      this.cv = $('#map');
      this.ctx = this.cv.getContext('2d');
      new ResizeObserver(() => this.resize()).observe(this.cv.parentElement);
      this.cv.addEventListener('click', (e) => this.click(e));
      this.resize();
      const loop = (ts) => {
        if (ts - this.lastDraw > 33) {
          this.lastDraw = ts;
          this.draw(ts);
        }
        requestAnimationFrame(loop);
      };
      requestAnimationFrame(loop);
    },
    resize() {
      const r = this.cv.parentElement.getBoundingClientRect();
      this.dpr = window.devicePixelRatio || 1;
      this.w = Math.max(50, r.width);
      this.h = Math.max(50, r.height);
      this.cv.width = Math.round(this.w * this.dpr);
      this.cv.height = Math.round(this.h * this.dpr);
      const pad = 10;
      this.side = Math.max(40, Math.min(this.w, this.h) - 2 * pad);
      this.ox = (this.w - this.side) / 2;
      this.oy = (this.h - this.side) / 2;
      this.base = null;
    },
    world() {
      const s = S.site;
      return s ? { W: s.cols * s.cell_m, H: s.rows * s.cell_m } : { W: 1500, H: 1500 };
    },
    // The picture shows the patrol square plus the photo's margin on every side (site.json → ortho.margin_m).
    margin() {
      return S.site && S.site.ortho ? S.site.ortho.margin_m : 0;
    },
    extent() {
      return this.world().W + 2 * this.margin();
    },
    toPx(x, y) {
      const E = this.extent(), M = this.margin();
      return [this.ox + ((x + M) / E) * this.side, this.oy + this.side - ((y + M) / E) * this.side];
    },
    m2px(m) {
      return (m / this.extent()) * this.side;
    },
    heightAt(x, y) {
      const s = S.site, cs = s.cell_m, cols = s.cols, rows = s.rows, hh = s.heights;
      const fx = x / cs - 0.5, fy = y / cs - 0.5;
      const c0 = clamp(Math.floor(fx), 0, cols - 2), r0 = clamp(Math.floor(fy), 0, rows - 2);
      const tx = clamp(fx - c0, 0, 1), ty = clamp(fy - r0, 0, 1);
      const i = r0 * cols + c0;
      return (hh[i] * (1 - tx) + hh[i + 1] * tx) * (1 - ty) + (hh[i + cols] * (1 - tx) + hh[i + cols + 1] * tx) * ty;
    },
    prepare() {
      // Once per site: the coastline (marching squares at sea level) and the sector boundaries.
      const s = S.site, cs = s.cell_m, cols = s.cols, rows = s.rows, h = s.heights;
      const coast = [];
      const lerp = (a, b) => (Math.abs(a - b) < 1e-9 ? 0.5 : a / (a - b));
      for (let r = 0; r < rows - 1; r++) {
        for (let c = 0; c < cols - 1; c++) {
          const v = [h[r * cols + c], h[r * cols + c + 1], h[(r + 1) * cols + c + 1], h[(r + 1) * cols + c]].map((x) => x - 0.01);
          const idx = (v[0] > 0 ? 1 : 0) | (v[1] > 0 ? 2 : 0) | (v[2] > 0 ? 4 : 0) | (v[3] > 0 ? 8 : 0);
          if (idx === 0 || idx === 15) continue;
          const x0 = (c + 0.5) * cs, y0 = (r + 0.5) * cs;
          const e = [
            [x0 + lerp(v[0], v[1]) * cs, y0],
            [x0 + cs, y0 + lerp(v[1], v[2]) * cs],
            [x0 + lerp(v[3], v[2]) * cs, y0 + cs],
            [x0, y0 + lerp(v[0], v[3]) * cs],
          ];
          const P = {
            1: [[3, 0]], 2: [[0, 1]], 3: [[3, 1]], 4: [[1, 2]], 5: [[3, 0], [1, 2]], 6: [[0, 2]], 7: [[3, 2]],
            8: [[2, 3]], 9: [[0, 2]], 10: [[0, 1], [2, 3]], 11: [[1, 2]], 12: [[1, 3]], 13: [[0, 1]], 14: [[0, 3]],
          }[idx];
          for (const [a, b] of P) coast.push([e[a], e[b]]);
        }
      }
      const borders = [];
      const sec = s.sectors;
      for (let r = 0; r < rows; r++) {
        for (let c = 0; c < cols; c++) {
          const i = r * cols + c;
          if (c + 1 < cols && sec[i] !== sec[i + 1]) borders.push([[(c + 1) * cs, r * cs], [(c + 1) * cs, (r + 1) * cs]]);
          if (r + 1 < rows && sec[i] !== sec[i + cols]) borders.push([[c * cs, (r + 1) * cs], [(c + 1) * cs, (r + 1) * cs]]);
        }
      }
      this.coast = coast;
      this.borders = borders;
      this.prepared = true;
    },
    loadPhoto() {
      if (this.photo || !S.site || !S.site.ortho) return;
      const im = new Image();
      this.photo = im;
      im.onload = () => { this.photoOk = true; this.base = null; };
      im.onerror = () => { this.photoFailed = true; this.base = null; };
      im.src = '/api/site/ortho.jpg';
    },
    buildBase() {
      const s = S.site;
      const N = Math.round(clamp(this.side * this.dpr, 100, 2200));
      const cv = document.createElement('canvas');
      cv.width = cv.height = N;
      const ctx = cv.getContext('2d');
      const E = this.extent(), M = this.margin();
      const k = N / E; // px per metre
      const sq = { x: M * k, y: M * k, w: this.world().W * k };
      if (this.photoOk) {
        // The real photo, dimmed and desaturated so that every overlay pops; the margin outside the patrol square dimmer still.
        ctx.imageSmoothingQuality = 'high';
        ctx.drawImage(this.photo, 0, 0, N, N);
        ctx.globalCompositeOperation = 'saturation';
        ctx.fillStyle = 'rgba(128,128,128,0.5)';
        ctx.fillRect(0, 0, N, N);
        ctx.globalCompositeOperation = 'source-over';
        ctx.fillStyle = 'rgba(8,11,15,0.40)';
        ctx.fillRect(0, 0, N, N);
        ctx.fillStyle = 'rgba(8,11,15,0.38)';
        ctx.beginPath();
        ctx.rect(0, 0, N, N);
        ctx.rect(sq.x, sq.y, sq.w, sq.w);
        ctx.fill('evenodd');
      } else {
        this.terrainBase(ctx, N);
      }
      ctx.lineCap = 'round';
      // Sector boundaries.
      ctx.strokeStyle = 'rgba(230,237,243,0.55)';
      ctx.lineWidth = Math.max(1.2, 1.3 * this.dpr);
      ctx.setLineDash([6 * this.dpr, 4 * this.dpr]);
      ctx.beginPath();
      for (const [a, b] of this.borders) {
        ctx.moveTo((a[0] + M) * k, N - (a[1] + M) * k);
        ctx.lineTo((b[0] + M) * k, N - (b[1] + M) * k);
      }
      ctx.stroke();
      ctx.setLineDash([]);
      // The patrol square.
      if (M > 0) {
        ctx.strokeStyle = 'rgba(230,237,243,0.8)';
        ctx.lineWidth = Math.max(1.5, 1.5 * this.dpr);
        ctx.strokeRect(sq.x, sq.y, sq.w, sq.w);
      }
      this.base = cv;
    },
    // Without a photo: the lidar relief and the sea, drawn from the site's own grid.
    terrainBase(ctx, N) {
      const s = S.site;
      const img = ctx.createImageData(N, N);
      const { W, H } = this.world();
      const e = s.cell_m * 0.75;
      for (let py = 0; py < N; py++) {
        const y = (1 - (py + 0.5) / N) * H;
        for (let px = 0; px < N; px++) {
          const x = ((px + 0.5) / N) * W;
          const z = this.heightAt(x, y);
          let r, g, b;
          if (z <= 0.01) {
            const k = clamp(1 + z / 6, 0, 1);
            r = 11 + 4 * k; g = 30 + 12 * k; b = 52 + 18 * k;
          } else {
            const dzx = (this.heightAt(x + e, y) - this.heightAt(x - e, y)) / (2 * e);
            const dzy = (this.heightAt(x, y + e) - this.heightAt(x, y - e)) / (2 * e);
            const shade = clamp(1 + (-dzx * -0.7 + -dzy * 0.7) * 2.2, 0.6, 1.4);
            const k = clamp(z / 90, 0, 1);
            r = (30 + 30 * k) * shade; g = (37 + 24 * k) * shade; b = (33 + 14 * k) * shade;
          }
          const o = (py * N + px) * 4;
          img.data[o] = r; img.data[o + 1] = g; img.data[o + 2] = b; img.data[o + 3] = 255;
        }
      }
      ctx.putImageData(img, 0, 0);
    },
    buildFresh() {
      const s = S.site;
      if (!S.ages || !S.ages.age || S.ages.age.length !== s.rows * s.cols) { this.fresh = null; return; }
      const T = (S.hdr.fresh && S.hdr.fresh.target_s) || s.params.fresh_t;
      const cv = this.fresh && this.fresh.width === s.cols ? this.fresh : document.createElement('canvas');
      cv.width = s.cols; cv.height = s.rows;
      const ctx = cv.getContext('2d');
      const img = ctx.createImageData(s.cols, s.rows);
      const ages = S.ages.age;
      for (let i = 0; i < ages.length; i++) {
        const c = i % s.cols, r = Math.floor(i / s.cols);
        const o = ((s.rows - 1 - r) * s.cols + c) * 4;
        const f = ages[i] / T;
        let R, G, B, A;
        if (f <= 0.5) { R = 52; G = 211; B = 153; A = 0.16; }
        else if (f <= 1) { const k = (f - 0.5) / 0.5; R = 52 + 193 * k; G = 211 - 53 * k; B = 153 - 142 * k; A = 0.16 + 0.04 * k; }
        else { const k = clamp(f - 1, 0, 1); R = 245 - 6 * k; G = 158 - 90 * k; B = 11 + 57 * k; A = 0.2 + 0.14 * k; }
        img.data[o] = R; img.data[o + 1] = G; img.data[o + 2] = B; img.data[o + 3] = Math.round(A * 255);
      }
      ctx.putImageData(img, 0, 0);
      this.fresh = cv;
    },
    click(e) {
      const r = this.cv.getBoundingClientRect();
      const mx = e.clientX - r.left, my = e.clientY - r.top;
      let best = null, bd = 18;
      for (const [name, a] of Object.entries(S.anim)) {
        const p = animPos(a, performance.now());
        const [px, py] = this.toPx(p.x, p.y);
        const d = Math.hypot(px - mx, py - my);
        if (d < bd) { bd = d; best = name; }
      }
      if (!best && S.site) {
        for (const h of S.site.hubs) {
          const [px, py] = this.toPx(h.x, h.y);
          if (Math.hypot(px - mx, py - my) < 20) best = h.device;
        }
      }
      if (best) select(S.sel === best ? null : best);
    },
    label(ctx, text, x, y, color, align = 'left') {
      ctx.font = '600 12px "SF Mono", ui-monospace, Menlo, monospace';
      if (align === 'left') {
        const w = ctx.measureText(text).width;
        if (x + w > this.w - 4) x = this.w - 4 - w;
      }
      ctx.textAlign = align;
      ctx.textBaseline = 'middle';
      ctx.lineWidth = 3;
      ctx.strokeStyle = 'rgba(11,14,18,0.85)';
      ctx.strokeText(text, x, y);
      ctx.fillStyle = color;
      ctx.fillText(text, x, y);
    },
    draw() {
      const ctx = this.ctx;
      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      ctx.fillStyle = '#0b0e12';
      ctx.fillRect(0, 0, this.w, this.h);
      if (!S.site) {
        this.label(ctx, 'loading the site…', this.w / 2, this.h / 2, '#8b949e', 'center');
        return;
      }
      if (!this.prepared) this.prepare();
      this.loadPhoto();
      if (S.site.ortho && !this.photoOk && !this.photoFailed) {
        this.label(ctx, 'loading the imagery…', this.w / 2, this.h / 2, '#8b949e', 'center');
        return;
      }
      if (!this.base) this.buildBase();
      if (this.freshDirty) { this.freshDirty = false; this.buildFresh(); }
      const { ox, oy, side } = this;
      ctx.imageSmoothingEnabled = true;
      ctx.drawImage(this.base, ox, oy, side, side);
      // The box's light is evening: the photo goes to dusk (only the photo; the cells and the drones are drawn after it).
      if (isBox() && S.live.light === 'evening') {
        ctx.fillStyle = 'rgba(38, 30, 84, .48)';
        ctx.fillRect(ox, oy, side, side);
        ctx.fillStyle = 'rgba(255, 140, 70, .10)';
        ctx.fillRect(ox, oy + side * 0.72, side, side * 0.28);
      }
      if (this.fresh && S.heat) {
        const [fx, fy] = this.toPx(0, this.world().H);
        const fw = this.m2px(this.world().W);
        ctx.imageSmoothingEnabled = false; // cells stay square: they are 30 m
        ctx.drawImage(this.fresh, fx, fy, fw, fw);
        ctx.imageSmoothingEnabled = true;
      }
      ctx.strokeStyle = '#2a3440';
      ctx.lineWidth = 1;
      ctx.strokeRect(ox + 0.5, oy + 0.5, side - 1, side - 1);
      const now = performance.now();
      const pos = {};
      for (const [name, a] of Object.entries(S.anim)) pos[name] = animPos(a, now);

      // Ways home.
      for (const [name, p] of Object.entries(pos)) {
        const t = S.tel[name];
        if (!t || !(t.state === 'RETURN' || t.state === 'LAND' || t.state === 'HANDOVER') || !t.home_hub) continue;
        const hub = S.site.hubs.find((h) => h.device === t.home_hub);
        if (!hub) continue;
        const [ax, ay] = this.toPx(p.x, p.y);
        const [bx, by] = this.toPx(hub.x, hub.y);
        ctx.setLineDash([4, 3]);
        ctx.strokeStyle = 'rgba(227,179,65,0.7)';
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.moveTo(ax, ay);
        ctx.lineTo(bx, by);
        ctx.stroke();
        ctx.setLineDash([]);
      }

      // Trails.
      for (const [name, tr] of Object.entries(S.trails)) {
        if (tr.length < 2) continue;
        const n = tr.length;
        ctx.lineWidth = 1.6;
        ctx.lineJoin = 'round';
        for (let seg = 0; seg < 4; seg++) {
          const a = Math.floor((n * seg) / 4), b = Math.min(n - 1, Math.floor((n * (seg + 1)) / 4));
          if (b <= a) continue;
          ctx.strokeStyle = rgb(name, 0.12 + 0.16 * seg);
          ctx.beginPath();
          for (let i = a; i <= b; i++) {
            const [px, py] = this.toPx(tr[i][0], tr[i][1]);
            if (i === a) ctx.moveTo(px, py); else ctx.lineTo(px, py);
          }
          if (seg === 3 && pos[name]) {
            const [px, py] = this.toPx(pos[name].x, pos[name].y);
            ctx.lineTo(px, py);
          }
          ctx.stroke();
        }
      }

      // Camera footprints.
      const r = this.m2px((S.site.params.swath || 150) / 2);
      for (const [name, p] of Object.entries(pos)) {
        const t = S.tel[name];
        if (!t || !SURVEY.has(t.state)) continue;
        const [px, py] = this.toPx(p.x, p.y);
        ctx.fillStyle = rgb(name, 0.13);
        ctx.strokeStyle = rgb(name, 0.7);
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.arc(px, py, r, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      }

      // Alarms.
      for (const m of S.marks) {
        const age = (now - m._at) / 1000;
        if (age > 180) continue;
        const [px, py] = this.toPx(m.x, m.y);
        const fade = clamp(1 - (age - 120) / 60, 0.15, 1);
        const base = this.m2px(40);
        ctx.lineWidth = 1.6;
        // The publisher says if it was a boat (true), nothing (false), or not at all (an alarm of unknown cause).
        const verdict = m.boat === true ? 'boat' : m.boat === false ? 'false' : 'alarm';
        if (verdict === 'boat') { ctx.setLineDash([]); ctx.strokeStyle = `rgba(245,158,11,${0.95 * fade})`; }
        else if (verdict === 'alarm') { ctx.setLineDash([3, 2]); ctx.strokeStyle = `rgba(227,179,65,${0.9 * fade})`; }
        else { ctx.setLineDash([3, 2]); ctx.strokeStyle = `rgba(139,148,158,${0.9 * fade})`; }
        ctx.beginPath();
        ctx.arc(px, py, Math.max(5, base), 0, Math.PI * 2);
        ctx.stroke();
        if (verdict === 'boat') Ico.draw(ctx, 'boat', px, py, clamp(Math.max(5, base) * 1.15, 11, 18), `rgba(245,196,81,${0.95 * fade})`);
        if (age < 4) {
          const k = age / 4;
          ctx.globalAlpha = 1 - k;
          ctx.beginPath();
          ctx.arc(px, py, Math.max(5, base) + 26 * k, 0, Math.PI * 2);
          ctx.stroke();
          ctx.globalAlpha = 1;
        }
        ctx.setLineDash([]);
        if (age < 60) this.label(ctx, verdict === 'boat' ? 'boat' : verdict === 'false' ? 'false alarm' : 'alarm', px + Math.max(5, base) + 4, py - 6, verdict === 'boat' ? '#f5c451' : verdict === 'false' ? '#8b949e' : '#e3b341');
      }

      // Sector labels, with the owner: above the alarm marks, so that a mark never hides a number.
      const fr = (S.hdr.fresh && S.hdr.fresh.sectors) || [];
      const secBoxes = []; // where the sector labels are: a drone's label keeps out of them
      for (const s of S.site.sector_info) {
        const [px, py] = this.toPx(s.centroid[0], s.centroid[1]);
        const owner = Object.values(S.tel).find((t) => t.kind === 'drone' && t.sector === s.id && t.sector_owned);
        const f = fr.find((x) => x.id === s.id);
        const text = `S${s.id}${f ? ' ' + Math.round(f.fresh * 100) + '%' : ''}`;
        ctx.font = '600 12.5px "SF Mono", ui-monospace, Menlo, monospace';
        const w = ctx.measureText(text).width + (owner ? 34 : 12);
        ctx.fillStyle = 'rgba(11,14,18,0.86)';
        ctx.strokeStyle = owner ? rgb(owner.device, 0.9) : 'rgba(201,209,217,0.25)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.roundRect(px - w / 2, py - 11, w, 22, 4);
        ctx.fill();
        ctx.stroke();
        secBoxes.push({ x: px - w / 2, y: py - 11, w, h: 22 });
        ctx.textAlign = 'left';
        ctx.textBaseline = 'middle';
        ctx.fillStyle = '#c9d1d9';
        ctx.fillText(text, px - w / 2 + 5, py + 0.5);
        if (owner) {
          ctx.fillStyle = rgb(owner.device);
          ctx.fillText(owner.device, px + w / 2 - 25, py + 0.5);
        }
      }

      // Hubs and their pads. Their names are drawn after the drones, so that a marker never hides one.
      const hubLabels = [];
      for (const h of S.site.hubs) {
        const [px, py] = this.toPx(h.x, h.y);
        const t = S.tel[h.device];
        const pads = t && t.pads ? t.pads : Array.from({ length: h.pads }, (_, i) => ({ pad: i + 1, occupied_by: null }));
        const pw = 11, gap = 4, w = pads.length * pw + (pads.length + 1) * gap, hh = pw + 2 * gap;
        ctx.fillStyle = 'rgba(11,14,18,0.9)';
        ctx.strokeStyle = S.sel === h.device ? '#58a6ff' : 'rgba(201,209,217,0.75)';
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.roundRect(px - w / 2, py - hh / 2, w, hh, 2.5);
        ctx.fill();
        ctx.stroke();
        pads.forEach((p, i) => {
          const x = px - w / 2 + gap + i * (pw + gap), y = py - pw / 2;
          if (p.occupied_by) {
            ctx.fillStyle = rgb(p.occupied_by, 0.95);
            ctx.fillRect(x, y, pw, pw);
            if (p.charging) {
              ctx.fillStyle = '#0b0e12';
              ctx.font = '700 8px sans-serif';
              ctx.textAlign = 'center';
              ctx.textBaseline = 'middle';
              ctx.fillText('⚡', x + pw / 2, y + pw / 2 + 0.5);
            }
          } else {
            ctx.strokeStyle = 'rgba(139,148,158,0.6)';
            ctx.lineWidth = 1;
            ctx.strokeRect(x + 0.5, y + 0.5, pw - 1, pw - 1);
          }
        });
        const hc = S.fleet[h.device] && S.fleet[h.device].presence === 'Offline' ? '#ef4444' : S.sel === h.device ? '#58a6ff' : '#c9d1d9';
        Ico.draw(ctx, iconOf(h.device), px, py - hh / 2 - 12, 19, hc);
        hubLabels.push([h.device, px, py + hh / 2 + 11]);
      }

      // Drones.
      for (const [name, p] of Object.entries(pos)) {
        const t = S.tel[name];
        if (!t) continue;
        const [px, py] = this.toPx(p.x, p.y);
        if (t.state === 'CHARGING') continue; // shown on its pad
        if (t.state === 'OFFLINE') {
          ctx.strokeStyle = '#ef4444';
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.moveTo(px - 5, py - 5); ctx.lineTo(px + 5, py + 5);
          ctx.moveTo(px + 5, py - 5); ctx.lineTo(px - 5, py + 5);
          ctx.stroke();
          this.label(ctx, `${name} lost`, px + 9, py - 9, '#ef4444');
          continue;
        }
        // A dark disc, the ring in the state colour with a tick at the heading, the type icon turned by it.
        const sc = STATE_COLOR[t.state] || '#8b949e';
        const R = 14;
        ctx.fillStyle = 'rgba(11,14,18,0.82)';
        ctx.strokeStyle = sc;
        ctx.lineWidth = S.sel === name ? 2.4 : 1.5;
        ctx.beginPath();
        ctx.arc(px, py, R, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
        const hr = ((p.h - 90) * Math.PI) / 180;
        ctx.fillStyle = sc;
        ctx.beginPath();
        ctx.moveTo(px + Math.cos(hr) * (R + 5), py + Math.sin(hr) * (R + 5));
        ctx.lineTo(px + Math.cos(hr + 0.32) * (R + 0.5), py + Math.sin(hr + 0.32) * (R + 0.5));
        ctx.lineTo(px + Math.cos(hr - 0.32) * (R + 0.5), py + Math.sin(hr - 0.32) * (R + 0.5));
        ctx.closePath();
        ctx.fill();
        Ico.draw(ctx, iconOf(name), px, py, 20, rgb(name), p.h);
        const bt = t.battery != null ? ` ${Math.round(t.battery * 100)}%` : '';
        // The label sits up and to the right of the drone; where that would cover a sector label it moves to the next
        // corner (down-right, up-left, down-left).
        const text = `${name}${bt}`;
        ctx.font = '600 12px "SF Mono", ui-monospace, Menlo, monospace';
        const lw = ctx.measureText(text).width;
        const spots = [[px + 19, py - 13], [px + 19, py + 15], [px - 19 - lw, py - 13], [px - 19 - lw, py + 15]];
        const clear = ([x, y]) => !secBoxes.some((b) => x < b.x + b.w && x + lw > b.x && y + 8 > b.y && y - 8 < b.y + b.h);
        const [lx, ly] = spots.find(clear) || spots[0];
        this.label(ctx, text, lx, ly, rgb(name));
      }
      for (const [name, x, y] of hubLabels) this.label(ctx, name, x, y, '#e6edf3', 'center');

      // North, scale, wind, and what this is.
      const disc = (cx, cy, r) => {
        ctx.fillStyle = 'rgba(11,14,18,0.78)';
        ctx.strokeStyle = 'rgba(201,209,217,0.35)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.arc(cx, cy, r, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      };
      {
        const cx = ox + 30, cy = oy + 34;
        disc(cx, cy, 20);
        ctx.fillStyle = '#e6edf3';
        ctx.beginPath();
        ctx.moveTo(cx, cy - 13); ctx.lineTo(cx + 5, cy + 5); ctx.lineTo(cx, cy + 2); ctx.lineTo(cx - 5, cy + 5);
        ctx.closePath();
        ctx.fill();
        this.label(ctx, 'N', cx, cy + 13, '#e6edf3', 'center');
      }
      // A scale bar of a round length: about a fifth of the picture.
      const nice = [50, 100, 200, 250, 500, 1000].reduce((p, c) => (Math.abs(c - this.extent() / 5) < Math.abs(p - this.extent() / 5) ? c : p));
      const len = this.m2px(nice);
      const sx = ox + 16, sy = oy + side - 22;
      ctx.fillStyle = 'rgba(11,14,18,0.78)';
      ctx.beginPath();
      ctx.roundRect(sx - 8, sy - 20, len + 16 + 62, 36, 4);
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = '#e6edf3';
      ctx.beginPath();
      ctx.moveTo(sx, sy - 6); ctx.lineTo(sx, sy + 4); ctx.lineTo(sx + len, sy + 4); ctx.lineTo(sx + len, sy - 6);
      ctx.moveTo(sx + len / 2, sy + 4); ctx.lineTo(sx + len / 2, sy - 2);
      ctx.stroke();
      this.label(ctx, nice >= 1000 ? `${nice / 1000} km` : `${nice} m`, sx + len + 8, sy + 2, '#e6edf3');
      const wd = S.hdr.wind;
      if (wd && wd.speed > 0.05) {
        const cx = ox + side - 36, cy = oy + 36, L = 15;
        disc(cx, cy, 26);
        const ang = Math.atan2(wd.x, wd.y);
        const dx = Math.sin(ang) * L, dy = -Math.cos(ang) * L;
        ctx.strokeStyle = '#e6edf3';
        ctx.fillStyle = '#e6edf3';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(cx - dx, cy - dy);
        ctx.lineTo(cx + dx, cy + dy);
        ctx.stroke();
        ctx.save();
        ctx.translate(cx + dx, cy + dy);
        ctx.rotate(ang);
        ctx.beginPath();
        ctx.moveTo(0, -6); ctx.lineTo(5, 4); ctx.lineTo(-5, 4);
        ctx.closePath();
        ctx.fill();
        ctx.restore();
        this.label(ctx, `wind ${wd.speed.toFixed(1)} m/s`, cx, cy + 40, '#e6edf3', 'center');
        this.label(ctx, `from ${wd.from}`, cx, cy + 54, '#aab4bf', 'center');
      }
      const src = (S.info.sources || {}).flight;
      if (src === 'replay') this.label(ctx, 'SIMULATED · twin replay', ox + side - 10, oy + side - 14, '#f5c451', 'right');
      else if (src === 'zenoh' && isBox()) this.label(ctx, `GAZEBO · PX4 SITL${S.live.light === 'evening' ? ' · evening' : ''}`, ox + side - 10, oy + side - 14, '#f5c451', 'right');
      else if (src === 'zenoh') this.label(ctx, 'live · zenoh', ox + side - 10, oy + side - 14, '#7ee787', 'right');
      else this.label(ctx, 'no flight source: start with --replay DIR or --zenoh', ox + side / 2, oy + side / 2, '#8b949e', 'center');
    },
  };

  // ───────── system inspector: GET /api/system/{device} (the agent's GET /system) ─────────
  // Opened from a card's "sys" button or an inventory row. The full report (with packages) is read
  // on open and on "refresh"; the 10 s poll (without packages) keeps the rest current meanwhile.
  const D = { dev: null, tab: 'system', rep: null, err: null, loading: false, filter: '', changed: false, seq: 0 };
  const nil = '<span class="nil">—</span>';
  const val = (v) => (v == null || v === '' ? nil : esc(v));
  const row = (k, v, title) => `<div class="r"><span class="k" title="${esc(k)}">${esc(k)}</span><span class="v"${title ? ` title="${esc(title)}"` : ''}>${v}</span></div>`;
  const usage = (avail, total) => {
    if (avail == null || total == null || !total) return '';
    const used = clamp(1 - avail / total, 0, 1);
    return `<span class="ubar ${used > 0.9 ? 'hi' : ''}"><i data-w="${used}"></i></span>`;
  };
  const pkgLabel = (p) => `${p.version}${p.build ? ' ' + p.build : ''}`;
  // The same rule as rii-proto's package_diff: by name, "version build", only what changed.
  function pkgDiff(before, after) {
    const a = new Map((before || []).map((p) => [p.name, pkgLabel(p)]));
    const b = new Map((after || []).map((p) => [p.name, pkgLabel(p)]));
    return [...new Set([...a.keys(), ...b.keys()])]
      .filter((n) => a.get(n) !== b.get(n))
      .sort()
      .map((n) => ({ name: n, before: a.get(n) ?? null, after: b.get(n) ?? null }));
  }

  function openSys(name) {
    D.dev = name;
    D.err = null;
    const c = S.systems[name];
    D.rep = c && c.system ? c.system : null;
    D.filter = '';
    D.changed = false;
    $('#drawer').hidden = false;
    $('#scrim').hidden = false;
    renderDrawer(true);
    fetchSys();
  }

  function closeSys() {
    D.dev = null;
    D.seq++;
    $('#drawer').hidden = true;
    $('#scrim').hidden = true;
  }

  async function fetchSys() {
    const name = D.dev;
    const seq = ++D.seq;
    D.loading = true;
    renderDrawerHead();
    let err = null, rep = null;
    try {
      const r = await fetch(`/api/system/${encodeURIComponent(name)}`, { cache: 'no-store' });
      const j = await r.json().catch(() => ({}));
      if (r.ok) rep = j;
      else err = j.error || `HTTP ${r.status}`;
    } catch (e) {
      err = String(e);
    }
    if (seq !== D.seq || D.dev !== name) return;
    D.loading = false;
    D.err = err;
    if (rep) D.rep = rep;
    renderDrawer(true);
  }

  // A poll result for the device on screen: keep the packages read on open unless the lock changed.
  function sysLive(d) {
    if (!d.system || !D.rep || D.loading) return;
    const o = D.rep.runtime || {}, n = d.system.runtime || {};
    if (n.lock_sha256 !== o.lock_sha256 || n.release !== o.release || n.previous_release !== o.previous_release) return fetchSys();
    D.rep = { ...d.system, runtime: { ...n, packages: o.packages, previous_packages: o.previous_packages } };
    D.err = null;
    renderDrawer(false);
  }

  // The pull section sits on top of the System tab (drones: reconcile; hubs: what they hold). It is redrawn in place
  // when the hubs are read again, so the rest of the tab keeps its scroll position.
  function pullSection(name) {
    if (kindOf(name) === 'hub') {
      const hpl = hubPull(name);
      if (!hpl) return '';
      const { hp, behind, fetchedBy } = hpl;
      const st = (S.fleet[name] || {}).state;
      const row = (k, v) => `<div class="kv"><span class="k">${k}</span><span class="v wrap">${v}</span></div>`;
      let b = row('holds', hp.ok ? `${hp.desired} desired records · ${hp.reports} reports${hp.rejected ? ` · <span class="tx-warn" title="Listed by the hub but not signed by a key this page trusts, or for another device or fleet">${hp.rejected} not trusted</span>` : ''}` : `<span class="tx-warn">not read: ${esc(hp.error || 'no answer')}</span>`);
      if (st && st.cache) b += row('releases', `${st.cache.releases} release(s) · ${st.cache.models} model(s) · ${esc(bytes(st.cache.bytes))}`);
      b += row('fetched by', fetchedBy.length ? esc(fetchedBy.join(' · ')) : '<span class="d">nobody for the current generation</span>');
      b += row('repair', behind.length ? `<span class="tx-warn">${esc(behind.map((x) => `${x.dev} has gen ${x.has ?? 'none'}, newest ${x.newest}`).join(' · '))}</span>` : '<span class="d">in step with the other hubs</span>');
      return `<section class="dr-s wide" id="dr-pull"><h4>Pull · distribution point</h4>${b}</section>`;
    }
    if (!pullFacts(name)) return '';
    return `<section class="dr-s wide" id="dr-pull"><h4>Pull · desired state vs actual</h4>${pullRows(name)}</section>`;
  }

  function pullLive() {
    const el = $('#dr-pull');
    if (!el || D.tab !== 'system') return;
    const t = document.createElement('div');
    t.innerHTML = pullSection(D.dev);
    if (t.firstElementChild) el.replaceWith(t.firstElementChild);
  }

  function renderDrawer(full) {
    if (!D.dev) return;
    renderDrawerHead();
    for (const b of $$('#dr-tabs button')) setOn(b, b.dataset.tab === D.tab, 'aria-selected');
    const body = $('#dr-body');
    if (D.tab === 'packages') {
      if (full || !body.querySelector('#pk-filter')) renderPackages(body);
      return;
    }
    if (!D.rep) {
      body.innerHTML = `${pullSection(D.dev)}<div class="empty">${D.err ? 'The agent did not answer: ' + esc(D.err) : D.loading ? 'Reading the report…' : 'No report yet.'}</div>`;
      return;
    }
    if (D.tab === 'raw') {
      const keep = body.scrollTop;
      body.innerHTML = `<pre class="dr-json">${esc(JSON.stringify(D.rep, null, 2))}</pre>`;
      body.scrollTop = keep;
      return;
    }
    body.innerHTML = pullSection(D.dev) + systemHtml(D.rep);
    for (const i of body.querySelectorAll('[data-w]')) i.style.width = `${Number(i.dataset.w) * 100}%`;
  }

  function renderDrawerHead() {
    const name = D.dev;
    const r = D.rep;
    const h = (r && r.host) || {};
    const id = iconOf(name);
    const a = airframeOf(name);
    const sub1 = `${Ico.label(id)}${a ? ` · airframe ${a}` : ''} · agent ${r ? r.agent.version : '—'}`;
    const sub2 = r ? [h.hostname, [h.os_name, h.os_version].filter(Boolean).join(' '), h.arch, h.model].filter(Boolean).join(' · ') : '';
    const asOf = r ? `as of ${clock(r.at)} · ${ago(r.at)}` : '';
    const err = D.err ? `<div class="dr-sub tx-bad" title="${esc(D.err)}">the agent did not answer: ${esc(D.err)}${r ? ' — showing the last report' : ''}</div>` : '';
    $('#dr-h').innerHTML =
      `${devIcon(name, 'di-64')}<div class="dr-id"><div class="dr-name">${esc(name)}<span class="badge ghost">${esc(String(kindOf(name) || '?').toUpperCase())}</span><span class="badge ghost" title="read from the agent over HTTP (GET /system); a value the device does not say is shown as —">READ FROM THE DEVICE</span></div>` +
      `<div class="dr-sub">${esc(sub1)}</div><div class="dr-sub">${esc(sub2)}</div>${err}</div>` +
      `<div class="dr-act"><span class="dr-at">${D.loading ? 'reading…' : esc(asOf)}</span><button type="button" data-act="refresh" ${D.loading ? 'disabled' : ''}>refresh</button><button type="button" data-act="close" title="close (Esc)">✕</button></div>`;
  }

  function systemHtml(r) {
    const h = r.host || {}, c = r.cpu || {}, m = r.memory || {}, dk = r.disk, rt = r.runtime || {}, p = r.process || {}, ag = r.agent || {};
    const sec = (title, body, cls = '') => `<section class="dr-s ${cls}"><h4>${title}</h4>${body}</section>`;
    // OS & kernel
    let os = row('host', val(h.hostname));
    os += row('os', h.os_name ? `${esc(h.os_name)} ${val(h.os_version)}${h.os_build ? ` <span class="nil">${esc(h.os_build)}</span>` : ''}` : nil);
    os += row('kernel', h.kernel_name ? `${esc(h.kernel_name)} ${val(h.kernel_release)}` : nil, h.kernel_version);
    os += row('arch', `${val(h.arch)}${h.platform ? ` <span class="nil">· packages for</span> ${esc(h.platform)}` : ''}`);
    os += row('model', val(h.model));
    os += row('up', h.uptime_s != null ? `${esc(upFor(h.uptime_s))}${h.boot_at ? ` <span class="nil">· booted ${esc(new Date(h.boot_at * 1000).toLocaleString())}</span>` : ''}` : nil);
    // Hardware
    let hw = row('cpu', val(c.model));
    hw += row('cores', c.cores_logical != null || c.cores_physical != null ? `${val(c.cores_physical)} physical · ${val(c.cores_logical)} logical` : nil);
    hw += row('load', c.load ? esc(c.load.map((x) => x.toFixed(2)).join(' · ')) + ' <span class="nil">1/5/15 min</span>' : nil);
    hw += row('memory', m.total_bytes != null ? `${val(bytes(m.available_bytes))} free of ${esc(bytes(m.total_bytes))}${usage(m.available_bytes, m.total_bytes)}` : nil, m.available_how ? `available = ${m.available_how}` : '');
    hw += row('disk', dk ? `${esc(bytes(dk.available_bytes))} free of ${esc(bytes(dk.total_bytes))}${usage(dk.available_bytes, dk.total_bytes)}` : nil, dk ? `the file system of ${dk.path}` : '');
    // GPU & drivers
    let gpu = '';
    for (const g of r.gpus || []) {
      gpu += `<div class="gpu-n">${esc(g.name)}${g.vendor ? ` <span class="nil">${esc(g.vendor)}</span>` : ''}</div>`;
      gpu += row('driver', g.driver ? `${esc(g.driver)}${g.cuda ? ` · CUDA ${esc(g.cuda)}` : ''}` : g.cuda ? `CUDA ${esc(g.cuda)}` : nil);
      gpu += row('api', val(g.api));
      gpu += row('cores', val(g.cores));
      gpu += row('memory', g.unified_memory ? 'shared with the system <span class="nil">(unified)</span>' : g.vram_total_bytes != null ? `${val(bytes(g.vram_used_bytes))} used of ${esc(bytes(g.vram_total_bytes))}` : nil);
      if (g.temperature_c != null || g.utilization_pct != null) gpu += row('now', `${g.temperature_c != null ? esc(Math.round(g.temperature_c)) + ' °C' : '—'} · ${g.utilization_pct != null ? esc(Math.round(g.utilization_pct)) + ' %' : '—'}`);
    }
    if (!(r.gpus || []).length) gpu += row('gpu', 'none found');
    gpu += `<div class="note">${esc(r.gpu_source || '')}</div>`;
    // Runtime
    const proj = projectOf(rt.release);
    let run = row('pixi', rt.pixi_version ? esc(rt.pixi_version) : `${nil} <span class="nil">does not run here</span>`, rt.pixi_path);
    run += row('release', rt.release ? `${esc(shortId(rt.release))}${proj ? ' ' + esc(proj) : ''}` : nil, rt.release);
    run += row('previous', rt.previous_release ? `${esc(shortId(rt.previous_release))}${projectOf(rt.previous_release) ? ' ' + esc(projectOf(rt.previous_release)) : ''}` : nil, rt.previous_release);
    run += row('model', rt.model ? `${esc(modelName(rt.model))} <span class="nil">${esc(modelHash(rt.model))}</span>` : nil, rt.model);
    run += row('env', `${val(rt.environment)}${rt.env_note ? ` <span class="nil">· ${esc(plainEnv(rt.env_note))}</span>` : ''}`, rt.env_note);
    run += row('prefix', val(rt.env_prefix), rt.env_prefix);
    run += row('lock', rt.lock_sha256 ? `${esc(rt.lock_sha256.slice(0, 12))} <span class="nil">sha256 · v${esc(rt.lock_version ?? '?')}</span>` : `${nil} <span class="nil">no pixi.lock</span>`, rt.lock_sha256);
    const mism = rt.package_count != null && rt.packages_installed != null && rt.package_count !== rt.packages_installed;
    run += row('packages', rt.package_count != null ? `${esc(rt.package_count)} locked · <span class="${mism ? 'tx-warn' : ''}">${val(rt.packages_installed)} installed</span>` : nil, mism ? 'the environment holds a different number of packages than its lock resolves for this platform' : 'locked = what pixi.lock resolves for this platform; installed = conda-meta records in the environment');
    run += row('env size', val(bytes(rt.env_bytes)), 'the files of the environment; hard links into pixi\'s cache are counted: shared, not extra');
    run += row('on disk', `releases ${val(bytes(rt.releases_bytes))} <span class="nil">(${esc(rt.releases_kept)} kept)</span> · models ${val(bytes(rt.models_bytes))}`, 'every file once (hard links counted once)');
    // Process
    let pr = row('payload', p.running ? '<span class="tx-ok">running</span>' : '<span class="nil">stopped</span>');
    pr += row('pid', val(p.pid));
    pr += row('command', p.command ? esc(p.command.join(' ')) : nil, p.command ? p.command.join(' ') : '');
    pr += row('up', p.uptime_s != null ? `${esc(upFor(p.uptime_s))}${p.started_at ? ` <span class="nil">· since ${esc(clock(p.started_at))}</span>` : ''}` : nil);
    pr += row('resources', p.rss_bytes != null || p.cpu_percent != null ? `rss ${val(bytes(p.rss_bytes))} · cpu ${p.cpu_percent != null ? esc(p.cpu_percent.toFixed(1)) + ' %' : '—'}` : nil);
    pr += row('starts', `${esc(p.starts)} <span class="nil">· restarts</span> ${esc(p.restarts)}`, 'starts since the agent started: an update, a rollback, a reboot each start the payload');
    pr += row('last exit', val(p.last_exit));
    const ports = Object.entries(r.ports || {});
    pr += row('ports', ports.length ? esc(ports.map(([k, v]) => `${k} ${v.port}${v.protocol ? '/' + v.protocol : ''}`).join(' · ')) : nil, '[tool.rii] ports of the active release');
    // Network
    let net = '';
    const all = (r.network && r.network.interfaces) || [];
    const linkLocal = (a) => /^fe80:/i.test(a);
    const ifs = all.filter((i) => !i.loopback && i.addresses.some((a) => !linkLocal(a)));
    for (const i of ifs) {
      const ad = i.addresses.filter((a) => !linkLocal(a)).sort((a, b) => a.includes(':') - b.includes(':'));
      net += row(i.name, `${i.up ? '' : '<span class="nil">down · </span>'}${esc(ad.join(' · '))}`, i.addresses.join('\n'));
    }
    if (!ifs.length) net += row('interfaces', nil);
    const tn = r.network && r.network.tailnet;
    net += row('tailnet', tn ? `${esc(tn.address)} <span class="nil">on ${esc(tn.interface)}</span>` : '<span class="nil">none found</span>', tn ? tn.how : 'no address in a tailnet range on this host');
    const lo = all.filter((i) => i.loopback).length;
    const llo = all.filter((i) => !i.loopback && !ifs.includes(i));
    const hidden = [lo ? `${lo} loopback` : '', llo.length ? `${llo.length} with link-local IPv6 only (${llo.map((i) => i.name).join(', ')})` : ''].filter(Boolean).join(' · ');
    net += `<div class="note">${hidden ? `not shown: ${esc(hidden)} · ` : ''}link-local fe80:: addresses are in the JSON tab</div>`;
    // Agent
    let agt = row('version', esc(ag.version));
    agt += row('protocols', `contract ${esc(ag.contract_proto)} · system report ${esc(r.proto)}`, 'contract = telemetry and events (docs/telemetry.md); system report = GET /system');
    agt += row('pid · up', `${esc(ag.pid)} · ${esc(upFor(ag.uptime_s))}`);
    agt += row('root', esc(ag.root), ag.root);
    // Vehicle
    const v = r.vehicle;
    let veh;
    if (!v) {
      veh = '<div class="note">No report: the payload writes no <code>$RII_WORK/vehicle.json</code>. Autopilot, airframe, sensors, EKF and GPS show here when it does (planned for the PX4 payload; docs/interfaces.md).</div>';
    } else {
      const tag = v.simulated === true ? '<span class="sim-tag">SIMULATED</span>' : v.simulated === false ? '<span class="badge ghost">REAL</span>' : '<span class="badge ghost">NOT SAID</span>';
      veh = row('source', `${tag} ${val(v.source)}`, 'the payload\'s own word');
      veh += row('reported', v.reported_at ? `${esc(clock(v.reported_at))} <span class="nil">· ${esc(ago(v.reported_at))}</span>` : nil);
      const flat = [];
      // A number of the payload's own report: rounded, with the unit its name implies (a share 0..1 as %, metres, seconds).
      const unitOf = (k) => {
        const n = k.split('.').pop().toLowerCase();
        if (/^(battery|charge_?level|soc)$/.test(n)) return '%';
        if (/(_pct|_percent)$/.test(n)) return '%';
        if (/^[xyz]$|(_m|_agl|_alt|altitude|height)$/.test(n)) return 'm';
        if (/(_s|_t)$|^(uptime|age)$/.test(n)) return 's';
        if (/_ms$/.test(n)) return 'ms';
        if (/_deg$|^(heading|yaw|pitch|roll)$/.test(n)) return '°';
        if (/_mps$|^speed$/.test(n)) return 'm/s';
        return '';
      };
      const num = (k, x) => {
        const u = unitOf(k);
        const v = u === '%' && /^(battery|charge_?level|soc)$/.test(k.split('.').pop().toLowerCase()) && Math.abs(x) <= 1 ? x * 100 : x;
        const a = Math.abs(v);
        let t = Number.isInteger(v) ? String(v) : v.toFixed(a >= 100 ? 0 : a >= 1 ? 1 : 2);
        if (t.includes('.')) t = t.replace(/\.?0+$/, '');
        return `${t}${u ? (u === '%' || u === '°' ? '' : ' ') + u : ''}`;
      };
      const walk = (o, pre, depth) => {
        for (const [k, x] of Object.entries(o || {})) {
          if (!pre && (k === 'simulated' || k === 'source')) continue;
          if (x && typeof x === 'object' && !Array.isArray(x) && depth < 1) walk(x, `${pre}${k}.`, depth + 1);
          else flat.push([`${pre}${k}`, x == null ? null : typeof x === 'object' ? JSON.stringify(x) : typeof x === 'number' ? num(`${pre}${k}`, x) : String(x), x == null ? '' : String(x)]);
        }
      };
      walk(v.report, '', 0);
      veh += flat.map(([k, x, raw]) => row(k, val(x), raw ? `${k} = ${raw}` : k)).join('');
    }
    return (
      `<div class="dr-grid">${sec('OS &amp; kernel', os)}${sec('Hardware', hw)}${sec(`GPU &amp; drivers`, gpu)}${sec('Runtime · pixi', run)}` +
      `${sec('Process · payload', pr)}${sec('Network', net)}${sec(`Vehicle · autopilot ${v ? '' : '<span class="nil">· no report</span>'}`, veh)}${sec('Agent', agt)}</div>`
    );
  }

  function renderPackages(body) {
    const r = D.rep;
    const rt = (r && r.runtime) || {};
    const focus = document.activeElement && document.activeElement.id === 'pk-filter';
    if (!r || !rt.packages) {
      const why = !r ? (D.loading ? 'Reading the report…' : 'No report yet.') : D.loading ? 'Reading the package list…' : `No package list: ${rt.env_note || (rt.lock_sha256 ? 'the lock resolves nothing for this platform' : 'the release has no pixi.lock')}.`;
      body.innerHTML = `<div class="empty">${esc(why)}</div>`;
      return;
    }
    const diff = rt.previous_packages ? pkgDiff(rt.previous_packages, rt.packages) : null;
    let dh;
    if (diff) {
      const add = diff.filter((x) => x.before == null).length, rem = diff.filter((x) => x.after == null).length;
      const head = `vs the previous release <b>${esc(shortId(rt.previous_release))}</b>${projectOf(rt.previous_release) ? ' ' + esc(projectOf(rt.previous_release)) : ''}: ` + (diff.length ? `${diff.length - add - rem} changed · ${add} added · ${rem} removed` : 'the same packages');
      const rows = diff.slice(0, 300).map((x) => `<tr><td>${esc(x.name)}</td><td>${x.before ? esc(x.before) : '<span class="nil">—</span>'}</td><td class="arr">→</td><td>${x.after ? esc(x.after) : '<span class="nil">removed</span>'}</td></tr>`).join('');
      dh = `<div class="pk-diff ${diff.length ? 'has' : ''}"><div class="pk-dh">${head}</div>${diff.length ? `<table class="pk-t pk-dt"><tbody>${rows}</tbody></table>` : ''}</div>`;
    } else {
      dh = `<div class="pk-diff"><div class="pk-dh">${rt.previous_release ? `No diff: the previous release ${esc(shortId(rt.previous_release))} has no package list here (no pixi.lock for this platform).` : 'No diff: there is no previous release on this device.'}</div></div>`;
    }
    body.innerHTML =
      `<div class="pk-bar"><input type="search" id="pk-filter" placeholder="filter: name, version, channel…" autocomplete="off" spellcheck="false">` +
      `<label class="tog"${diff ? '' : ' hidden'}><input type="checkbox" id="pk-changed"> changed only</label><span class="pk-n" id="pk-n"></span></div>${dh}` +
      '<table class="pk-t pk-main"><thead><tr><th>name</th><th>version</th><th>build</th><th>channel</th><th>kind</th><th class="n">size</th><th>license</th></tr></thead><tbody id="pk-rows"></tbody></table>' +
      `<div class="note">From the release's pixi.lock (sha256 ${esc((rt.lock_sha256 || '').slice(0, 12))}), environment ${esc(rt.environment || 'default')}, platform ${esc((r.host && r.host.platform) || '?')}; ${esc(rt.packages_installed ?? '—')} installed in the environment.</div>`;
    const inp = $('#pk-filter', body), chg = $('#pk-changed', body);
    inp.value = D.filter;
    chg.checked = D.changed && !!diff;
    inp.addEventListener('input', () => { D.filter = inp.value; packageRows(diff); });
    chg.addEventListener('change', () => { D.changed = chg.checked; packageRows(diff); });
    packageRows(diff);
    if (focus) inp.focus();
  }

  function packageRows(diff) {
    const rt = D.rep.runtime;
    const was = new Map((diff || []).map((x) => [x.name, x.before]));
    const q = D.filter.trim().toLowerCase();
    const list = rt.packages.filter((p) => (!D.changed || was.has(p.name)) && (!q || `${p.name} ${p.version} ${p.build || ''} ${p.channel || ''} ${p.kind}`.toLowerCase().includes(q)));
    $('#pk-rows').innerHTML = list
      .map((p) => {
        const ch = was.has(p.name);
        const before = ch && was.get(p.name) ? `<span class="was">${esc(was.get(p.name).split(' ')[0])}</span>` : ch ? '<span class="was-new">new</span>' : '';
        return `<tr class="${ch ? 'chg' : ''}"><td>${esc(p.name)}</td><td>${before}${esc(p.version)}</td><td>${val(p.build)}</td><td>${val(p.channel)}</td><td>${esc(p.kind)}</td><td class="n">${val(bytes(p.size_bytes))}</td><td title="${esc(p.license || '')}">${val(p.license)}</td></tr>`;
      })
      .join('') || '<tr><td colspan="7" class="nil">no package matches</td></tr>';
    $('#pk-n').textContent = `${list.length} of ${rt.packages.length}`;
  }

  // ───────── inventory: every device side by side; a cell unlike the rest is drift ─────────
  // Release, model, lock and package count are compared within a kind (hubs run no payload);
  // host facts (OS, kernel, arch, GPU, pixi, agent) across the whole fleet. Null is a value too.
  const INV = [
    { id: 'device', h: 'device' },
    { id: 'type', h: 'type' },
    { id: 'agent', h: 'link' },
    { id: 'release', h: 'release', scope: 'kind' },
    { id: 'model', h: 'model', scope: 'kind' },
    { id: 'lock', h: 'env lock', scope: 'kind' },
    { id: 'pkgs', h: 'pkgs', scope: 'kind', num: true },
    { id: 'os', h: 'OS · arch', scope: 'fleet' },
    { id: 'kernel', h: 'kernel', scope: 'fleet' },
    { id: 'gpu', h: 'GPU · driver', scope: 'fleet' },
    { id: 'pixi', h: 'pixi', scope: 'fleet' },
    { id: 'ver', h: 'rii-agent', scope: 'fleet' },
    { id: 'up', h: 'host up', num: true },
  ];
  let invLast = '';

  function invCells(d) {
    const name = d.name;
    const f = S.fleet[name];
    const st = (f && f.state) || null;
    const sy = S.systems[name];
    const r = sy && sy.system;
    const h = (r && r.host) || {}, rt = (r && r.runtime) || {};
    const g = r && r.gpus && r.gpus[0];
    const a = airframeOf(name);
    const pres = f ? f.presence : null;
    const c = {};
    c.device = { k: `${d.kind === 'drone' ? 0 : 1}${String(d.index).padStart(3, '0')}${name}`, h: `<span class="dev">${devIcon(name, 'di-inv')}${esc(name)}</span>` };
    c.type = { k: Ico.short(iconOf(name)), h: `${esc(Ico.short(iconOf(name)))}${a ? ` <span class="nil">${esc(a)}</span>` : ''}`, t: iconTitle(name) };
    c.agent = { k: pres || '', h: f ? presenceDot(f) : '<span class="nil">—</span>', t: `agent ${f ? pres.toLowerCase() : 'not polled'}${sy && sy.error ? `\nGET /system: ${sy.error}` : ''}` };
    const rel = (st && st.release) || rt.release || null;
    c.release = { k: rel || '', h: rel ? `${esc(shortId(rel))}${projectOf(rel) ? ` <span class="nil">${esc(projectOf(rel))}</span>` : ''}` : nil, t: rel || 'no release', cmp: rel };
    const mdl = (st && st.model) || rt.model || null;
    c.model = { k: modelName(mdl) || '', h: mdl ? esc(modelName(mdl)) : nil, t: mdl || 'no model', cmp: mdl };
    c.lock = { k: rt.lock_sha256 || '', h: rt.lock_sha256 ? esc(rt.lock_sha256.slice(0, 8)) : nil, t: rt.lock_sha256 ? `pixi.lock sha256 ${rt.lock_sha256}\n${rt.env_note || ''}` : rt.env_note || 'no pixi.lock', cmp: r ? rt.lock_sha256 || null : undefined };
    c.pkgs = { k: rt.package_count ?? -1, h: rt.package_count != null ? `${esc(rt.package_count)}${rt.packages_installed != null && rt.packages_installed !== rt.package_count ? ` <span class="tx-warn">/${esc(rt.packages_installed)}</span>` : ''}` : nil, t: rt.package_count != null ? `${rt.package_count} locked · ${rt.packages_installed ?? '—'} installed` : '', cmp: r ? rt.package_count ?? null : undefined };
    const os = h.os_name ? `${h.os_name} ${h.os_version || ''}`.trim() : null;
    c.os = { k: os || '', h: os ? `${esc(os)} <span class="nil">${esc(h.arch || '')}</span>` : nil, t: [os, h.os_build, h.arch, h.platform].filter(Boolean).join(' · '), cmp: r ? `${os}|${h.os_build}|${h.arch}` : undefined };
    c.kernel = { k: h.kernel_release || '', h: h.kernel_name ? `${esc(h.kernel_name)} ${esc(h.kernel_release || '')}` : nil, t: h.kernel_version || '', cmp: r ? `${h.kernel_name}|${h.kernel_release}` : undefined };
    const gl = g ? [g.name, g.driver].filter(Boolean).join(' · ') : r ? 'none' : null;
    c.gpu = { k: gl || '', h: gl ? esc(gl) : nil, t: g ? `${g.name}${g.driver ? ' · driver ' + g.driver : ''}${g.cuda ? ' · CUDA ' + g.cuda : ''}${g.api ? ' · ' + g.api : ''} (${g.source})` : r ? r.gpu_source : '', cmp: r ? gl : undefined };
    const px = rt.pixi_version ? rt.pixi_version.replace(/^pixi\s+/, '') : null;
    c.pixi = { k: px || '', h: val(px), t: rt.pixi_path || '', cmp: r ? px : undefined };
    c.ver = { k: (r && r.agent.version) || '', h: r ? esc(r.agent.version) : nil, cmp: r ? r.agent.version : undefined };
    c.up = { k: h.uptime_s ?? -1, h: val(upFor(h.uptime_s)), t: h.boot_at ? `booted ${new Date(h.boot_at * 1000).toLocaleString()}` : '' };
    return c;
  }

  function renderInv() {
    const box = $('#inv');
    const devs = [...drones(), ...hubs()];
    const rows = devs.map((d) => ({ d, c: invCells(d) }));
    // Drift: within each group, a value unlike the most common one.
    const drift = {};
    for (const col of INV.filter((x) => x.scope)) {
      const groups = {};
      for (const { d, c } of rows) {
        if (c[col.id].cmp === undefined) continue;
        (groups[col.scope === 'kind' ? d.kind : 'all'] ||= []).push([d.name, JSON.stringify(c[col.id].cmp)]);
      }
      for (const list of Object.values(groups)) {
        if (list.length < 2) continue;
        const n = {};
        for (const [, v] of list) n[v] = (n[v] || 0) + 1;
        const mode = Object.entries(n).sort((a, b) => b[1] - a[1])[0];
        if (Object.keys(n).length < 2) continue;
        for (const [dev, v] of list) if (v !== mode[0]) (drift[col.id] ||= []).push(dev);
      }
    }
    const { col: sc, dir } = S.invSort;
    rows.sort((a, b) => {
      const x = a.c[sc].k, y = b.c[sc].k;
      const r = typeof x === 'number' && typeof y === 'number' ? x - y : String(x).localeCompare(String(y), undefined, { numeric: true });
      return r * dir || a.c.device.k.localeCompare(b.c.device.k);
    });
    const parts = Object.entries(drift).map(([k, list]) => `<span class="dr">${esc(INV.find((x) => x.id === k).h)}: ${esc(list.join(', '))}</span>`);
    const hosts = new Set(rows.map(({ d }) => S.systems[d.name] && S.systems[d.name].system && S.systems[d.name].system.host.hostname).filter(Boolean));
    const known = rows.filter(({ d }) => S.systems[d.name] && S.systems[d.name].system).length;
    let sum;
    if (!known) sum = (S.info.sources || {}).fleet === 'off' ? 'The fleet plane is off (no token): no system reports.' : 'Waiting for the first system reports (every 10 s)…';
    else sum = (parts.length ? `<span class="dr-k">drift</span> ${parts.join(' · ')}` : '<span class="tx-ok">no drift</span> <span class="nil">— drones alike in release, model and lock; hosts alike in OS, kernel, GPU, pixi and agent</span>') + (hosts.size === 1 && known > 1 ? ` <span class="nil">· all ${known} agents run on one host (${esc([...hosts][0])}) in this lab</span>` : '');
    const head = INV.map((x) => `<th data-col="${x.id}" class="${sc === x.id ? 'sorted' : ''}${x.num ? ' n' : ''}" title="sort by ${esc(x.h)}${x.scope ? ` · drift compared ${x.scope === 'kind' ? 'within a kind' : 'across the fleet'}` : ''}">${esc(x.h)}${sc === x.id ? (dir > 0 ? ' ▲' : ' ▼') : ''}</th>`).join('');
    const body = rows
      .map(({ d, c }) => `<tr data-dev="${esc(d.name)}" title="open the system inspector of ${esc(d.name)}">${INV.map((x) => `<td class="${(drift[x.id] || []).includes(d.name) ? 'drift' : ''}${x.num ? ' n' : ''}"${c[x.id].t ? ` title="${esc(c[x.id].t)}"` : ''}>${c[x.id].h}</td>`).join('')}</tr>`)
      .join('');
    const html = `<div class="inv-sum">${sum}</div><table class="inv-t"><thead><tr>${head}</tr></thead><tbody>${body}</tbody></table>`;
    if (html === invLast) return;
    invLast = html;
    box.innerHTML = html;
  }

  function devMeta() {
    const m = $('#dev-meta');
    if (!m) return;
    const hint = isBox() ? ' · d2–d4 are PX4 vehicles 2–4 in QGroundControl' : '';
    m.textContent = (S.view === 'cards' ? 'click a card to see its log · sys: what it is and runs' : S.view === 'params' ? 'set what a drone flies with while it flies, inside its release\'s envelope · commands in flight' : 'click a row to inspect it · click a header to sort · amber = unlike the rest') + hint;
    m.title = isBox() ? 'The box flies PX4 instances 1–3 as vehicles 2–4: drone d2 is vehicle 2 in QGroundControl, d3 is 3, d4 is 4. Vehicle 1 belongs to a person and has no agent here.' : '';
  }

  function setView(v, quiet) {
    S.view = v;
    for (const b of $$('#dev-view button')) setOn(b, b.dataset.view === v);
    $('#cards').hidden = v !== 'cards';
    $('#inv').hidden = v !== 'inventory';
    $('#params').hidden = v !== 'params';
    paTick(v === 'params');
    invLast = '';
    devMeta();
    dirty.cards = true;
    if (quiet) return;
    try { localStorage.setItem('rii.view', v); } catch (_) { /* no storage */ }
    flush();
  }


  // ───────── parameters and commands (docs/params.md) ─────────
  // The form is built from /api/params, which carries the registry: the names, units, steps and hard limits are not written here.
  // The page refuses an input outside the range with the reason (the release's envelope cut by the hard limits); "send" runs
  // `rii set` through the terminal, which checks the same again.
  const PA = { data: null, target: 'all', typed: {}, timer: null, busy: false };

  function paRange(def, views) {
    // The range for the chosen drones: the narrowest envelope among them, cut by the hard limits.
    let lo = def.hard_min, hi = def.hard_max, declared = true;
    for (const v of views) {
      const r = v.envelope && v.envelope.ranges && v.envelope.ranges[def.name];
      if (!r) { declared = false; continue; }
      lo = Math.max(lo, r[0]); hi = Math.min(hi, r[1]);
    }
    return { lo, hi, declared, empty: lo > hi };
  }

  function paWhy(def, raw, views) {
    if (raw === '' || raw === undefined) return '';
    if (raw === 'default') return '';
    const x = Number(raw);
    if (!Number.isFinite(x)) return 'not a number';
    if (x < def.hard_min || x > def.hard_max) return `outside the hard limits ${def.hard_min}–${def.hard_max} ${def.unit} that every drone keeps`;
    const r = paRange(def, views);
    if (!r.declared) return 'this release declares no envelope for it: it needs a config rollout (stage G2, not built yet)';
    if (r.empty || x < r.lo || x > r.hi) return `outside this release's envelope ${r.lo}–${r.hi} ${def.unit}: needs a config rollout (stage G2, not built yet)`;
    if (!def.in_flight && views.some((v) => v.flying)) return 'changed only while the drone is on its pad';
    return '';
  }

  function paViews() {
    const all = (PA.data.drones || []).filter((d) => d.view);
    return (PA.target === 'all' ? all : all.filter((d) => d.device === PA.target)).map((d) => d.view);
  }

  function paNum(v, def) {
    if (v === undefined || v === null) return '–';
    const d = def.step < 1 ? (def.step < 0.1 ? 2 : 2) : 0;
    return Number(v).toFixed(d);
  }

  function renderParams() {
    const box = $('#params');
    if (box.hidden || !PA.data) return;
    // Do not rebuild under a hand that is typing.
    if (box.contains(document.activeElement) && document.activeElement.tagName === 'INPUT') return;
    const reg = PA.data.registry, drones = PA.data.drones || [];
    const views = paViews();
    const names = drones.map((d) => d.device);
    const opt = ['all', ...names].map((n) => `<option value="${esc(n)}"${n === PA.target ? ' selected' : ''}>${esc(n === 'all' ? 'all drones' : n)}</option>`).join('');
    const errs = drones.filter((d) => d.error).map((d) => `<div class="pa-note">${esc(d.device)}: ${esc(d.error)}</div>`).join('');
    const rows = reg.map((def) => {
      const r = paRange(def, views);
      const applied = views.map((v) => v.applied && v.applied.values ? v.applied.values[def.name] : undefined);
      const desired = views.map((v) => v.desired && v.desired.values ? v.desired.values[def.name] : undefined);
      const same = (a) => a.every((x) => x === a[0]);
      const show = (a) => (same(a) ? paNum(a[0], def) : a.map((x) => paNum(x, def)).join(' / '));
      const typed = PA.typed[def.name] ?? '';
      const why = paWhy(def, typed, views);
      const env = r.declared ? `${r.lo}–${r.hi}` : 'none';
      const diff = applied.some((a, i) => desired[i] !== undefined && desired[i] !== a);
      return `<tr data-p="${esc(def.name)}"><td class="nm" title="${esc(def.doc)}">${esc(def.name)}</td><td class="lim">${esc(def.unit)}</td>`
        + `<td class="n">${esc(show(applied))}</td><td class="n${diff ? ' diff' : ''}">${esc(show(desired))}</td>`
        + `<td class="n lim" title="the range the release's author lets an operator set live">${esc(env)}</td><td class="n lim" title="every drone refuses a value outside these, whatever is signed">${def.hard_min}–${def.hard_max}</td>`
        + `<td><input class="pa-in${why ? ' bad' : ''}" data-p="${esc(def.name)}" type="text" inputmode="decimal" placeholder="${def.in_flight ? '' : 'pad'}" value="${esc(typed)}" aria-label="${esc(def.name)}"></td>`
        + `<td class="why">${esc(why)}${def.in_flight ? '' : (why ? '' : '<span class="lim">on the pad only</span>')}</td></tr>`;
    }).join('');
    const cmds = ['hold', 'return', 'land-here', 'resume'];
    const btn = (t, c) => `<button type="button" data-cmd="${c}" data-t="${esc(t)}" class="${c === 'land-here' ? 'danger' : ''}" title="${esc(cmdTip(c))}">${c}</button>`;
    const crow = (t, label) => `<div class="pa-cmd"><span class="dn">${esc(label)}</span>${cmds.map((c) => btn(t, c)).join('')}</div>`;
    box.innerHTML = `<div class="pa-bar"><label>set on <select id="pa-target">${opt}</select></label>`
      + `<button type="button" id="pa-send">send</button><button type="button" id="pa-clear">clear</button>`
      + `<span class="lim" id="pa-msg"></span></div>${errs}`
      + `<table class="pa-t"><thead><tr><th>parameter</th><th></th><th class="n">applied</th><th class="n">desired</th><th class="n">envelope</th><th class="n">hard limits</th><th>new value</th><th></th></tr></thead><tbody>${rows}</tbody></table>`
      + `<div class="pa-note">The envelope is declared by the release's author in its brain.toml; pre-flight does not fly its corners yet. A value outside it needs a config rollout. Type a number, or <b>default</b> to drop an override.</div>`
      + `<div class="pa-sec">Commands</div>${crow('all', 'all')}${names.map((n) => crow(n, n)).join('')}`
      + `<div class="pa-note">land-here puts the drone down where it is; over water the twin counts it as lost, so it asks first.</div>`;
    paWire();
  }

  function cmdTip(c) {
    return ({ hold: 'Hold position and height until resume (the energy rule still takes the drone home)', return: 'Go to its hub under the energy rule, land and stay on the pad', 'land-here': 'Descend and land where it is. Over water the drone is lost', resume: 'Back to the patrol' })[c] || c;
  }

  function paSend() {
    const views = paViews();
    const pairs = [];
    let bad = '';
    for (const def of PA.data.registry) {
      const raw = (PA.typed[def.name] ?? '').trim();
      if (!raw) continue;
      const why = paWhy(def, raw, views);
      if (why) { bad = `${def.name}: ${why}`; break; }
      pairs.push(`${def.name}=${raw}`);
    }
    const msg = $('#pa-msg');
    if (bad) { msg.textContent = bad; return false; }
    if (!pairs.length) { msg.textContent = 'type a value first'; return false; }
    msg.textContent = '';
    PA.typed = {};
    runLine(`set ${PA.target} ${pairs.join(' ')}`);
    return true;
  }

  function paWire() {
    const box = $('#params');
    $('#pa-target').addEventListener('change', (e) => { PA.target = e.target.value; renderParams(); });
    $('#pa-send').addEventListener('click', paSend);
    $('#pa-clear').addEventListener('click', () => { PA.typed = {}; renderParams(); });
    for (const i of $$('.pa-in', box)) {
      i.addEventListener('input', () => {
        PA.typed[i.dataset.p] = i.value;
        const def = PA.data.registry.find((d) => d.name === i.dataset.p);
        const why = paWhy(def, i.value.trim(), paViews());
        i.classList.toggle('bad', !!why);
        const cell = i.closest('tr').querySelector('.why');
        cell.textContent = why;
      });
      // Sent from the keyboard, the focus would stay in the box and the table would not be rebuilt (applied, desired) until the
      // person clicked away: let go of it, so that the typed values are cleared and the next poll shows the new generation.
      i.addEventListener('keydown', (e) => { if (e.key === 'Enter') { e.preventDefault(); if (paSend()) { i.blur(); renderParams(); } } });
    }
    for (const b of $$('button[data-cmd]', box)) {
      b.addEventListener('click', () => {
        const c = b.dataset.cmd, t = b.dataset.t;
        if (c === 'land-here') {
          const who = t === 'all' ? 'every drone' : t;
          if (!window.confirm(`Land ${who} where it is?\n\nOver water the twin counts the drone as lost. A drone that comes down off a pad stays down until a person puts it back.`)) return;
          runLine(`cmd ${t} land-here --yes`);
        } else runLine(`cmd ${t} ${c}`);
      });
    }
  }

  async function loadParams() {
    if (PA.busy) return;
    PA.busy = true;
    try {
      const r = await fetch('/api/params');
      PA.data = r.ok ? await r.json() : null;
    } catch (_) { PA.data = null; }
    PA.busy = false;
    if (!PA.data) { const b = $('#params'); if (!b.hidden) b.innerHTML = '<div class="pa-note">The fleet plane is off (no token), so there are no parameters to show.</div>'; return; }
    renderParams();
  }

  function paTick(on) {
    clearInterval(PA.timer);
    PA.timer = on ? setInterval(loadParams, 2000) : null;
    if (on) loadParams();
  }

  // ───────── the loop of the DOM ─────────
  // Each step is guarded on its own: one that throws (a frame the page did not expect) must not starve the others.
  const failedSteps = new Set();
  function guard(step, fn) {
    try { fn(); } catch (e) {
      if (!failedSteps.has(step)) { failedSteps.add(step); console.error(`rii-ui: ${step} failed`, e); }
    }
  }
  // Text that a card or the rollout panel cuts (an ellipsis, or a clamp to two lines) carries the whole text as its tooltip,
  // unless it has a better one already. Run after every render, because a render makes new elements.
  const CLIPPED = '.wr, .rc, .pres, .cmp-ro, .last, .kv .v, .rp-t, .dt-r, .dt-f, .st .x, .reason, .ro-history .p, .card-h .badge';
  function clipTitles(root) {
    for (const e of root.querySelectorAll(CLIPPED)) {
      if (e.title || !(e.scrollWidth > e.clientWidth + 1 || e.scrollHeight > e.clientHeight + 1)) continue;
      e.title = e.textContent.trim();
    }
  }
  function flush() {
    if (dirty.hdr) { dirty.hdr = false; guard('header', renderHdr); }
    if (dirty.cards) { dirty.cards = false; guard('cards', () => (S.view === 'inventory' ? renderInv() : S.view === 'params' ? 0 : renderCards())); guard('card tooltips', () => clipTitles($('#cards'))); }
    if (dirty.ro) { dirty.ro = false; guard('rollout panel', renderRollout); guard('rollout tooltips', () => clipTitles($('.rollout-panel'))); }
    if (dirty.legend) { dirty.legend = false; guard('legend', renderLegend); }
    if (dirty.presets) { dirty.presets = false; guard('presets', renderPresets); }
    if (dirty.job) { dirty.job = false; guard('job line', renderJob); }
    guard('log', flushLog);
  }

  // The words of the pull path: always one line of terms (each with its sentence as a tooltip); the sentences open on a
  // click, and stay open where the page scrolls anyway (narrow screens) unless closed.
  function wireGloss() {
    const g = $('#gloss'), b = $('#gloss-toggle');
    let saved = null;
    try { saved = localStorage.getItem('rii.gloss'); } catch (_) { /* storage blocked */ }
    const set = (on) => { g.classList.toggle('open', on); b.classList.toggle('on', on); b.setAttribute('aria-expanded', String(on)); };
    set(saved != null ? saved === '1' : window.innerWidth <= 1180);
    b.addEventListener('click', () => {
      const on = !g.classList.contains('open');
      set(on);
      try { localStorage.setItem('rii.gloss', on ? '1' : '0'); } catch (_) { /* storage blocked */ }
    });
  }

  function wire() {
    wireGloss();
    for (const b of $$('#log-level button')) {
      b.addEventListener('click', () => {
        S.level = b.dataset.level;
        for (const x of $$('#log-level button')) setOn(x, x === b);
        rebuildLog = true;
        flush();
      });
      setOn(b, b.dataset.level === S.level);
    }
    $('#map-legend').addEventListener('click', (e) => {
      const lg = $('#legend');
      lg.hidden = !lg.hidden;
      setOn(e.target, !lg.hidden);
    });
    $('#map-heat').addEventListener('click', (e) => {
      S.heat = !S.heat;
      setOn(e.target, S.heat);
    });
    $('#log-out').addEventListener('change', (e) => { S.out = e.target.checked; rebuildLog = true; flush(); });
    $('#log-dev').addEventListener('click', () => select(null));
    $('#log-follow').addEventListener('click', () => setFollow(!S.follow));
    $('#log-more').addEventListener('click', () => setFollow(true));
    $('#log').addEventListener('scroll', (e) => {
      if (programmaticScroll) return;
      const at = nearBottom(e.target);
      if (!at && S.follow) setFollow(false);
      else if (at && !S.follow) setFollow(true);
    });
    $('#ro-hist').addEventListener('click', (e) => {
      const li = e.target.closest('li[data-n]');
      if (!li) return;
      const n = Number(li.dataset.n);
      const newest = Math.max(...Object.keys(S.rollouts).map(Number));
      S.roSel = S.roSel === n || n === newest ? null : n;
      dirty.ro = true;
      flush();
    });
    const input = $('#term-in');
    $('#term-form').addEventListener('submit', (e) => {
      e.preventDefault();
      const v = input.value;
      input.value = '';
      runLine(v);
    });
    input.addEventListener('keydown', (e) => {
      if (e.key === 'ArrowUp' && S.hist.length) {
        S.histAt = Math.max(0, S.histAt - 1);
        input.value = S.hist[S.histAt] || '';
        e.preventDefault();
      } else if (e.key === 'ArrowDown') {
        S.histAt = Math.min(S.hist.length, S.histAt + 1);
        input.value = S.hist[S.histAt] || '';
        e.preventDefault();
      } else if (e.key === 'c' && e.ctrlKey && !input.value) {
        stopJob();
        e.preventDefault();
      } else if (e.key === 'Escape') input.value = '';
    });
    $('#term-stop').addEventListener('click', stopJob);
    // Only a move up lets go of the bottom: our own scroll lands a frame later, maybe after the pane
    // got shorter, and must not read as the user leaving.
    termEl().addEventListener('scroll', (e) => {
      const t = e.target;
      const up = t.scrollTop < (t._lastTop || 0) - 1;
      t._lastTop = t.scrollTop;
      if (nearBottom(t)) t._stick = true;
      else if (up) t._stick = false;
    });
    if (window.ResizeObserver) new ResizeObserver(() => termScroll(false)).observe(termEl());
    for (const b of $$('#dev-view button')) b.addEventListener('click', () => setView(b.dataset.view));
    $('#inv').addEventListener('click', (e) => {
      const th = e.target.closest('th[data-col]');
      if (th) {
        const col = th.dataset.col;
        S.invSort = { col, dir: S.invSort.col === col ? -S.invSort.dir : 1 };
        invLast = '';
        renderInv();
        return;
      }
      const tr = e.target.closest('tr[data-dev]');
      if (tr) openSys(tr.dataset.dev);
    });
    $('#dr-h').addEventListener('click', (e) => {
      const b = e.target.closest('button[data-act]');
      if (!b) return;
      if (b.dataset.act === 'close') closeSys();
      else if (b.dataset.act === 'refresh') fetchSys();
    });
    $('#dr-tabs').addEventListener('click', (e) => {
      const b = e.target.closest('button[data-tab]');
      if (!b) return;
      D.tab = b.dataset.tab;
      $('#dr-body').scrollTop = 0;
      renderDrawer(true);
    });
    $('#scrim').addEventListener('click', closeSys);
    document.addEventListener('keydown', (e) => {
      if (e.key === 'Escape' && D.dev) { closeSys(); e.preventDefault(); }
    });
    $('#replay-ctl').addEventListener('click', (e) => {
      const b = e.target.closest('button');
      if (!b) return;
      const fl = S.hdr.flight || {};
      if (b.dataset.speed) post('/api/replay', { speed: Number(b.dataset.speed), paused: false });
      else if (b.dataset.act === 'pause') post('/api/replay', { paused: !fl.paused });
      else if (b.dataset.act === 'restart') post('/api/replay', { restart: true, paused: false });
    });
  }

  function stopJob() {
    const run = running();
    if (!run.length) return;
    post('/api/term/stop', { job: run[run.length - 1].id });
  }

  function start() {
    Ico.sprite();
    loadLive();
    wire();
    let v0 = null;
    try { v0 = localStorage.getItem('rii.view'); } catch (_) { /* no storage */ }
    if (v0 === 'inventory') setView('inventory', true);
    View.init();
    fetch('/api/site')
      .then((r) => r.json())
      .then((s) => {
        S.site = s;
        View.base = null;
        View.prepared = false;
        View.photo = null; View.photoOk = false; View.photoFailed = false;
        const km = (s.cols * s.cell_m) / 1000;
        $('#map-title').textContent = s.name || 'Map';
        $('#site-name').textContent = s.name || '';
        siteTip();
        document.title = `rii · ${s.name || 'mission control'}`;
        $('#map-meta').textContent = `${km} × ${((s.rows * s.cell_m) / 1000)} km · ${s.sector_info.length} sectors · ${s.hubs.length} hubs · swath ${Math.round(s.params.swath)} m at ${Math.round(s.params.agl)} m`;
        // The imagery's licence line, wherever the imagery is shown.
        $('#map-attr').textContent = s.ortho && s.attribution ? s.attribution : '';
        $('#map-attr').hidden = !(s.ortho && s.attribution);
        dirty.cards = dirty.legend = true;
      })
      .catch(() => { $('#map-meta').textContent = 'the site did not load'; });
    connect();
    setInterval(flush, 200);
    // Times that age on their own ("12 s ago", a running job's clock).
    setInterval(() => { dirty.cards = true; dirty.job = true; dirty.ro = true; }, 1000);
  }

  // ───────── panel splitters ─────────
  // Thin handles in the gaps of #grid: the left/right split, the log/terminal row and the devices/rollout
  // row. A drag sets one CSS var on #grid (--col-l/--col-r in fr, --row-log/--row-ro in px); nothing set =
  // the stylesheet's defaults. The map redraws through its own ResizeObserver (View.init). Sizes are kept
  // in localStorage; a double-click on a handle clears that size.
  function splitters() {
    const grid = $('#grid');
    const P = { map: $('.map-panel'), cards: $('.cards-panel'), ro: $('.rollout-panel'), log: $('.log-panel'), term: $('.term-panel') };
    if (!grid || !Object.values(P).every(Boolean)) return;
    const KEY = 'rii.layout';
    const MIN_COL = 280, MIN_LOG = 100, MIN_RO = 90, MIN_CARDS = 140, MIN_TOP = 160;
    const narrow = () => window.matchMedia('(max-width: 1180px)').matches;
    const R = (el) => el.getBoundingClientRect();
    const gapPx = () => parseFloat(getComputedStyle(grid).rowGap) || 8;
    let saved = {};
    try { saved = JSON.parse(localStorage.getItem(KEY) || '{}') || {}; } catch (_) { saved = {}; }
    const persist = () => { try { localStorage.setItem(KEY, JSON.stringify(saved)); } catch (_) { /* no storage */ } };
    const finite = (v) => typeof v === 'number' && Number.isFinite(v);

    // [min, max] of each size, from the layout as it is now.
    function limits(kind) {
      const g = gapPx();
      if (kind === 'col') {
        const free = R(P.cards).right - R(P.map).left - g;
        const lo = Math.min(MIN_COL / free, 0.5);
        return [lo, 1 - lo];
      }
      const bottom = R(P.term).bottom, top = R(P.map).top;
      if (kind === 'log') return [MIN_LOG, Math.max(MIN_LOG, bottom - top - 2 * g - R(P.ro).height - MIN_CARDS)];
      return [MIN_RO, Math.max(MIN_RO, R(P.ro).bottom - R(P.cards).top - g - MIN_CARDS)];
    }
    function setSize(kind, v) {
      if (kind === 'col') {
        grid.style.setProperty('--col-l', `${(v * 100).toFixed(2)}fr`);
        grid.style.setProperty('--col-r', `${((1 - v) * 100).toFixed(2)}fr`);
      } else if (kind === 'log') {
        grid.style.setProperty('--row-log', `${Math.round(v)}px`);
      } else {
        grid.style.setProperty('--row-ro', `${Math.round(v)}px`);
        grid.classList.add('rz-ro');
      }
    }
    function clearSize(kind) {
      const vars = { col: ['--col-l', '--col-r'], log: ['--row-log'], ro: ['--row-ro'] }[kind];
      for (const v of vars) grid.style.removeProperty(v);
      if (kind === 'ro') grid.classList.remove('rz-ro');
    }

    const defs = [
      { kind: 'col', cls: 'rz-v', label: 'Resize the left and right columns' },
      { kind: 'log', cls: 'rz-h', label: 'Resize the log and terminal row', seg: 'l' },
      { kind: 'log', cls: 'rz-h', label: 'Resize the log and terminal row', seg: 'r' },
      { kind: 'ro', cls: 'rz-h', label: 'Resize the devices and rollout panels' },
    ];
    const handles = defs.map((d) => {
      const el = document.createElement('div');
      el.className = `rz ${d.cls}`;
      el.setAttribute('role', 'separator');
      el.setAttribute('aria-orientation', d.cls === 'rz-v' ? 'vertical' : 'horizontal');
      el.setAttribute('aria-label', d.label);
      el.title = 'Drag to resize · double-click to reset';
      grid.appendChild(el);
      d.el = el;
      return d;
    });

    function place() {
      const g = gapPx(), gr = R(grid), m = R(P.map), c = R(P.cards), ro = R(P.ro), lg = R(P.log), tm = R(P.term);
      const box = (d, x, y, w, h) => {
        d.el.style.left = `${Math.round(x - gr.left - grid.clientLeft)}px`;
        d.el.style.top = `${Math.round(y - gr.top - grid.clientTop)}px`;
        d.el.style.width = `${Math.round(w)}px`;
        d.el.style.height = `${Math.round(h)}px`;
      };
      for (const d of handles) {
        if (d.kind === 'col') box(d, m.right, m.top, g, tm.bottom - m.top);
        else if (d.kind === 'ro') box(d, c.left, c.bottom, c.width, g);
        else if (d.seg === 'l') box(d, m.left, m.bottom, m.width, g);
        else box(d, ro.left, ro.bottom, ro.width, g);
      }
    }

    // The pointer position -> the size, within the limits.
    function sizeAt(kind, e) {
      const g = gapPx(), [lo, hi] = limits(kind);
      let v;
      if (kind === 'col') v = (e.clientX - R(P.map).left - g / 2) / (R(P.cards).right - R(P.map).left - g);
      else if (kind === 'log') v = R(P.term).bottom - (e.clientY + g / 2);
      else v = R(P.ro).bottom - (e.clientY + g / 2);
      return clamp(v, lo, hi);
    }
    for (const d of handles) {
      const el = d.el;
      el.addEventListener('pointerdown', (e) => {
        if (e.button !== 0 || narrow()) return;
        e.preventDefault();
        el.setPointerCapture(e.pointerId);
        el.classList.add('drag');
        document.body.classList.add('rz-drag', d.cls === 'rz-v' ? 'rz-drag-v' : 'rz-drag-h');
      });
      el.addEventListener('pointermove', (e) => {
        if (!el.classList.contains('drag')) return;
        const v = sizeAt(d.kind, e);
        setSize(d.kind, v);
        saved[d.kind] = v;
        place();
      });
      const end = () => {
        if (!el.classList.contains('drag')) return;
        el.classList.remove('drag');
        document.body.classList.remove('rz-drag', 'rz-drag-v', 'rz-drag-h');
        persist();
      };
      el.addEventListener('pointerup', end);
      el.addEventListener('pointercancel', end);
      el.addEventListener('dblclick', () => {
        clearSize(d.kind);
        delete saved[d.kind];
        persist();
        place();
      });
    }

    // Stored sizes go back in (clamped to this window); nothing stored leaves the defaults alone.
    function restore() {
      if (narrow()) return;
      for (const kind of ['col', 'log', 'ro']) {
        if (!finite(saved[kind])) continue;
        setSize(kind, saved[kind]);
        const [lo, hi] = limits(kind);
        setSize(kind, clamp(saved[kind], lo, hi));
      }
      place();
    }
    restore();
    place();
    window.addEventListener('resize', () => { restore(); place(); });
    if (window.ResizeObserver) {
      const ob = new ResizeObserver(place);
      for (const el of [grid, ...Object.values(P)]) ob.observe(el);
    }
  }

  start();
  try { splitters(); } catch (e) { console.error('splitters:', e); }
})();
