// rii mission control — device icons. Drawn for this page (no icon pack, no brand marks).
// One grid and one stroke: a 24×24 box, 1.6 strokes with round ends, a few small solid parts; the
// colour is always currentColor (on the canvas: the colour given), so state and identity tint them.
// Every icon is plain path data, so the same drawing serves inline SVG and the map's canvas (Path2D).
// Which icon a device gets: RiiIcons.pick(kind, airframe) — docs/interfaces.md § Device icons.
'use strict';
window.RiiIcons = (() => {
  // A circle as path data (two arcs), so that a whole icon stays one path string.
  const o = (cx, cy, r) => `M${Math.round((cx - r) * 100) / 100} ${cy}a${r} ${r} 0 1 0 ${Math.round(2 * r * 100) / 100} 0a${r} ${r} 0 1 0 ${-Math.round(2 * r * 100) / 100} 0`;
  const dots = (pts, r) => pts.map(([x, y]) => o(x, y, r)).join('');
  // A rounded rectangle.
  const n = (v) => Math.round(v * 100) / 100;
  const rr = (x, y, w, h, r) =>
    `M${n(x + r)} ${y}h${n(w - 2 * r)}a${r} ${r} 0 0 1 ${r} ${r}v${n(h - 2 * r)}a${r} ${r} 0 0 1 ${-r} ${r}h${n(-(w - 2 * r))}a${r} ${r} 0 0 1 ${-r} ${-r}v${n(-(h - 2 * r))}a${r} ${r} 0 0 1 ${r} ${-r}z`;

  // Hexacopter geometry: six arms at 60°, rotors on a 7.8 circle.
  const hexAt = (r) => [-90, -30, 30, 90, 150, 210].map((a) => [12 + r * Math.cos((a * Math.PI) / 180), 12 + r * Math.sin((a * Math.PI) / 180)]);
  const f1 = (v) => Math.round(v * 100) / 100;
  const hexArms = hexAt(2.7).map((p, i) => `M${f1(p[0])} ${f1(p[1])}L${f1(hexAt(5.6)[i][0])} ${f1(hexAt(5.6)[i][1])}`).join('');
  const hexRotors = hexAt(7.9).map(([x, y]) => o(f1(x), f1(y), 2.3)).join('');

  // s = stroked, f = filled. Up is the front of the vehicle (the map turns it by the heading).
  const ICONS = {
    quad: {
      short: 'quadcopter',
      label: 'quadcopter, X frame (x500 class)',
      s: rr(9.6, 9.4, 4.8, 5.2, 1.1) + 'M9.6 9.6L7.3 7.3M14.4 9.6l2.3-2.3M9.6 14.4l-2.3 2.3M14.4 14.4l2.3 2.3' + dots([[5.3, 5.3], [18.7, 5.3], [5.3, 18.7], [18.7, 18.7]], 3),
      f: 'M12 5.9l1.5 2.2h-3z' + dots([[5.3, 5.3], [18.7, 5.3], [5.3, 18.7], [18.7, 18.7]], 0.9),
    },
    hex: {
      short: 'hexacopter',
      label: 'hexacopter',
      s: o(12, 12, 2.7) + hexArms + hexRotors,
      f: dots(hexAt(7.9).map(([x, y]) => [f1(x), f1(y)]), 0.75) + o(12, 12, 0.9),
    },
    plane: {
      short: 'fixed wing',
      label: 'fixed wing / VTOL',
      s: 'M12 2.6c.9 0 1.3 1 1.3 2.2v4.4l8.3 3.4v1.8L13.3 13v5.2l3.1 1.7v1.4L12 20.4l-4.4.9v-1.4l3.1-1.7V13l-8.3 1.4v-1.8l8.3-3.4V4.8c0-1.2.4-2.2 1.3-2.2z',
    },
    hub: {
      short: 'hub',
      label: 'hub / charging dock',
      s: rr(3.5, 10.5, 17, 9.5, 1.3) + 'M2 10.5l3.2-4.3h13.6L22 10.5M6.5 20v1.5M17.5 20v1.5',
      f: 'M12.9 11.9l-3.6 4.4h2.4l-.7 2.9 3.6-4.4h-2.4z',
    },
    laptop: {
      short: 'ground station',
      label: 'ground station (laptop)',
      s: rr(4.5, 4.5, 15, 10.5, 1.2) + 'M4.5 15h15l2.5 3.8H2zM9.4 9.6a3.7 3.7 0 0 1 5.2 0M10.8 11.1a1.7 1.7 0 0 1 2.4 0',
      f: o(12, 12.6, 0.85),
    },
    gpu: {
      short: 'GPU box',
      label: 'GPU compute box',
      s: rr(2.2, 5.5, 19.6, 12.5, 1.4) + o(8, 11.75, 3.1) + o(16, 11.75, 3.1) + 'M5.5 18v2.3M8.5 18v2.3M11.5 18v2.3M14.5 18v2.3',
      f: o(8, 11.75, 1.05) + o(16, 11.75, 1.05),
    },
    edge: {
      short: 'edge board',
      label: 'edge computer (Jetson-style module)',
      s: rr(2.8, 4.5, 18.4, 14, 1.4) + rr(7, 7.6, 10, 7.8, 0.9) + 'M10.3 7.6v7.8M13.7 7.6v7.8M5.5 18.5v2M8.5 18.5v2M11.5 18.5v2M14.5 18.5v2M17.5 18.5v2',
      f: o(5, 6.7, 0.7),
    },
    arm: {
      short: 'robot arm',
      label: 'robot arm',
      s: 'M4 21h12M7 21v-3h6v3' + o(10, 15.8, 1.7) + 'M9.5 14.2l-1.4-4.2' + o(7.6, 8.4, 1.7) + 'M9.2 7.9l5-1.6' + o(15.8, 5.8, 1.5) + 'M17.3 5.8h1.4M18.7 3.6v4.4M18.7 3.6h2.4M18.7 8h2.4',
      f: o(10, 15.8, 0.6) + o(7.6, 8.4, 0.6),
    },
    quadruped: {
      short: 'quadruped',
      label: 'quadruped robot',
      s: rr(3.6, 9.2, 13.4, 4.6, 1.6) + rr(17.6, 6.4, 4, 3.4, 1) + 'M17 10.4l1.2-.8M15.2 13.8l-1.8 3.2 2 3.2M6.6 13.8l-1.8 3.2 2 3.2',
      f: o(15.4, 20.3, 0.95) + o(6.8, 20.3, 0.95) + o(20.3, 8.1, 0.5),
    },
    boat: {
      short: 'boat',
      label: 'boat (a detection)',
      s: 'M2.8 13.6h18.4l-2.4 4a1.6 1.6 0 0 1-1.4.8H6.6a1.6 1.6 0 0 1-1.4-.8zM7.8 13.6V10h6.4l2.4 3.6M11 10V5.6M2.5 21.2c1.6 0 1.6-.9 3.2-.9s1.6.9 3.2.9 1.6-.9 3.2-.9 1.6.9 3.2.9 1.6-.9 3.2-.9 1.6.9 3.2.9',
      f: 'M11 5.6l3.6 1.5-3.6 1.4z',
    },
    generic: {
      short: 'unknown type',
      label: 'device of an unknown type',
      s: rr(4, 4, 16, 16, 2.2) + 'M8 9h8M8 12h8M8 15h4.5',
      f: o(16, 15, 1.05),
    },
  };

  // The first rule that matches the airframe / model string, then the kind; else `generic`.
  const RULES = [
    ['boat', /\b(boat|vessel|ship|kayak|usv)\b/],
    ['quadruped', /quadruped|robot[ -]?dog|\bspot\b|\bgo[12]\b|legged|anymal/],
    ['arm', /robot[ -]?arm|manipulator|\bur\d+e?\b|franka|xarm/],
    ['edge', /jetson|\borin\b|xavier|raspberry|\brpi\b|edge[ -]?(board|computer|module)/],
    ['gpu', /\bgpu\b|compute|cuda|\brtx\b|\ba100\b|\bh100\b|\bdgx\b|server|workstation/],
    ['laptop', /\bgcs\b|ground[ -]?station|laptop|\bqgc\b|operator/],
    ['hub', /\bhub\b|dock|charg|\bnest\b|base[ -]?station/],
    ['plane', /vtol|quadplane|fixed[ -]?wing|plane|tilt[ -]?rotor|\bwing\b/],
    ['hex', /\bhex|\by6\b|six[ -]?rotor/],
    ['quad', /x500|quad|\biris\b|\bx4\b|drone|multicopter|copter|\buav\b/],
  ];
  const match = (s) => {
    if (!s) return null;
    const t = String(s).toLowerCase();
    for (const [id, re] of RULES) if (re.test(t)) return id;
    return null;
  };
  const pick = (kind, airframe) => match(airframe) || match(kind) || 'generic';

  const svg = (id, cls = '', title = '') => {
    const i = ICONS[id] || ICONS.generic;
    const t = title ? `<title>${String(title).replace(/[&<>"']/g, '')}</title>` : '';
    return (
      `<svg class="di ${cls}" viewBox="0 0 24 24" ${title ? 'role="img"' : 'aria-hidden="true"'}>${t}` +
      `<path d="${i.s}" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round"/>` +
      (i.f ? `<path d="${i.f}" fill="currentColor"/>` : '') +
      '</svg>'
    );
  };

  // Canvas: the icon centred at (x, y), `size` px across, turned by `deg` (0 = the front up).
  const cache = {};
  const draw = (ctx, id, x, y, size, color, deg = 0) => {
    const i = ICONS[id] || ICONS.generic;
    const p = cache[id] || (cache[id] = { s: new Path2D(i.s), f: i.f ? new Path2D(i.f) : null });
    ctx.save();
    ctx.translate(x, y);
    if (deg) ctx.rotate((deg * Math.PI) / 180);
    ctx.scale(size / 24, size / 24);
    ctx.translate(-12, -12);
    ctx.lineWidth = 1.6;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.stroke(p.s);
    if (p.f) ctx.fill(p.f);
    ctx.restore();
  };

  // One hidden <svg> of <symbol>s, so that a long list (the log) refers to an icon instead of
  // repeating its paths: use(id) gives <svg><use href="#di-<id>"/></svg>.
  const sprite = () => {
    if (document.getElementById('di-sprite')) return;
    const syms = Object.entries(ICONS)
      .map(
        ([id, i]) =>
          `<symbol id="di-${id}" viewBox="0 0 24 24"><path d="${i.s}" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round"/>` +
          (i.f ? `<path d="${i.f}" fill="currentColor"/>` : '') +
          '</symbol>',
      )
      .join('');
    const holder = document.createElement('div');
    holder.innerHTML = `<svg id="di-sprite" width="0" height="0" aria-hidden="true">${syms}</svg>`;
    holder.firstChild.classList.add('di-sprite');
    document.body.prepend(holder.firstChild);
  };
  const use = (id, cls = '', title = '') => {
    const t = title ? `<title>${String(title).replace(/[&<>"']/g, '')}</title>` : '';
    return `<svg class="di ${cls}" viewBox="0 0 24 24" ${title ? 'role="img"' : 'aria-hidden="true"'}>${t}<use href="#di-${ICONS[id] ? id : 'generic'}"/></svg>`;
  };

  // ── Action buttons: one picture per CATEGORY of what a click does (the same on every button of it and in the legend).
  // look = an eye; direct = an arrow straight into one device; rollout = a hub that fans out to the drones, the canary marked;
  // world = a globe (the simulated world); hotswap = a chip with swap arrows (the model on the camera drone); viewer = a
  // window; flight = a paper plane (a command to a drone).
  const ACTIONS = {
    look: { s: 'M2.6 12S6 5.8 12 5.8 21.4 12 21.4 12 18 18.2 12 18.2 2.6 12 2.6 12z' + o(12, 12, 2.9), f: o(12, 12, 0.9), label: 'look only' },
    direct: { s: 'M12 3.2v9.1M8.3 8.8l3.7 3.7 3.7-3.7' + rr(5, 15.6, 14, 5, 1.5), f: o(16, 18.1, 0.8), label: 'direct install' },
    rollout: { s: o(12, 4.6, 2.1) + 'M12 6.7v3.2M6.5 13.8V12a2 2 0 0 1 2-2h7a2 2 0 0 1 2 2v1.8M12 9.9v3.9' + o(6.5, 16.2, 2.2) + o(12, 16.2, 2.2) + o(17.5, 16.2, 2.2), f: o(6.5, 16.2, 0.95), label: 'rollout' },
    world: { s: o(12, 12, 8.4) + 'M3.6 12h16.8M12 3.6c-3.6 3.4-3.6 13.4 0 16.8M12 3.6c3.6 3.4 3.6 13.4 0 16.8', label: 'simulated world' },
    hotswap: { s: rr(7, 7, 10, 10, 2) + 'M10 4.2v2.8M14 4.2v2.8M10 17v2.8M14 17v2.8M4.2 10h2.8M4.2 14h2.8M17 10h2.8M17 14h2.8M10 11.2h4.4l-1.3-1.3M14 12.8H9.6l1.3 1.3', label: 'hot swap on drone 1' },
    viewer: { s: rr(3, 4.5, 18, 12.5, 2) + 'M9 20h6M12 17v3M10.4 8.3v5l4.2-2.5z', label: 'open a viewer' },
    flight: { s: 'M3.2 11.2L20.8 3.4 13 21l-2.3-7.4z M10.7 13.6l10-10.2', label: 'flight command' },
  };
  // An action icon as inline SVG: ~13 px by the CSS class `ai`, the colour is the button's.
  const action = (id, cls = '') => {
    const i = ACTIONS[id] || ACTIONS.look;
    return (
      `<svg class="ai ${cls}" viewBox="0 0 24 24" aria-hidden="true">` +
      `<path d="${i.s}" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"/>` +
      (i.f ? `<path d="${i.f}" fill="currentColor"/>` : '') +
      '</svg>'
    );
  };

  return { ICONS, ACTIONS, action, RULES, pick, svg, use, sprite, draw, ids: Object.keys(ICONS), label: (id) => (ICONS[id] || ICONS.generic).label, short: (id) => (ICONS[id] || ICONS.generic).short };
})();
