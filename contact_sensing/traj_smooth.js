// Smooth a path saved from demo_workspace.html and re-fit it to the object, with the page's own geometry.
//
//   node traj_smooth.js <in.json> <out.json> [sigma frames = 3]        (Node 14+; traj_player.py calls this)
//
// The planner moves in small stair steps (e.g. the rolling finger's th2 jumps 3 deg in one frame while both th1
// open a little and the object jumps): on the real hand a joint that lags such a step opens the grip for a moment.
// Here all 7 state values (4 joints, object x, y, phi) are smoothed over time (Gaussian, sigma frames; the ends are
// mirrored, so nothing is extrapolated past the planned start and end), then each finger's joints are corrected (least
// motion, page geometry) until its surface is again exactly R - delta from the object centre, as planned.
"use strict";
const fs = require("fs"), path = require("path");
const [src, dst, sigArg] = process.argv.slice(2);
if (!src || !dst) { console.error("usage: node traj_smooth.js <in.json> <out.json> [sigma frames]"); process.exit(2); }
const PAGE = process.env.HAND_PLANNER_PAGE || path.join(__dirname, "..", "demo_workspace (1).html");
const html = fs.readFileSync(PAGE, "utf8");
const m0 = html.match(/<script id="core-src" type="text\/plain">([\s\S]*?)<\/script>/);
const mod = { exports: {} };
new Function("module", "exports", m0[1])(mod, mod.exports);
const core = mod.exports;

const doc = JSON.parse(fs.readFileSync(src, "utf8"));
const P = doc.params, F = doc.frames, n = F.length;
if (!P || P.mode === "usb" || !F[0].obj) { console.error("굴리기 경로만 매끄럽게 할 수 있음"); process.exit(1); }
const sigma = Math.max(0.5, parseFloat(sigArg || "3"));
const target = P.R - (P.delta || 0);
const X0 = F.map(f => [...f.th.slice(0, 4), ...f.obj]);

// Gaussian smoothing (mirrored ends: nothing is extrapolated past the planned start and end)
const smooth = (Y, sg) => {
  const r = Math.ceil(3 * sg), w = [];
  for (let k = -r; k <= r; k++) w.push(Math.exp(-0.5 * (k / sg) ** 2));
  const at = (i, j) => Y[i < 0 ? -i : i >= n ? 2 * (n - 1) - i : i][j];
  return Y.map((_, i) => Y[0].map((__, j) => {
    let s = 0, ws = 0;
    for (let k = -r; k <= r; k++) { const ii = Math.min(Math.max(i + k, -(n - 1)), 2 * (n - 1)); s += w[k + r] * at(ii, j); ws += w[k + r]; }
    return s / ws; }));
};

// re-fit: each finger's surface back to R - delta from the object centre (least joint motion, joint limits kept)
const lim = [[P.th1min, P.th1max], [P.th2min, P.th2max]];
const dist = (x, side) => { const st = core.evalState(P, x); return (side === 0 ? st.cL : st.cR).d; };
const fit = Y => {
  let err = 0;
  for (const x of Y) for (const side of [0, 1]) {
    for (let it = 0; it < 40; it++) {
      const e = dist(x, side) - target;                      // > 0: surface too far from the object
      if (Math.abs(e) < 0.005) break;
      const J = [0, 1].map(j => { const y = x.slice(); y[2 * side + j] += 0.02; return (dist(y, side) - dist(x, side)) / 0.02; });
      const free = J.map((g, j) => { const v = x[2 * side + j]; return !((v <= lim[j][0] + 1e-6 && -e * g < 0) || (v >= lim[j][1] - 1e-6 && -e * g > 0)); });
      const gg = J.reduce((s, g, j) => s + (free[j] ? g * g : 0), 0);
      if (gg < 1e-6) break;
      // small steps (<= 0.25 deg): the surface distance has kinks (fingertip corner, contact changing links)
      const dq = J.map((g, j) => free[j] ? -e * g / gg : 0), big = Math.max(...dq.map(Math.abs));
      const k = big > 0.25 ? 0.25 / big : 1;
      dq.forEach((d, j) => { const q = 2 * side + j; x[q] = Math.min(Math.max(x[q] + k * d, lim[j][0]), lim[j][1]); });
    }
    err = Math.max(err, Math.abs(dist(x, side) - target));
  }
  return err;
};
const errOf = Y => Math.max(...Y.map(x => Math.max(Math.abs(dist(x, 0) - target), Math.abs(dist(x, 1) - target))));
const X = smooth(X0, sigma);
const before = errOf(X);
const after = fit(X);
let moved = 0;
X.forEach((x, i) => { for (let j = 0; j < 4; j++) moved = Math.max(moved, Math.abs(x[j] - X0[i][j])); });
const step = Y => Math.max(...Y.slice(1).map((x, i) => Math.max(...[0, 1, 2, 3].map(j => Math.abs(x[j] - Y[i][j])))));
const r4 = v => +(+v).toFixed(4);
const out = Object.assign({}, doc, {
  source: `${doc.source || ""} · smoothed by traj_smooth.js (sigma ${sigma} frames, re-fitted to R ${P.R} - delta ${P.delta})`,
  smooth: { sigma, from: path.basename(src), fit_err_mm: [r4(before), r4(after)], max_joint_change_deg: r4(moved) },
  frames: F.map((f, i) => {
    const x = X[i], st = core.evalState(P, x);
    const o = Object.assign({}, f, { th: x.slice(0, 4).map(r4), obj: x.slice(4, 7).map(r4) });
    o.c = [st.cL, st.cR].map(c => [...c.cp.map(r4), ...c.nrm.map(r4), c.link]);
    return o; }) });
fs.writeFileSync(dst, JSON.stringify(out));
console.log(`done ${n} frames, sigma ${sigma}: contact distance error before fit ${before.toFixed(2)} mm -> after ${after.toFixed(3)} mm, ` +
  `largest joint change ${moved.toFixed(2)} deg, largest per-frame joint step ${step(X0).toFixed(2)} -> ${step(X).toFixed(2)} deg`);
