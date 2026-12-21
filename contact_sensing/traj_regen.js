// Re-plan a path saved from the planner page (demo_workspace (1).html) ('경로 저장 (JSON)') for another cylinder radius, with the page's own
// planner (its <script id="core-src"> block, so it always matches the page; the page's joint smoothing too) and the same
// parameters the page used (saved in the file). Output: the same JSON format as the page's button.
//
//   node traj_regen.js <saved.json> <R mm> <out.json>        (Node 14+; traj_player.py calls this)
//
// Only the radius changes: R and the soft-contact press delta = min(Fc / kc, 0.6 R), as readP() in the page.
"use strict";
const fs = require("fs"), path = require("path");
const [src, Rs, dst] = process.argv.slice(2);
if (!src || !Rs || !dst) { console.error("usage: node traj_regen.js <saved.json> <R mm> <out.json>"); process.exit(2); }
// the planner page (override: HAND_PLANNER_PAGE=/path/to/page.html)
const PAGE = process.env.HAND_PLANNER_PAGE || path.join(__dirname, "..", "demo_workspace (1).html");
const html = fs.readFileSync(PAGE, "utf8");
const m0 = html.match(/<script id="core-src" type="text\/plain">([\s\S]*?)<\/script>/);
if (!m0) { console.error(`${path.basename(PAGE)}: core-src 스크립트를 찾지 못함`); process.exit(1); }
const mod = { exports: {} };
// smoothFrames is not in the page's export list (the page's worker calls it directly)
new Function("module", "exports", m0[1] + '\nif (typeof smoothFrames === "function") module.exports.smoothFrames = smoothFrames;')(mod, mod.exports);
const core = mod.exports;

const doc = JSON.parse(fs.readFileSync(src, "utf8"));
const P = Object.assign({}, doc.params);
if (!P || P.mode === "usb") { console.error("USB 경로는 반경을 바꿀 수 없음"); process.exit(1); }
const R = parseFloat(Rs);
if (!(R > 1 && R < 80)) { console.error(`반경 ${Rs} mm: 1~80 mm 사이로`); process.exit(1); }
P.R = R;
P.delta = P.soft ? Math.min(P.Fc / P.kc, 0.6 * R) : 0;
let lastPct = -1;
P.onProgress = (k, n) => { const pct = Math.floor(100 * k / n); if (pct >= lastPct + 10) { lastPct = pct; console.log(`progress ${pct}`); } };
let F = core.plan(P).frames;
delete P.onProgress;
if (P.smoothSigma > 0 && core.smoothFrames) {  // as the page's worker does after plan()
  console.log("progress smoothing");
  F = core.smoothFrames(P, F, P.smoothSigma);
}
if (!F.length) { console.error("계산 결과 프레임 없음"); process.exit(1); }
const T = doc.T || 5, dt = T / Math.max(1, F.length - 1), r4 = v => +(+v).toFixed(4);
const out = { source: `${path.basename(PAGE)} planner via traj_regen.js (from ${path.basename(src)}, R ${doc.params.R} -> ${R} mm)`,
  page: path.basename(PAGE), saved: new Date().toISOString(), mode: P.mode, method: null, T: r4(dt * (F.length - 1)), dt: r4(dt), joints: doc.joints,
  note: doc.note, params: P, stop: F[0].stop || F[0].firstBad || null,
  frames: F.map((f, i) => {
    const o = { t: r4(i * dt), th: f.x.slice(0, 4).map(r4), phase: f.phase, obj: f.x.slice(4, 7).map(r4),
      slip: [r4(f.slipL || 0), r4(f.slipR || 0)] };
    const st = core.evalState(P, f.x);
    o.c = [st.cL, st.cR].map(c => [...c.cp.map(r4), ...c.nrm.map(r4), c.link]);
    if (f.why && f.why.length) o.why = f.why;
    return o; }) };
fs.writeFileSync(dst, JSON.stringify(out));
console.log(`done ${F.length} frames, R ${R} mm, delta ${P.delta.toFixed(2)} mm` + (out.stop ? `, stop: ${JSON.stringify(out.stop)}` : ""));
