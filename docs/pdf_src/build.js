const fs = require("fs"), katex = require("katex");
let s = fs.readFileSync("src.html", "utf8");
const fill = {
  WS_CAPTION: "양옆(손가락 바깥쪽)의 파란 부분은 손가락을 거의 옆으로 눕힌(θ₁ ≈ ±90°) 자세로만 닿는 곳이라 실제로는 쓰기 어렵습니다.",
  WS_CHECK: "지금 경로(220프레임)는 모두 범위 안이고, 경계에 가장 가까운 곳(프레임 33)에서도 약 33 mm 여유가 있습니다.",
  WS_MAX: "두 손가락 사이에서 중심이 갈 수 있는 가장 높은 곳은 y ≈ 190 mm(손끝 근처)입니다. 좌우 폭은 높이마다 달라서 y 150 mm에서 x −86~+86 mm, y 180 mm에서 −48~+48 mm입니다. 시작점은 이 범위 안에서 경계와 10 mm 이상 떨어진 곳으로 잡습니다.",
};
for (const [k, v] of Object.entries(fill)) { if (!s.includes(`%%${k}%%`)) throw new Error(k); s = s.split(`%%${k}%%`).join(v); }
let n = 0, bad = [];
const render = (tex, display) => { n++; try { return katex.renderToString(tex, { displayMode: display, throwOnError: true, strict: false, output: "html" }); }
  catch (e) { bad.push(e.message.slice(0, 160)); return `<span style="color:red">${tex}</span>`; } };
s = s.replace(/\$\$([\s\S]+?)\$\$/g, (_, t) => render(t.trim(), true));
s = s.replace(/\\\(([\s\S]+?)\\\)/g, (_, t) => render(t.trim(), false));
fs.writeFileSync("/home/jy/kotaiho/in_hand_project/docs/CONTACT_path_following_2026-12-21.html", s);
console.log(`${n} formulas, ${bad.length} errors`); bad.forEach(b => console.log(" -", b));
