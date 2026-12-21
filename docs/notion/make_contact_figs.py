"""Concept figures for 접촉센싱_물체중심추종_정리.md (planner 2D frame, simplified finger outline). python3 make_contact_figs.py"""
import math, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Polygon, Circle, FancyArrowPatch
from scipy.optimize import least_squares
for f in font_manager.findSystemFonts():
    if "NotoSansCJK-Regular" in f: font_manager.fontManager.addfont(f)
plt.rcParams.update({"font.family": "Noto Sans CJK JP", "font.size": 10, "axes.unicode_minus": False})
OUT = "/home/jy/kotaiho/in_hand_project/docs/notion/images/"
d, l1, l2, b, mtop = 120, 112, 81.5, 31.5, 11.25
h = b / 2
INK, MUTE, FING, BLUE, RED, GREEN, ORANGE = "#222", "#888", "#d9dde3", "#1f6feb", "#d1242f", "#1a7f37", "#bc4c00"

def finger(side, t1, t2):
    s = 1 if side == 0 else -1
    T1, T2 = math.radians(t1), math.radians(t1 + t2)
    e1, e2 = np.array([s * math.sin(T1), math.cos(T1)]), np.array([s * math.sin(T2), math.cos(T2)])
    n1, n2 = np.array([s * math.cos(T1), -math.sin(T1)]), np.array([s * math.cos(T2), -math.sin(T2)])
    a1 = np.array([-d / 2 if side == 0 else d / 2, 0.0]); a2 = a1 + l1 * e1; tc = a2 + (l2 - h) * e2
    return dict(a1=a1, a2=a2, tc=tc, e1=e1, e2=e2, n1=n1, n2=n2)

def outline(g, n=40):
    """Closed outline: link1 rect, knuckle, link2 rect, tip half circle (union drawn as two polygons)."""
    a1, a2, tc, e1, e2, n1, n2 = (g[k] for k in ("a1", "a2", "tc", "e1", "e2", "n1", "n2"))
    L1 = [a1 - mtop * e1 + h * n1, a2 + h * n1, a2 - h * n1, a1 - mtop * e1 - h * n1]
    ang0 = math.atan2(n2[1], n2[0])
    tip = [tc + h * np.array([math.cos(ang0 + k * math.pi / n), math.sin(ang0 + k * math.pi / n)]) for k in range(n + 1)]
    # tip arc from +n2 over the end to -n2 : choose the direction going through +e2
    mid = tc + h * np.array([math.cos(ang0 + math.pi / 2), math.sin(ang0 + math.pi / 2)])
    if (mid - tc) @ e2 < 0:
        tip = [tc + h * np.array([math.cos(ang0 - k * math.pi / n), math.sin(ang0 - k * math.pi / n)]) for k in range(n + 1)]
    L2 = [a2 + h * n2] + tip + [a2 - h * n2]
    return np.array(L1), np.array(L2)

def sd_finger(p, g):
    """(distance, closest point, outward normal) to the simplified finger (rects + circles)."""
    best = None
    shapes = [("rect", g["a1"], g["e1"], g["n1"], -mtop, l1), ("circ", g["a2"]), ("rect", g["a2"], g["e2"], g["n2"], 0, l2 - h), ("circ", g["tc"])]
    for S in shapes:
        if S[0] == "circ":
            v = p - S[1]; L = np.linalg.norm(v); r = (L - h, S[1] + v / L * h, v / L)
        else:
            _, o, e, n, A0, A1 = S; v = p - o; x, y = v @ e, v @ n
            cx, cy = min(max(x, A0), A1), min(max(y, -h), h); cp = o + cx * e + cy * n; w = p - cp; L = np.linalg.norm(w)
            r = (L, cp, w / L) if L > 1e-9 else (0, cp, n)
        if best is None or r[0] < best[0]: best = r
    return best

def draw_finger(ax, g, label=None):
    for P in outline(g):
        ax.add_patch(Polygon(P, closed=True, fc=FING, ec="#6e7781", lw=1.0, zorder=1))
    ax.add_patch(Circle(g["a2"], h, fc=FING, ec="#6e7781", lw=1.0, zorder=1))
    for P in outline(g):
        ax.add_patch(Polygon(P, closed=True, fc=FING, ec="none", zorder=1.1))
    for a in (g["a1"], g["a2"]):
        ax.plot(*a, "o", ms=4, color="#6e7781", zorder=2)

def arrow(ax, p, q, color, lw=2.0, ms=14, z=5):
    ax.add_patch(FancyArrowPatch(tuple(p), tuple(q), arrowstyle="-|>", mutation_scale=ms, lw=lw, color=color, zorder=z))

# ---------------- figure 1: force line -> contact point ----------------
fig, ax = plt.subplots(figsize=(7.6, 8.0))
g = finger(0, 4, 22)
draw_finger(ax, g)
O = np.array([-60.0, -48.75])  # sensor moment origin (planner frame): 9.25 mm below the tool face
ax.add_patch(Polygon([[-98, -39.5], [-22, -39.5], [-22, -60], [-98, -60]], fc="#f3e6c8", ec="#9a6700", lw=1, zorder=1))
ax.text(-96, -57, "6축 F/T 센서", fontsize=9, color="#9a6700")
ax.plot(*O, "s", color=INK, ms=6, zorder=6); ax.text(O[0] + 3, O[1] + 3, "O (센서 모멘트 원점)", fontsize=9)
sc = 40.0
c = g["a2"] + sc * g["e2"] + h * g["n2"]
nrm, tan = g["n2"], g["e2"]
Fdir = -nrm * math.cos(math.radians(20)) - tan * math.sin(math.radians(20))  # into the finger, tilted by friction
Fdir /= np.linalg.norm(Fdir)
F = 9.0 * Fdir
r0 = O + np.cross(np.r_[F, 0], np.r_[0, 0, np.cross(c - O, F)])[:2] / (F @ F)
line = np.array([r0 + t * Fdir for t in (-60, 95)])
ax.plot(line[:, 0], line[:, 1], "--", color=GREEN, lw=1.4, zorder=3)
ax.plot([O[0], r0[0]], [O[1], r0[1]], ":", color=INK, lw=1.2, zorder=3)
ax.plot(*r0, "o", color=GREEN, ms=5, zorder=6)
ax.annotate(r"$r_0 = F \times M / |F|^2$" + "\n(작용선에서 O와 가장 가까운 점)", r0, (r0[0] + 8, r0[1] - 30), color=GREEN,
            fontsize=9, arrowprops=dict(arrowstyle="-", color=GREEN, lw=0.8))
mid = (O + r0) / 2
ax.text(mid[0] + 4, mid[1] - 6, "거리 = |M| / |F|", fontsize=9)
q = r0 + 85 * Fdir
ax.text(q[0] - 40, q[1] + 6, "힘 작용선  " + r"$r(t) = r_0 + t\,F/|F|$", color=GREEN, fontsize=9)
arrow(ax, c - 38 * Fdir, c, RED, lw=2.4)
st = c - 40 * Fdir
ax.text(st[0] + 2, st[1] + 4, "F : 물체가 손가락을 미는 힘\n(마찰 성분 포함해도 됨)", color=RED, fontsize=9)
ax.plot(*c, "o", color=RED, ms=8, zorder=7)
ax.annotate("c : 작용선이 표면에 처음 들어가는 점\n= 접촉점 (n·F < 0 인 면)", c, (c[0] + 18, c[1] + 26), color=RED, fontsize=9,
            arrowprops=dict(arrowstyle="-", color=RED, lw=0.8))
o2, e2, n2 = g["a2"], g["e2"], g["n2"]
t_exit = ((o2 - h * n2 - c) @ n2) / (Fdir @ n2)
ex = c + t_exit * Fdir
ax.plot(*ex, "o", mfc="white", mec=MUTE, ms=7, zorder=7)
ax.annotate("뒷면 교점\n(n·F > 0 → 제외)", ex, (ex[0] - 70, ex[1] - 40), color=MUTE, fontsize=8.5,
            arrowprops=dict(arrowstyle="-", color=MUTE, lw=0.8))
arrow(ax, c, c + 13 * nrm, BLUE, lw=1.6, ms=10)
ax.text(*(c + 13 * nrm + np.array([-2, -9])), "n", color=BLUE, fontsize=10)
fig.text(0.02, 0.015, "① 영점·보정한 F, M  ② M = c × F 를 만족하는 c 는 직선 하나(힘 작용선)  "
         "③ 현재 관절각으로 놓은 손가락 표면과의 첫 교점 = 접촉점", fontsize=9)
ax.set_aspect("equal"); ax.set_xlim(-130, 90); ax.set_ylim(-65, 225)
ax.set_xlabel("x [mm] (플래너 좌표)"); ax.set_ylabel("y [mm]"); ax.grid(alpha=0.25)
ax.set_title("힘 작용선으로 접촉점 찾기 (손가락 1개, 평면 단면)")
fig.tight_layout(rect=(0, 0.03, 1, 1)); fig.savefig(OUT + "contact_force_line.png", dpi=150); plt.close(fig)

# ---------------- figure 2: object centre from two contacts ----------------
R, delta = 15.0, 0.5
th = [-5.2248, -0.0285, 5.3222, 67.3916]   # frame 100 of the saved D30 path
gL, gR = finger(0, th[0], th[1]), finger(1, th[2], th[3])
def res(p):
    return [sd_finger(p, gL)[0] - (R - delta), sd_finger(p, gR)[0] - (R - delta)]
p = least_squares(res, np.array([-45.3, 132.9])).x
fig, (ax0, ax) = plt.subplots(1, 2, figsize=(11, 6.9), gridspec_kw=dict(width_ratios=[1, 1.25]))
for a in (ax0, ax):
    draw_finger(a, gL); draw_finger(a, gR)
    a.add_patch(Circle(p, R, fc="#ddf4ff", ec=BLUE, lw=1.4, zorder=2))
    a.set_aspect("equal"); a.grid(alpha=0.25)
ax0.add_patch(plt.Rectangle((p[0] - 32, p[1] - 28), 64, 56, fill=False, ec=INK, lw=1, ls="--", zorder=9))
ax0.set_xlim(-110, 100); ax0.set_ylim(-25, 225); ax0.set_title("전체 (지름 30 경로, 프레임 100)", fontsize=10)
ax0.set_xlabel("x [mm] (플래너 좌표)"); ax0.set_ylabel("y [mm]")
ax.plot(*p, "+", color=BLUE, ms=14, mew=2, zorder=8)
ax.annotate(r"$\hat{p}$ (물체 중심)", p, (p[0] - 9, p[1] - 14), color=BLUE, fontsize=11,
            arrowprops=dict(arrowstyle="-", color=BLUE, lw=0.8))
for g, name, fsgn in ((gL, "L", 1), (gR, "R", -1)):
    dd, cp, n = sd_finger(p, g)
    t = np.array([-n[1], n[0]])
    Fd = n + 0.4 * fsgn * t; Fd /= np.linalg.norm(Fd)
    ln = np.array([cp - 25 * Fd, cp + 45 * Fd]); ax.plot(ln[:, 0], ln[:, 1], ":", color=RED, lw=1.1, zorder=3)
    arrow(ax, cp - 12 * Fd, cp, RED, lw=2.0, ms=11, z=6)
    arrow(ax, cp, cp + (R - delta) * n, BLUE, lw=1.4, ms=9, z=6)
    ax.plot(*cp, "o", color=RED, ms=7, zorder=7)
    off = np.array([-6, 1.5]) if name == "L" else np.array([1.5, -4])
    ax.text(*(cp + off), f"$c_{name}$", color=RED, fontsize=12)
ax.text(p[0] - 30, p[1] + 24, "파란 화살표: 법선 n × (R−δ) → 중심\n빨간 화살표·점선: 손가락이 미는 힘(마찰 포함)과 작용선",
        fontsize=8.5, va="top", bbox=dict(fc="white", ec="#d0d7de", alpha=0.9))
ax.set_xlim(p[0] - 32, p[0] + 32); ax.set_ylim(p[1] - 28, p[1] + 28)
ax.set_title("확대: 접촉점 + (R−δ)·법선 = 중심", fontsize=10); ax.set_xlabel("x [mm]")
fig.text(0.02, 0.012, r"$\hat{p}_i = c_i + (R-\delta)\,n_i$" + "\n· 마찰이 있으면 힘의 작용선은 중심을 지나지 않으므로 힘 방향이 아니라 표면 법선을 쓴다"
         "\n· 두 추정의 차이 |p̂_L − p̂_R| = 오차·미끄러짐·지름 오차의 지표".replace("p̂_L", "$\\hat{p}_L$").replace("p̂_R", "$\\hat{p}_R$"), fontsize=9, va="bottom")
fig.suptitle("두 접촉점에서 원통 중심 추정", fontsize=12)
fig.tight_layout(rect=(0, 0.13, 1, 0.97)); fig.savefig(OUT + "contact_object_center.png", dpi=150); plt.close(fig)
print("saved", p)
