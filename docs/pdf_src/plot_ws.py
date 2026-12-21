import json, math, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Polygon, Circle
for f in font_manager.findSystemFonts():
    if "NotoSansCJK-Regular" in f: font_manager.fontManager.addfont(f)
plt.rcParams.update({"font.family": "Noto Sans CJK JP", "font.size": 9.5, "axes.unicode_minus": False})
OUT = "/home/jy/kotaiho/in_hand_project/docs/figs/"
G = json.load(open("geom.json")); TRAJ = json.load(open("/home/jy/kotaiho/in_hand_project/traj_tip_R15 .json")); P = TRAJ["params"]
W = np.load("workspace_D30.npz"); xs, ys = W["xs"], W["ys"]; R = float(W["R"])
d, l1 = P["d"], P["l1"]
def frames(side, t1, t2):
    s = 1 if side == 0 else -1
    T1, T2 = math.radians(t1), math.radians(t1 + t2)
    e1, e2 = np.array([s * math.sin(T1), math.cos(T1)]), np.array([s * math.sin(T2), math.cos(T2)])
    n1, n2 = np.array([s * math.cos(T1), -math.sin(T1)]), np.array([s * math.cos(T2), -math.sin(T2)])
    a1 = np.array([-d / 2 if side == 0 else d / 2, 0.0]); a2 = a1 + l1 * e1
    return {1: (a1, e1, n1), 2: (a2, e2, n2)}
def draw_hand(ax, th, alpha=1.0, z=3):
    for side in (0, 1):
        F = frames(side, th[2 * side], th[2 * side + 1])
        for lk, key in ((1, "link1"), (2, "link2")):
            o, e, n = F[lk]
            for poly in G[key]:
                pts = np.array(poly["pts"]); wpts = o + pts[:, :1] * e + pts[:, 1:2] * n
                ax.add_patch(Polygon(wpts, closed=True, fc="#d0d7de", ec="#57606a", lw=0.6, alpha=alpha, zorder=z))
    for poly in G["base"]:
        ax.add_patch(Polygon(np.array(poly["pts"]), closed=True, fc="#eaeef2", ec="#8c959f", lw=0.6, zorder=1))
fig, ax = plt.subplots(figsize=(7.4, 7.0))
ext = [xs[0] - 0.5, xs[-1] + 0.5, ys[0] - 0.5, ys[-1] + 0.5]
one = (W["left"] | W["right"]).astype(float)
ax.imshow(np.where(one > 0, 1.0, np.nan), origin="lower", extent=ext, cmap=matplotlib.colors.ListedColormap(["#f1f3f5"]), zorder=0, interpolation="nearest")
ax.imshow(np.where(W["feas"], 1.0, np.nan), origin="lower", extent=ext, cmap=matplotlib.colors.ListedColormap(["#b6d7f5"]), zorder=0.5, interpolation="nearest")
ax.contour(xs, ys, W["feas"].astype(float), levels=[0.5], colors=["#1f6feb"], linewidths=1.0, zorder=2)
f0 = TRAJ["frames"][0]; draw_hand(ax, f0["th"], alpha=0.9)
O = np.array([f["obj"] for f in TRAJ["frames"]])
ax.plot(O[:, 0], O[:, 1], "-", color="#cf222e", lw=1.8, zorder=6)
ax.add_patch(Circle(O[0, :2], R, fc="none", ec="#cf222e", lw=1.2, ls="--", zorder=6))
ax.plot(*O[0, :2], "o", color="#cf222e", ms=6, zorder=7); ax.plot(*O[-1, :2], "s", color="#cf222e", ms=6, zorder=7)
ax.annotate("경로 시작 (원통 지름 30)", O[0, :2], (O[0, 0] + 12, O[0, 1] - 22), color="#cf222e", fontsize=9, arrowprops=dict(arrowstyle="-", color="#cf222e", lw=0.7), zorder=8)
ax.annotate("경로 끝", O[-1, :2], (O[-1, 0] - 40, O[-1, 1] + 18), color="#cf222e", fontsize=9, arrowprops=dict(arrowstyle="-", color="#cf222e", lw=0.7), zorder=8)
yy, xx = np.nonzero(W["feas"]); sel = np.abs(xs[xx]) < 60
ytop = ys[yy[sel]].max()
ax.axhline(ytop, color="#1f6feb", lw=0.8, ls=":", zorder=2)
ax.text(-98, ytop + 3, f"두 손가락 사이에서 중심이 갈 수 있는 가장 높은 곳 ≈ y {ytop:.0f} mm", color="#0b4f9c", fontsize=8.8)
ax.set_xlim(-100, 100); ax.set_ylim(-10, 225); ax.set_aspect("equal")
ax.set_xlabel("x [mm] (플래너 좌표: 두 관절1 축의 중점이 원점)"); ax.set_ylabel("y [mm]")
ax.grid(alpha=0.2)
ax.set_title("지름 30 mm 원통의 중심이 갈 수 있는 범위와 플래너 경로", fontsize=11)
from matplotlib.patches import Patch
from matplotlib.lines import Line2D
ax.legend(handles=[Patch(fc="#b6d7f5", ec="#1f6feb", label="두 손가락이 동시에 닿고 마찰원뿔 안 (가능 범위)"),
                   Patch(fc="#f1f3f5", ec="#d0d7de", label="한 손가락만 닿을 수 있음"),
                   Line2D([], [], color="#cf222e", lw=1.8, label="경로 (물체 중심, 220프레임)")],
          loc="lower center", fontsize=8.3, framealpha=0.95)
fig.tight_layout(); fig.savefig(OUT + "workspace_D30.png", dpi=170); plt.close(fig)
print("ytop", ytop, "start", O[0], "end", O[-1])
