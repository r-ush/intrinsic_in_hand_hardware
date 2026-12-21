import json, math, csv, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
for f in font_manager.findSystemFonts():
    if "NotoSansCJK-Regular" in f: font_manager.fontManager.addfont(f)
plt.rcParams.update({"font.family": "Noto Sans CJK JP", "font.size": 9.5, "axes.unicode_minus": False,
                     "axes.spines.top": False, "axes.spines.right": False})
OUT = "/home/jy/kotaiho/in_hand_project/docs/figs/"
C = ["#0969da", "#cf222e", "#1a7f37", "#8250df"]
d = json.load(open("/home/jy/kotaiho/in_hand_project/traj_tip_R15 .json"))
TH = np.array([f["th"] for f in d["frames"]])          # page order [L1, L2, R1, R2]; page R = rolling finger
Q = TH[:, [2, 3, 0, 1]]                                  # rolling th1, th2, holding th1, th2
names = ["굴리는 손가락 $\\theta_1$", "굴리는 손가락 $\\theta_2$", "받치는 손가락 $\\theta_1$", "받치는 손가락 $\\theta_2$"]
n = len(Q); dQ = np.diff(Q, axis=0)                      # per segment (frame k -> k+1)
# (1) uniform: whole path in T = 5 s, constant frame rate (page playback)
T = 5.0; dt_u = T / (n - 1)
v_u = dQ / dt_u
t_u = np.arange(n - 1) * dt_u + dt_u / 2
# (2) time scaling with joint limits: |qdot| <= VMAX, |qddot| <= AMAX (frames/s cap per segment, forward/backward passes)
VMAX, AMAX = 20.0, 60.0
g = np.abs(dQ).max(1) + 1e-9                             # deg per frame (largest joint) for each segment
cap = VMAX / g                                           # frames/s
acc = AMAX / g                                           # frames/s^2 (along the path, curvature term left out)
sd = np.zeros(n)                                         # path speed at the nodes (frames/s), 0 at both ends
nodecap = np.r_[0, np.minimum(cap[:-1], cap[1:]), 0]
for k in range(1, n):  sd[k] = min(nodecap[k], math.sqrt(sd[k - 1] ** 2 + 2 * acc[k - 1]))
for k in range(n - 2, -1, -1): sd[k] = min(sd[k], math.sqrt(sd[k + 1] ** 2 + 2 * acc[k]))
dt_s = 2.0 / np.maximum(sd[:-1] + sd[1:], 1e-9)
v_s = dQ / dt_s[:, None]
t_s = np.cumsum(dt_s) - dt_s / 2
fig, axs = plt.subplots(3, 1, figsize=(7.6, 8.4), gridspec_kw=dict(height_ratios=[1, 1, 1]))
ax = axs[0]
for j in range(4): ax.plot(np.arange(n), Q[:, j], color=C[j], lw=1.6, label=names[j])
ax.set_xlabel("프레임 (경로 진행)"); ax.set_ylabel("관절각 [°]"); ax.set_title("① 경로의 관절각 (지름 30, 페이지에서 매끄럽게 σ 2, 220프레임)", fontsize=10, loc="left")
ax.legend(fontsize=8, ncol=2, frameon=False); ax.grid(alpha=0.25)
ax = axs[1]
for j in range(4): ax.plot(t_u, v_u[:, j], color=C[j], lw=1.4)
ax.axhline(41, color="#9a6700", lw=0.9, ls="--"); ax.axhline(-41, color="#9a6700", lw=0.9, ls="--")
ax.text(3.55, 46, "모터 Profile Velocity 30 → 41°/s 한계", color="#9a6700", fontsize=8.3)
ax.set_xlabel("시간 [s]"); ax.set_ylabel("관절 각속도 [°/s]")
ax.set_title(f"② 같은 간격으로 재생 (전체 {T:g} s): 최고 {np.abs(v_u).max():.0f}°/s, 시작·끝에서 속도가 0→최고로 순간 점프", fontsize=10, loc="left")
ax.grid(alpha=0.25)
ax = axs[2]
for j in range(4): ax.step(np.r_[0, np.cumsum(dt_s)], np.r_[v_s[:, j], v_s[-1, j]], where="post", color=C[j], lw=1.3)
ax.axhline(VMAX, color="#57606a", lw=0.9, ls="--"); ax.axhline(-VMAX, color="#57606a", lw=0.9, ls="--")
ax.text(3.2, -VMAX + 1.5, f"각속도 한계 ±{VMAX:g}°/s", color="#57606a", fontsize=8.3)
ax.set_xlabel("시간 [s]"); ax.set_ylabel("관절 각속도 [°/s]")
ax.set_title(f"③ 관절 각속도 ≤ {VMAX:g}°/s, 각가속도 ≤ {AMAX:g}°/s²로 시간 배분: 전체 {dt_s.sum():.1f} s, 0에서 출발해 0으로 멈춤", fontsize=10, loc="left")
ax.grid(alpha=0.25)
fig.tight_layout(); fig.savefig(OUT + "joint_speed_timing.png", dpi=170); plt.close(fig)
print("uniform peak", np.abs(v_u).max().round(1), "scaled total", dt_s.sum().round(2), "scaled peak", np.abs(v_s).max().round(1))

# motor lag from a real playback log (object held, P 1600 I 0 D 470, profile 30/8)
rows = list(csv.DictReader(open("/home/jy/kotaiho/in_hand_project/contact_sensing/logs/traj_play_20261202_212515.csv")))
rows = [r for r in rows if r["mode"] == "path" and 24.0 <= float(r["t"]) <= 30.6]
t = np.array([float(r["t"]) for r in rows]); t -= t[0]
fig, axs = plt.subplots(1, 2, figsize=(9.6, 3.6))
for ax, mid, title in ((axs[0], "id1", "ID1 (굴리는 손가락 $\\theta_2$, W210)"), (axs[1], "id4", "ID4 (받치는 손가락 $\\theta_1$, W350)")):
    c = np.array([float(r["cmd_" + mid]) for r in rows]); p = np.array([float(r["present_" + mid]) for r in rows])
    ax.plot(t, c, color="#0969da", lw=1.6, label="명령")
    ax.plot(t, p, color="#cf222e", lw=1.6, label="실제 (측정)")
    best = min(range(0, 40), key=lambda k: np.std(p[k:] - c[:len(c) - k]))
    lag = best * np.median(np.diff(t))
    ax.set_title(f"{title}: 약 {lag:.2f} s 늦게 따라옴", fontsize=9.5, loc="left")
    ax.set_xlabel("시간 [s]"); ax.set_ylabel("관절각 [°]"); ax.grid(alpha=0.25); ax.legend(fontsize=8, frameon=False)
fig.suptitle("물체를 쥐고 경로 재생 중 명령과 실제 관절각 (2026-12-02 기록, 프레임 약 90~125)", fontsize=10)
fig.tight_layout(); fig.savefig(OUT + "motor_lag.png", dpi=170); plt.close(fig)
