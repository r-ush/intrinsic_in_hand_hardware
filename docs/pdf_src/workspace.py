"""Where can the centre of a D-mm cylinder be, held by both fingers (planner outline, joint limits, friction cone)?"""
import json, math, sys, time
import numpy as np
G = json.load(open("geom.json"))
TRAJ = json.load(open("/home/jy/kotaiho/in_hand_project/traj_tip_R15 .json"))
P = TRAJ["params"]
D = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
R, delta, mu = D / 2, min(P["Fc"] / P["kc"], 0.6 * D / 2), P["mu"]
d, l1 = P["d"], P["l1"]
TH1, TH2 = (-90, 90), (0, 120)          # real motor range (ID2/ID4: +-90) and planner th2 range
STEP = 2.0                               # deg
CELL, X0, X1, Y0, Y1 = 1.0, -120, 120, -30, 235
NB = 36                                   # normal-direction bins (10 deg)
nx, ny = int((X1 - X0) / CELL), int((Y1 - Y0) / CELL)

def poly_info(o):
    pts = np.array(o["pts"], float)
    area = 0.5 * np.sum(pts[:, 0] * np.roll(pts[:, 1], -1) - np.roll(pts[:, 0], -1) * pts[:, 1])
    if area < 0: pts = pts[::-1]          # make CCW
    return pts, float(o["round"])
LINKS = {1: [poly_info(o) for o in G["link1"]], 2: [poly_info(o) for o in G["link2"]]}

def offset_samples(pts, r, ds=1.5, dang=math.radians(12)):
    """Points at distance r outside a CCW polygon, with the outward normal (edges + arcs at convex corners)."""
    a, b = pts, np.roll(pts, -1, axis=0)
    e = b - a; L = np.linalg.norm(e, axis=1); keep = L > 1e-9
    a, b, e, L = a[keep], b[keep], e[keep], L[keep]
    u = e / L[:, None]; nout = np.c_[u[:, 1], -u[:, 0]]
    P_, N_ = [], []
    for i in range(len(a)):
        k = max(1, int(L[i] / ds))
        t = (np.arange(k) + 0.5) / k
        P_.append(a[i] + t[:, None] * e[i] + r * nout[i]); N_.append(np.repeat(nout[i][None], k, 0))
        j = (i + 1) % len(a)                 # corner at b[i] between edge i and edge j
        if u[i, 0] * u[j, 1] - u[i, 1] * u[j, 0] > 1e-9:  # convex (left turn for CCW)
            a0, a1 = math.atan2(nout[i, 1], nout[i, 0]), math.atan2(nout[j, 1], nout[j, 0])
            if a1 < a0: a1 += 2 * math.pi
            m = int((a1 - a0) / dang)
            if m >= 1:
                ang = a0 + (np.arange(m) + 1) / (m + 1) * (a1 - a0)
                nn = np.c_[np.cos(ang), np.sin(ang)]
                P_.append(b[i] + r * nn); N_.append(nn)
    return np.vstack(P_), np.vstack(N_)

def signed_dist(q, pts):
    """Signed distance (negative inside) of points q (N,2) to polygon pts (M,2)."""
    a, b = pts, np.roll(pts, -1, axis=0)
    ab = b - a; ab2 = np.maximum((ab ** 2).sum(1), 1e-12)
    w = q[:, None, :] - a[None]
    t = np.clip((w * ab[None]).sum(2) / ab2[None], 0, 1)
    dd = np.sqrt(((w - t[..., None] * ab[None]) ** 2).sum(2)).min(1)
    yi, yj = a[:, 1][None], b[:, 1][None]
    cross = ((yi > q[:, 1:2]) != (yj > q[:, 1:2])) & (q[:, 0:1] < (b[:, 0] - a[:, 0])[None] * (q[:, 1:2] - yi) / np.where(yj - yi == 0, 1e-12, yj - yi) + a[:, 0][None])
    inside = cross.sum(1) % 2 == 1
    return np.where(inside, -dd, dd)

# body-frame offset samples per polygon (frame-independent: generate once, then move with the link)
r_eff = lambda rnd: R - delta + rnd
SAMP = {lk: [offset_samples(pts, r_eff(rnd)) for pts, rnd in LINKS[lk]] for lk in (1, 2)}

def frames(side, t1, t2):
    s = 1 if side == 0 else -1
    T1, T2 = math.radians(t1), math.radians(t1 + t2)
    e1, e2 = np.array([s * math.sin(T1), math.cos(T1)]), np.array([s * math.sin(T2), math.cos(T2)])
    n1, n2 = np.array([s * math.cos(T1), -math.sin(T1)]), np.array([s * math.cos(T2), -math.sin(T2)])
    a1 = np.array([-d / 2 if side == 0 else d / 2, 0.0]); a2 = a1 + l1 * e1
    return {1: (a1, e1, n1), 2: (a2, e2, n2)}

def reach(side):
    grid = np.zeros((ny, nx, NB), bool)
    for t1 in np.arange(TH1[0], TH1[1] + 1e-9, STEP):
        for t2 in np.arange(TH2[0], TH2[1] + 1e-9, STEP):
            F = frames(side, t1, t2)
            allp, alln, allb = [], [], []
            for lk in (1, 2):
                o, e, n = F[lk]; M = np.c_[e, n]          # body (x, y) -> world: o + x e + y n
                for (sp, sn) in SAMP[lk]:
                    allp.append(o + sp @ M.T); alln.append(sn @ M.T); allb.append(sn)
            p, nrm, bn = np.vstack(allp), np.vstack(alln), np.vstack(allb)
            ok = bn[:, 1] > -0.2   # palm side and fingertip only (no grasp with the back of the finger)
            for lk in (1, 2):                              # not inside any (dilated) part of this finger
                o, e, n = F[lk]
                q = np.c_[(p - o) @ e, (p - o) @ n]
                for pts, rnd in LINKS[lk]:
                    ok &= signed_dist(q, pts) - rnd >= R - delta - 0.05
            p, nrm = p[ok], nrm[ok]
            ix = ((p[:, 0] - X0) / CELL).astype(int); iy = ((p[:, 1] - Y0) / CELL).astype(int)
            b = ((np.arctan2(nrm[:, 1], nrm[:, 0]) + math.pi) / (2 * math.pi) * NB).astype(int) % NB
            m = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
            grid[iy[m], ix[m], b[m]] = True
    return grid

t0 = time.time()
GL, GR = reach(0), reach(1)
print(f"reach done {time.time() - t0:.0f} s")
# friction-cone pairs of normal bins: k = cR - cL = (R - delta)(nL - nR)
ang = (np.arange(NB) + 0.5) / NB * 2 * math.pi - math.pi
U = np.c_[np.cos(ang), np.sin(ang)]
lim = math.atan(mu) + math.radians(5)  # + half a bin
pair = np.zeros((NB, NB), bool)
for i in range(NB):
    for j in range(NB):
        k = U[i] - U[j]; L = np.linalg.norm(k)
        if L < 1e-6: continue
        k /= L
        pair[i, j] = math.acos(np.clip(k @ U[i], -1, 1)) <= lim and math.acos(np.clip(-k @ U[j], -1, 1)) <= lim
both = ((GL.reshape(-1, NB).astype(float) @ pair.astype(float)) > 0) & GR.reshape(-1, NB)
feas = both.any(1).reshape(ny, nx)
# object must clear the base by R (planner: obstacle penalty below 1 mm)
xs = X0 + (np.arange(nx) + 0.5) * CELL; ys = Y0 + (np.arange(ny) + 0.5) * CELL
XX, YY = np.meshgrid(xs, ys); Q = np.c_[XX.ravel(), YY.ravel()]
clear = np.ones(len(Q), bool)
for o in G["base"]:
    pts = np.array(o["pts"], float)
    area = 0.5 * np.sum(pts[:, 0] * np.roll(pts[:, 1], -1) - np.roll(pts[:, 0], -1) * pts[:, 1])
    clear &= signed_dist(Q, pts if area > 0 else pts[::-1]) >= R
clear = clear.reshape(ny, nx)
feas &= clear
from scipy.ndimage import binary_closing, binary_fill_holes
feas = binary_fill_holes(binary_closing(feas, iterations=3)) & clear
np.savez_compressed(f"workspace_D{D:g}.npz", feas=feas, left=GL.any(2) & clear, right=GR.any(2) & clear, xs=xs, ys=ys, R=R, delta=delta, mu=mu)
# check the planner path
O = np.array([f["obj"] for f in TRAJ["frames"]])
from scipy.ndimage import binary_dilation
fd = binary_dilation(feas, iterations=2)
ix = ((O[:, 0] - X0) / CELL).astype(int); iy = ((O[:, 1] - Y0) / CELL).astype(int)
inside = fd[iy, ix]
print(f"D {D}: feasible cells {feas.sum()} ({feas.sum() * CELL**2 / 100:.0f} cm^2); planner path inside {inside.mean() * 100:.0f}% "
      f"({(~inside).sum()} of {len(O)} frames outside)")
yy, xx = np.nonzero(feas)
print("x range", xs[xx].min(), xs[xx].max(), "y range", ys[yy].min(), ys[yy].max())
