import sys, json
sys.argv = sys.argv[:1]
import numpy as np
from scipy.optimize import least_squares
import d212_solve as S
from common import Rz, level_rot
FIN = json.load(open(S.OUT / 'final_d212_banco.json')); cal = json.load(open(S.OUT / 'cal_cache.json'))
K = np.array(FIN['K']); D = np.array(FIN['D']); S.KD = (K, D); F = K[0, 0]
t_ = np.radians(FIN['DELTA']); X = np.array([[1, 0, 0], [0, np.cos(t_), -np.sin(t_)], [0, np.sin(t_), np.cos(t_)]])


def solve_from(PW, uvn, upc, xy0, H0=15.0):
    R0 = level_rot(upc)
    def res(p, H):
        d = (PW - np.array([p[0], p[1], H])) @ (Rz(p[2]) @ R0); return (F * d[:, :2] / d[:, 2:3] - F * uvn).ravel()
    best = None
    for y in np.linspace(-np.pi, np.pi, 12, endpoint=False):
        r = least_squares(lambda p: res(p, H0), np.array([xy0[0], xy0[1], y]), method='lm')
        d = (PW - np.array([r.x[0], r.x[1], H0])) @ (Rz(r.x[2]) @ R0)
        if np.all(d[:, 2] > 0) and (best is None or r.cost < best.cost): best = r
    r = least_squares(lambda p: res(p[:3], p[3]), [*best.x, H0], method='lm')
    return r.x, np.sqrt(np.mean(r.fun ** 2))


if __name__ == '__main__':
    out = {}
    for nm in ('c2', 't3d6', 't4d6', 't4d6xd', 'd8', 'd8xd'):
        fr, uv, up, t = S.load(nm, F, cal[nm]['OFF'], X); PW = np.array([S.world(nm)[k] for k in S.MAIN[nm]])
        sel = fr[::max(1, len(fr) // 40)][:40]; dmax = []; same = 0; tot = 0
        for i in sel:
            ref, _ = solve_from(PW, uv[i], up[i], (0.0, 0.0))
            for a in np.linspace(0, 2 * np.pi, 8, endpoint=False):
                p, _ = solve_from(PW, uv[i], up[i], (30 * np.cos(a), 30 * np.sin(a)))
                dd = float(np.hypot(*(p[:2] - ref[:2]))); dmax.append(dd); tot += 1; same += dd < 0.01
        out[nm] = dict(frames=len(sel), runs=tot, same_frac=same / tot, max_diff_m=max(dmax), median_diff_m=float(np.median(dmax)))
        print(nm, out[nm], flush=True)
    json.dump(out, open(S.OUT / 'audit_init.json', 'w'), indent=1)
