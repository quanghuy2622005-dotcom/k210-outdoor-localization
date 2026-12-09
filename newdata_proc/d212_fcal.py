import sys, json
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
OUT = Path(__file__).resolve().parent / 'd212'


def rot_err(Hs, f, cx=960, cy=540):
    K = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1.0]]); Ki = np.linalg.inv(K); r = []
    for H in Hs:
        M = Ki @ H @ K; M = M / np.cbrt(np.linalg.det(M)); r.append((M @ M.T - np.eye(3))[np.triu_indices(3)])
    return np.concatenate(r)


def angle(H, f):
    K = np.array([[f, 0, 960], [0, f, 540], [0, 0, 1.0]]); M = np.linalg.inv(K) @ H @ K; M /= np.cbrt(np.linalg.det(M))
    return np.degrees(np.arccos(np.clip((np.trace(M) - 1) / 2, -1, 1)))


def calib(name, step=7, min_deg=4.0):
    J = json.load(open(OUT / name / 'homog.json')); Hr = [np.array(h) if h is not None else None for h in J['H_ref_to_i']]
    idx = [i for i in range(0, len(Hr), step) if Hr[i] is not None]
    pairs = [Hr[j] @ np.linalg.inv(Hr[i]) for a, i in enumerate(idx) for j in idx[a + 1:]]
    pairs = [H for H in pairs if angle(H, 1500) > min_deg]
    rng = np.random.default_rng(0)
    if len(pairs) > 1500: pairs = [pairs[k] for k in rng.choice(len(pairs), 1500, replace=False)]
    fs = np.arange(800, 3001, 20); c = np.array([np.sqrt(np.mean(rot_err(pairs, f) ** 2)) for f in fs]); f0 = fs[c.argmin()]
    r1 = least_squares(lambda p: rot_err(pairs, p[0]), [f0], loss='soft_l1', f_scale=0.01)
    r3 = least_squares(lambda p: rot_err(pairs, *p), [r1.x[0], 960, 540], loss='soft_l1', f_scale=0.01)

    bs = []
    for _ in range(20):
        sel = [pairs[k] for k in rng.choice(len(pairs), len(pairs))]
        bs.append(least_squares(lambda p: rot_err(sel, p[0]), r1.x, loss='soft_l1', f_scale=0.01).x[0])
    ang = [angle(H, r1.x[0]) for H in pairs]
    return dict(n_pairs=len(pairs), rot_deg_median=float(np.median(ang)), rot_deg_max=float(np.max(ang)), f=float(r1.x[0]), f_boot_std=float(np.std(bs)),
                f_cxcy=r3.x.round(1).tolist(), grid=dict(f=fs[::5].tolist(), c=c[::5].round(5).tolist()))


if __name__ == '__main__':
    res = json.load(open(OUT / 'fcal.json')) if (OUT / 'fcal.json').exists() else {}
    for nm in sys.argv[1:]:
        res[nm] = calib(nm); print(nm, {k: v for k, v in res[nm].items() if k != 'grid'}, flush=True)
    json.dump(res, open(OUT / 'fcal.json', 'w'), indent=1)
