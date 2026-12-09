import sys, json
from pathlib import Path
import numpy as np, pandas as pd, cv2
OUT = Path(__file__).resolve().parent / 'd212'
MD = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1.0]])


def img_rate(name, f):
    J = json.load(open(OUT / name / 'homog.json')); t = np.load(OUT / name / 'motion.npz')['t']
    K = np.array([[f, 0, 960], [0, f, 540], [0, 0, 1.0]]); Ki = np.linalg.inv(K); w = np.full((len(t), 3), np.nan)
    for i, H in enumerate(J['H_prev_to_i']):
        if H is None or i == 0: continue
        M = Ki @ np.array(H) @ K; dt_ = np.linalg.det(M)
        if not np.isfinite(dt_) or dt_ <= 1e-9: continue
        M /= np.cbrt(dt_)
        if not np.all(np.isfinite(M)): continue
        U, _, Vt = np.linalg.svd(M); R = U @ Vt
        dt = t[i] - t[i - 1]
        if dt > 1e-3: w[i] = cv2.Rodrigues(R)[0].ravel() / dt
    tm = np.r_[t[0], 0.5 * (t[1:] + t[:-1])]
    return tm, w


def sync(name, f, offs=np.arange(-3, 1.5, 0.002)):
    tm, w = img_rate(name, f)
    g = pd.read_csv(OUT / name / 'Gyroscope.csv').values; tg = g[:, 0]; gc = (MD @ (g[:, 1:] - np.median(g[:, 1:], 0)).T).T

    big = np.convolve(np.linalg.norm(gc, axis=1) > 1.0, np.ones(800), 'same') > 0
    tb = tg[big]; near = np.array([np.any(np.abs(tb - (x - 1.0)) < 1.0) for x in tm]) if len(tb) else np.zeros(len(tm), bool)
    ok = ~np.isnan(w[:, 0]) & (np.linalg.norm(w, axis=1) < 1.0) & ~near

    k = 14; gs = np.column_stack([np.convolve(gc[:, c], np.ones(k) / k, 'same') for c in range(3)])
    best = None
    for sgn in (1, -1):
        c = []
        for o in offs:
            gi = np.column_stack([np.interp(tm[ok] + o, tg, gs[:, q]) for q in range(3)])
            c.append(np.sum(w[ok] * sgn * gi) / np.sqrt(np.sum(w[ok] ** 2) * np.sum(gi ** 2)))
        c = np.array(c)
        if best is None or c.max() > best[1]: best = (float(offs[c.argmax()]), float(c.max()), sgn, c)
    o, cmax, sgn, c = best
    gi = np.column_stack([np.interp(tm[ok] + o, tg, gs[:, q]) for q in range(3)]) * sgn
    amp = [float(np.sum(w[ok][:, q] * gi[:, q]) / np.sum(gi[:, q] ** 2)) for q in range(3)]
    res_deg = float(np.degrees(np.sqrt(np.mean(np.sum((w[ok] - gi) ** 2, 1)))))
    return dict(OFF=o, corr=cmax, sign=sgn, amp_xyz=amp, resid_dps=res_deg, n=int(ok.sum()))


if __name__ == '__main__':
    fc = json.load(open(OUT / 'fcal.json')); res = json.load(open(OUT / 'sync3.json')) if (OUT / 'sync3.json').exists() else {}
    for nm in sys.argv[1:]:
        res[nm] = sync(nm, fc[nm]['f']); print(nm, res[nm], flush=True)
    json.dump(res, open(OUT / 'sync3.json', 'w'), indent=1)


def handeye(name, f, off):
    tm, w = img_rate(name, f)
    g = pd.read_csv(OUT / name / 'Gyroscope.csv').values; tg = g[:, 0]; gc = (MD @ (g[:, 1:] - np.median(g[:, 1:], 0)).T).T
    big = np.convolve(np.linalg.norm(gc, axis=1) > 1.0, np.ones(800), 'same') > 0; tb = tg[big]
    near = np.array([np.any(np.abs(tb - (x + off)) < 1.0) for x in tm]) if len(tb) else np.zeros(len(tm), bool)
    ok = ~np.isnan(w[:, 0]) & (np.linalg.norm(w, axis=1) < 1.0) & ~near
    k = 14; gs = np.column_stack([np.convolve(gc[:, c], np.ones(k) / k, 'same') for c in range(3)])
    A = -np.column_stack([np.interp(tm[ok] + off, tg, gs[:, q]) for q in range(3)]); B = w[ok]
    sel = np.linalg.norm(A, axis=1) > 0.03
    for _ in range(3):
        U_, _, Vt = np.linalg.svd(B[sel].T @ A[sel]); dd = np.sign(np.linalg.det(U_ @ Vt)); X = U_ @ np.diag([1, 1, dd]) @ Vt
        r = np.linalg.norm(B - A @ X.T, axis=1); sel = sel & (r < 3 * np.median(r[sel]))
    ang = np.degrees(cv2.Rodrigues(X)[0].ravel())
    return X, ang, int(sel.sum())
