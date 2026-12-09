import sys, json, importlib.util
from pathlib import Path
import numpy as np, pandas as pd, cv2
HERE = Path(__file__).resolve().parent; OUT = HERE / 'd212'
sys.path.insert(0, str(HERE))
from common import run_filter, Rz, level_rot
from d212_track import MAIN
from d212_world import world, H_TRUE
from d212_sync import sync, handeye
spec = importlib.util.spec_from_file_location('s3', HERE / '03_solve.py'); s3 = importlib.util.module_from_spec(spec); spec.loader.exec_module(s3)
W, H = 1920, 1080; MARG = 20
KD = None


def load(name, f, off, X):
    key = name.split('@')[0]
    J = json.load(open(OUT / key / 'homog.json')); t = np.load(OUT / key / 'motion.npz')['t']
    acc = pd.read_csv(OUT / key / 'Accelerometer.csv').values; gyr = pd.read_csv(OUT / key / 'Gyroscope.csv').values
    ta = acc[:, 0]; g = np.column_stack([np.interp(ta, gyr[:, 0], gyr[:, c]) for c in (1, 2, 3)])
    U = run_filter(ta, acc[:, 1:], g, np.median(g, axis=0))
    key = name.split('@')[0]; ks = MAIN[key]; fr, uv, up = [], {}, {}

    tb = ta[np.linalg.norm(g - np.median(g, axis=0), axis=1) > 0.6]
    for i, r in enumerate(J['tracks'].values()):
        if r is None or J['inliers'][i] < 40: continue
        p = np.array([r[k] for k in ks])
        if np.all((p[:, 0] > MARG) & (p[:, 0] < W - MARG) & (p[:, 1] > MARG) & (p[:, 1] < H - MARG)):
            ti = t[i] + off
            if ti < ta[0] or ti > ta[-1]: continue
            if len(tb) and np.any((tb > ti - 2.5) & (tb < ti + 0.5)): continue
            u = np.array([np.interp(ti, ta, U[:, c]) for c in range(3)]); u = np.array([-u[1], -u[0], -u[2]])
            u = X @ (u / np.linalg.norm(u))
            fr.append(i); up[i] = u / np.linalg.norm(u)
            uv[i] = cv2.undistortPoints(p.reshape(-1, 1, 2), KD[0], KD[1]).reshape(-1, 2) if KD is not None else (p - [960, 540]) / f

    return fr, uv, up, t


def run(PW, F, fr, uv, up, H_fix=None):
    prev = None; out = []
    for i in fr:
        p, r = s3.solve_frame(PW, uv[i], up[i], F, prev, H_fix); prev = p; out.append([i, *p, r])
    return np.array(out)


def p3p(PW, fr, uv, up):
    out = []
    for i in fr:
        c = s3.p3p_imu(PW, uv[i], up[i])
        if c is not None: out.append([i, c[0], c[1], np.nan, c[2], np.nan])
    return np.array(out)


def stats(o, Ht):
    o = np.asarray(o)
    if o.ndim != 2 or len(o) == 0: return dict(n=0, median=float('nan'), rmse=float('nan'), p90=float('nan'), mean_E=float('nan'), mean_N=float('nan'), spread=float('nan'), H_mean=float('nan'), H_std=float('nan'), dH=float('nan'))
    e = np.hypot(o[:, 1], o[:, 2]); Hs = o[:, 4]
    return dict(n=len(o), median=float(np.median(e)), rmse=float(np.sqrt(np.mean(e ** 2))), p90=float(np.percentile(e, 90)),
                mean_E=float(o[:, 1].mean()), mean_N=float(o[:, 2].mean()), spread=float(np.sqrt(o[:, 1].var() + o[:, 2].var())),
                H_mean=float(np.nanmean(Hs)), H_std=float(np.nanstd(Hs)), dH=float(np.nanmean(Hs) - Ht))


if __name__ == '__main__':
    FC = json.load(open(OUT / 'fcal.json')); res = {}
    names = sys.argv[1:] or ['c2', 'd8', 'd8xd', 't3d6', 't4d6', 't4d6xd', 't4d6xd@t46']
    for nm in names:
        key = nm.split('@')[0]; f = FC[key]['f']; sy = sync(key, f); off = sy['OFF']; X, xang, _ = handeye(key, f, off)
        fr, uv, up, t = load(nm, f, off, X); Wd = world(nm); PW = np.array([Wd[k] for k in MAIN[key]]); Ht = H_TRUE[key]
        r = {}
        o = run(PW, f, fr, uv, up); r['de_xuat'] = stats(o, Ht)
        pd.DataFrame(o, columns=['i', 'E', 'N', 'yaw', 'H', 'rms_px']).assign(t=[t[int(i)] for i in o[:, 0]]).to_csv(OUT / ('solve_%s.csv' % nm.replace('@', '_at_')), index=False)
        r['khong_hieu_chinh_lech_truc'] = stats(run(PW, f, fr, uv, {i: (X.T @ up[i]) for i in fr}), Ht)
        r['IMU_co_dinh_H'] = stats(run(PW, f, fr, uv, up, H_fix=Ht), Ht)
        r['P3P_IMU_chon_nghiem'] = stats(p3p(PW, fr, uv, up), Ht)
        res[nm] = dict(f=f, OFF=off, sync_corr=sy['corr'], X_rotvec_deg=xang.round(3).tolist(), frames=len(fr), H_true=Ht, results=r)
        print(nm, 'f %.0f OFF %.3f X %s n %d' % (f, off, xang.round(2), len(fr)), {k: '%.2f/%.2f m H %.2f±%.2f' % (v['median'], v['rmse'], v['H_mean'], v['H_std']) for k, v in r.items()}, flush=True)
    old = json.load(open(OUT / 'solve_results.json', encoding='utf-8')) if (OUT / 'solve_results.json').exists() else {}
    old.update(res); json.dump(old, open(OUT / 'solve_results.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
