import sys, json
from pathlib import Path
import numpy as np, pandas as pd
HERE = Path(__file__).resolve().parent; OUT = HERE / 'd212'
sys.path.insert(0, str(HERE))
from common import run_filter, level_rot
from d212_track import REFS, MAIN

W, H = 1920, 1080


def load(name):
    tr = json.load(open(OUT / name / 'tracks.json')); t = np.load(OUT / name / 'motion.npz')['t']
    keys = list(REFS[name][1])
    fr = [i for i in sorted(int(k) for k in tr) if all(tr[str(i)][k][0] == 'OK' for k in MAIN[name])]
    uv = {k: np.array([[tr[str(i)][k][1], tr[str(i)][k][2]] if tr[str(i)][k][0] == 'OK' else [np.nan, np.nan] for i in fr]) for k in keys}
    acc = pd.read_csv(OUT / name / 'Accelerometer.csv').values; gyr = pd.read_csv(OUT / name / 'Gyroscope.csv').values
    ta = acc[:, 0]; g = np.column_stack([np.interp(ta, gyr[:, 0], gyr[:, c]) for c in (1, 2, 3)])
    return np.array(fr), t[fr], uv, ta, acc[:, 1:], g


def rays(uv, f):
    r = np.column_stack([(uv[:, 0] - W / 2) / f, (uv[:, 1] - H / 2) / f, np.ones(len(uv))]); return r / np.linalg.norm(r, axis=1, keepdims=True)


def f_cost(uv, f):
    ks = list(uv); c = []
    for a in range(len(ks)):
        for b in range(a + 1, len(ks)):
            ra, rb = rays(uv[ks[a]], f), rays(uv[ks[b]], f); ok = ~np.isnan(ra[:, 0]) & ~np.isnan(rb[:, 0])
            th = np.degrees(np.arccos(np.clip((ra[ok] * rb[ok]).sum(1), -1, 1)))
            c.append(np.std(th) / np.mean(th))
    return float(np.sqrt(np.mean(np.square(c))))


def cam_up(U, ta, t):
    u = np.column_stack([np.interp(t, ta, U[:, c]) for c in range(3)]); u = np.column_stack([-u[:, 1], -u[:, 0], -u[:, 2]])
    return u / np.linalg.norm(u, axis=1, keepdims=True)


def imu_cost(tv, uv, f, U, ta, head, off):
    up = cam_up(U, ta, tv + off); hd = np.interp(tv + off, ta, head); el, az = [], []
    for k in MAIN_K:
        r = rays(uv[k], f); L = np.array([level_rot(u) @ v for u, v in zip(up, r)])
        el.append(np.degrees(np.arcsin(L[:, 2]))); az.append(np.degrees(np.arctan2(L[:, 1], L[:, 0])))
    e_el = np.sqrt(np.mean([np.var(e) for e in el]))

    best = None
    for s in (1, -1):
        A = np.column_stack([tv - tv.mean(), np.ones(len(tv))]); rs = []
        for a in az:
            y = np.unwrap(np.radians(a + s * np.degrees(hd))); rs.append(y - A @ np.linalg.lstsq(A, y, rcond=None)[0])
        v = float(np.degrees(np.sqrt(np.mean(np.square(rs)))))
        if best is None or v < best[0]: best = (v, s)
    return e_el, best[0], best[1]


out = {}
for name in (sys.argv[1:] or list(REFS)):
    fr, tv, uv, ta, acc, g = load(name); MAIN_K = MAIN[name]
    uvm = {k: uv[k] for k in uv}
    fs = np.arange(900, 2601, 10); cf = np.array([f_cost(uvm, f) for f in fs]); fb = float(fs[cf.argmin()])

    cf3 = np.array([f_cost({k: uv[k] for k in MAIN_K}, f) for f in fs]); fb3 = float(fs[cf3.argmin()])
    bias = np.median(g, axis=0); U = run_filter(ta, acc, g, bias)
    wz = np.einsum('ij,ij->i', g - bias, U); head = np.concatenate([[0], np.cumsum(0.5 * (wz[1:] + wz[:-1]) * np.diff(ta))])
    offs = np.arange(-3.0, 1.01, 0.02); C = np.array([imu_cost(tv, uv, fb, U, ta, head, o) for o in offs])
    oe, oa = float(offs[C[:, 0].argmin()]), float(offs[C[:, 1].argmin()])
    sync = json.load(open(OUT / name / 'sync.json'))
    pan = [float(np.ptp(uv[k][:, 0])) for k in MAIN_K]
    out[name] = dict(n=len(fr), f_all=fb, f_main3=fb3, fcost_min=float(cf.min()), fcost_at_1500=float(cf[np.abs(fs - 1500).argmin()]),
                     OFF_elev=oe, OFF_azim=oa, el_std_min=float(C[:, 0].min()), az_rms_min=float(C[:, 1].min()), sign=int(C[C[:, 1].argmin(), 2]),
                     OFF_xcorr=sync['OFF'], u_range_px=pan, f_curve=dict(f=fs[::5].tolist(), c=cf[::5].round(5).tolist()),
                     off_curve=dict(o=offs[::5].round(2).tolist(), el=C[::5, 0].round(3).tolist(), az=C[::5, 1].round(3).tolist()))
    print(name, {k: v for k, v in out[name].items() if 'curve' not in k}, flush=True)
json.dump(out, open(OUT / 'calib_self.json', 'w'), indent=1)
