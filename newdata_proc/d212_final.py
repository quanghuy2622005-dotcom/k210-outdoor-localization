import json, sys
import numpy as np, pandas as pd
from scipy.optimize import brentq
import d212_solve as S
from d212_sync import sync
from common import level_rot
OUT = S.OUT; FC = json.load(open(OUT / 'fcal.json'))
VIDS = ['c2', 'd8', 'd8xd', 't3d6', 't4d6', 't4d6xd']; NIGHT = ['t3d6toi', 't4d6toi', 't4d6xdtoi']


def Rx(d):
    t = np.radians(d); c, s = np.cos(t), np.sin(t); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def el_std(nm, f, off):
    fr, uv, up, t = S.load(nm, f, off, np.eye(3)); e = []
    for i in fr:
        r = np.column_stack([uv[i], np.ones(3)]); L = (level_rot(up[i]) @ r.T).T
        e.append(np.degrees(np.arctan2(L[:, 2], np.hypot(L[:, 0], L[:, 1]))))
    return float(np.mean(np.array(e).std(0)))


CC = OUT / 'cal_cache.json'; cal = json.load(open(CC)) if CC.exists() else {}
for nm in [v for v in VIDS + NIGHT if v not in cal]:
    sy = sync(nm, 1680); off = sy['OFF']
    fs = np.arange(1550, 1861, 15); c = np.array([el_std(nm, f, off) for f in fs]); k = int(np.clip(c.argmin(), 1, len(fs) - 2))
    a, b, _ = np.polyfit(fs[k - 1:k + 2], c[k - 1:k + 2], 2); fi = float(-b / (2 * a)) if a > 0 else float(fs[k])
    cal[nm] = dict(OFF=off, sync_corr=sy['corr'], f_imu=fi, el_std_min=float(c.min()), f_hartley=FC.get(nm, {}).get('f'))
    print(nm, {q: round(v, 3) if isinstance(v, float) else v for q, v in cal[nm].items()}, flush=True)
json.dump(cal, open(CC, 'w'), indent=1)
F = float(np.median([cal[n]['f_imu'] for n in VIDS])); print('f gop (trung vi):', round(F, 1), flush=True)


def solve(nm, f, delta, H_fix=None, method='lm', sub=1):
    key = nm.split('@')[0]; fr, uv, up, t = S.load(nm, f, cal[key]['OFF'], Rx(delta)); fr = fr[::sub]
    PW = np.array([S.world(nm)[k] for k in S.MAIN[key]])
    return (S.p3p(PW, fr, uv, up) if method == 'p3p' else S.run(PW, f, fr, uv, up, H_fix)), t


o3 = lambda d: solve('t3d6', F, d, sub=4)[0][:, 4].mean() - 13.0
DELTA = round(brentq(o3, -4.0, 3.0, xtol=0.02), 2); print('delta (t3d6, H 13 m):', DELTA, flush=True)
res = {}
for nm in VIDS + NIGHT + ['c2@gnss', 'd8xd@gnss', 't4d6xd@gnss']:
    key = nm.split('@')[0]; Ht = S.H_TRUE[key]; r = {}
    o, t = solve(nm, F, DELTA); r['de_xuat'] = S.stats(o, Ht)
    pd.DataFrame(o, columns=['i', 'E', 'N', 'yaw', 'H', 'rms_px']).assign(t=[t[int(i)] for i in o[:, 0]]).to_csv(OUT / ('final_%s.csv' % nm.replace('@', '_at_')), index=False)
    r['chua_hieu_chinh_lech_truc'] = S.stats(solve(nm, F, 0.0, sub=2)[0], Ht)
    r['f_homography_1610'] = S.stats(solve(nm, 1610.0, DELTA, sub=2)[0], Ht)
    if key in NIGHT: r['f_rieng_video_dem'] = S.stats(solve(nm, cal[key]['f_imu'], DELTA)[0], Ht)
    r['IMU_co_dinh_H'] = S.stats(solve(nm, F, DELTA, H_fix=Ht, sub=2)[0], Ht)
    r['P3P_IMU_chon_nghiem'] = S.stats(solve(nm, F, DELTA, method='p3p')[0], Ht)
    res[nm] = dict(H_true=Ht, frames=r['de_xuat']['n'], results=r)
    print(nm, {k: '%.2f|%.2f m H %.2f±%.2f (E%.1f N%.1f)' % (v['median'], v['rmse'], v['H_mean'], v['H_std'], v['mean_E'], v['mean_N']) for k, v in r.items()}, flush=True)
json.dump(dict(F=F, DELTA=DELTA, calib=cal, sets=res), open(OUT / 'final_d212.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
