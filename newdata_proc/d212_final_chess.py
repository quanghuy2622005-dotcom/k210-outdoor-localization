import json
import numpy as np, cv2
from scipy.optimize import brentq
import d212_solve as S
OUT = S.OUT; cal = json.load(open(OUT / 'cal_cache.json'))
CB = json.load(open(OUT / 'calib_ban_co.json'))['k1k2']; K = np.array(CB['K']); D = np.array(CB['D']); F = K[0, 0]
VIDS = ['c2', 'd8', 'd8xd', 't3d6', 't4d6', 't4d6xd']


def Rx(d):
    t = np.radians(d); c, s = np.cos(t), np.sin(t); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def solve(nm, delta, H_fix=None, method='lm', sub=1, kd=True, f=None):
    S.KD = (K, D) if kd else None
    key = nm.split('@')[0]; fr, uv, up, t = S.load(nm, f or F, cal[key]['OFF'], Rx(delta)); fr = fr[::sub]
    PW = np.array([S.world(nm)[k] for k in S.MAIN[key]])
    return S.p3p(PW, fr, uv, up) if method == 'p3p' else S.run(PW, F, fr, uv, up, H_fix)


DELTA = round(brentq(lambda d: solve('t3d6', d, sub=4)[:, 4].mean() - 13.0, -4.0, 3.0, xtol=0.02), 2)
print('ban co: fx %.1f cx %.1f cy %.1f D %s | delta (t3d6) %.2f' % (F, K[0, 2], K[1, 2], D.round(3), DELTA), flush=True)
res = {}
for nm in VIDS:
    key = nm.split('@')[0]; Ht = S.H_TRUE[key]; r = {}
    r['de_xuat'] = S.stats(solve(nm, DELTA), Ht)
    r['chua_hieu_chinh_lech_truc'] = S.stats(solve(nm, 0.0, sub=2), Ht)
    r['IMU_co_dinh_H'] = S.stats(solve(nm, DELTA, H_fix=Ht, sub=2), Ht)
    r['P3P_IMU_chon_nghiem'] = S.stats(solve(nm, DELTA, method='p3p'), Ht)
    res[nm] = dict(H_true=Ht, results=r)
    print('%-10s' % nm, {k: '%.2f m H %.2f (dH %+.2f)' % (v['median'], v['H_mean'], v['dH']) for k, v in r.items()}, flush=True)
json.dump(dict(K=K.tolist(), D=D.tolist(), DELTA=DELTA, sets=res), open(OUT / 'final_d212_banco.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
