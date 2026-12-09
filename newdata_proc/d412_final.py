import sys, json
sys.argv = sys.argv[:1]
import numpy as np
from scipy.optimize import brentq
import d412_cfg as C
import d212_solve as S, d212_sync as SY, d212_fcal as FC, d212_snellius as SN
from common import level_rot
CB = json.load(open(S.OUT / 'calib_ban_co.json'))['k1k2']; K0 = np.array(CB['K']); D0 = np.array(CB['D']); F0 = K0[0, 0]
DELTA_OLD = json.load(open(S.OUT / 'final_d212_banco.json'))['DELTA']
for m in (S, SY, FC): m.OUT = C.OUT
KEYS = list(C.VIDS)


def Rx(d):
    t = np.radians(d); c, s = np.cos(t), np.sin(t); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def KD(f):
    return np.array([[f, 0, 960 + (K0[0, 2] - 960) * f / F0], [0, f, 540 + (K0[1, 2] - 540) * f / F0], [0, 0, 1.0]]), D0


def el_std(nm, f, off):
    S.KD = KD(f); fr, uv, up, t = S.load(nm, f, off, np.eye(3)); e = []
    for i in fr:
        r = np.column_stack([uv[i], np.ones(3)]); L = (level_rot(up[i]) @ r.T).T
        e.append(np.degrees(np.arctan2(L[:, 2], np.hypot(L[:, 0], L[:, 1]))))
    return float(np.mean(np.array(e).std(0)))


def solve(nm, f, off, delta, H_fix=None, method='lm', sub=1):
    S.KD = KD(f); fr, uv, up, t = S.load(nm, f, off, Rx(delta)); fr = fr[::sub]; PW = np.array([S.world(nm)[k] for k in S.MAIN[nm]])
    if method == 'p3p': return S.p3p(PW, fr, uv, up)
    if method == 'sp':
        o = []
        for i in fr:
            s = SN.solve_frame(PW, uv[i], up[i])
            if s is not None: o.append([i, s[0][0], s[0][1], np.nan, s[0][2], np.nan])
        return np.array(o)
    return S.run(PW, f, fr, uv, up, H_fix)


if __name__ == '__main__':
    cal = {}
    for nm in KEYS:
        hc = FC.calib(nm); sy = SY.sync(nm, hc['f']); off = sy['OFF']
        fs = np.arange(1100, 1701, 15); c = np.array([el_std(nm, f, off) for f in fs]); k = int(np.clip(c.argmin(), 1, len(fs) - 2))
        a, b, _ = np.polyfit(fs[k - 1:k + 2], c[k - 1:k + 2], 2); fi = float(-b / (2 * a)) if a > 0 else float(fs[k])
        cal[nm] = dict(OFF=off, sync_corr=sy['corr'], f_imu=fi, el_std_min=float(c.min()), f_hartley=hc['f'], f_hartley_boot_std=hc['f_boot_std'],
                       f_hartley_cxcy=hc['f_cxcy'], n=len(S.load(nm, fi, off, np.eye(3))[0]))
        print(C.NAME[nm], {q: (round(v, 3) if isinstance(v, float) else v) for q, v in cal[nm].items()}, flush=True)
    F = float(np.median([cal[n]['f_imu'] for n in KEYS])); print('f gop (trung vi, pt 5): %.1f | Hartley trung vi %.1f' % (F, np.median([cal[n]['f_hartley'] for n in KEYS])), flush=True)
    o3 = lambda d: solve('t3d6', F, cal['t3d6']['OFF'], d, sub=4)[:, 4].mean() - 13.0
    D_NEW = round(brentq(o3, -4.0, 3.0, xtol=0.02), 2); print('delta: Data2_12 %+.2f | hieu chuan lai tren D6T3-C %+.2f' % (DELTA_OLD, D_NEW), flush=True)
    res = {}
    for nm in KEYS:
        Ht = S.H_TRUE[nm]; off = cal[nm]['OFF']; r = {}
        r['de_xuat'] = S.stats(solve(nm, F, off, DELTA_OLD), Ht)
        r['de_xuat_delta_moi'] = S.stats(solve(nm, F, off, D_NEW), Ht)
        r['delta_0'] = S.stats(solve(nm, F, off, 0.0), Ht)
        r['H_biet'] = S.stats(solve(nm, F, off, DELTA_OLD, H_fix=Ht, sub=2), Ht)
        r['SP'] = S.stats(solve(nm, F, off, DELTA_OLD, method='sp'), Ht)
        r['P3P'] = S.stats(solve(nm, F, off, DELTA_OLD, method='p3p'), Ht)
        res[nm] = r
        print('%-7s n %d | DX %.2f (H %.2f, dH %+.2f, N %+.2f) | DX d_moi %.2f (dH %+.2f) | d=0 %.2f | H biet %.2f | S-P %.2f | P3P %.2f'
              % (C.NAME[nm], r['de_xuat']['n'], r['de_xuat']['median'], r['de_xuat']['H_mean'], r['de_xuat']['dH'], r['de_xuat']['mean_N'],
                 r['de_xuat_delta_moi']['median'], r['de_xuat_delta_moi']['dH'], r['delta_0']['median'], r['H_biet']['median'], r['SP']['median'], r['P3P']['median']), flush=True)
    json.dump(dict(F=F, DELTA_old=DELTA_OLD, DELTA_new=D_NEW, K=KD(F)[0].tolist(), D=D0.tolist(), calib=cal, sets=res),
              open(C.OUT / 'final_d412.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
