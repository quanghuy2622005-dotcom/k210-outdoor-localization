import sys, json
sys.argv = sys.argv[:1]
import numpy as np
from scipy.stats import binomtest
import d212_solve as S
import d212_snellius as SN
import d212_improve as I
from d212_snellius import K, D, F, DELTA, cal, DAY, OUT
import d212_world as W
from common import enu

B = 2000


def paired_boot(a, b, t, blk_s=2.0, seed=1):
    rng = np.random.default_rng(seed); n = len(a); fps = 1 / np.median(np.diff(t)); L = max(1, int(round(blk_s * fps)))
    nb = int(np.ceil(n / L)); d = []
    for _ in range(B):
        st = rng.integers(0, n - L + 1, nb); idx = np.concatenate([np.arange(s, s + L) for s in st])[:n]
        d.append(np.median(a[idx]) - np.median(b[idx]))
    return [float(np.percentile(d, 2.5)), float(np.percentile(d, 97.5))]


def ecef(lat, lon, h=0.0):
    a, f = 6378137.0, 1 / 298.257223563; e2 = f * (2 - f); p, l = np.radians(lat), np.radians(lon)
    N = a / np.sqrt(1 - e2 * np.sin(p) ** 2)
    return np.array([(N + h) * np.cos(p) * np.cos(l), (N + h) * np.cos(p) * np.sin(l), (N * (1 - e2) + h) * np.sin(p)])


def enu_exact(lat, lon, lat0, lon0):
    p, l = np.radians(lat0), np.radians(lon0)
    Q = np.array([[-np.sin(l), np.cos(l), 0], [-np.sin(p) * np.cos(l), -np.sin(p) * np.sin(l), np.cos(p)],
                  [np.cos(p) * np.cos(l), np.cos(p) * np.sin(l), np.sin(p)]])
    return Q @ (ecef(lat, lon) - ecef(lat0, lon0))


if __name__ == '__main__':
    S.KD = (K, D); tr = np.radians(DELTA)
    X = np.array([[1, 0, 0], [0, np.cos(tr), -np.sin(tr)], [0, np.sin(tr), np.cos(tr)]]); res = {}; wins = 0
    for nm in DAY:
        fr, uv, up, tt = S.load(nm, F, cal[nm]['OFF'], X); PW = np.array([S.world(nm)[k] for k in S.MAIN[nm]])
        o = S.run(PW, F, fr, uv, up); p = S.p3p(PW, fr, uv, up)
        e_dx = np.hypot(o[:, 1], o[:, 2]); e_p3 = np.hypot(p[:, 1], p[:, 2]); e_sp = np.full(len(fr), np.nan)
        for j, i in enumerate(fr):
            s = SN.solve_frame(PW, uv[i], up[i])
            if s is not None: e_sp[j] = np.hypot(*s[0][:2])
        t = np.array([tt[i] for i in fr]); ok = ~np.isnan(e_sp) & ~np.isnan(e_p3)
        r = dict(n=int(len(fr)), n_pair=int(ok.sum()), median=float(np.median(e_dx)), mean=float(np.mean(e_dx)),
                 p90=float(np.percentile(e_dx, 90)), ci95_median=I.block_boot(e_dx, t, B=B),
                 d_p3p=float(np.median(e_p3[ok]) - np.median(e_dx[ok])), ci_d_p3p=paired_boot(e_p3[ok], e_dx[ok], t[ok]),
                 d_sp=float(np.median(e_sp[ok]) - np.median(e_dx[ok])), ci_d_sp=paired_boot(e_sp[ok], e_dx[ok], t[ok]),
                 frac_better_p3p=float(np.mean(e_dx[ok] < e_p3[ok])), frac_better_sp=float(np.mean(e_dx[ok] < e_sp[ok])))
        wins += r['d_p3p'] > 0 and r['d_sp'] > 0; res[nm] = r
        print('%-7s med %.2f [%.2f-%.2f] mean %.2f p90 %.2f | P3P-DX %+.2f [%.2f, %.2f] tot hon %.0f%% | SP-DX %+.2f [%.2f, %.2f] tot hon %.0f%%'
              % (I.NAME[nm], r['median'], *r['ci95_median'], r['mean'], r['p90'], r['d_p3p'], *r['ci_d_p3p'], 100 * r['frac_better_p3p'],
                 r['d_sp'], *r['ci_d_sp'], 100 * r['frac_better_sp']), flush=True)
    sign = binomtest(wins, len(DAY), 0.5, alternative='greater').pvalue
    print('kiem dinh dau 6 chuoi: DX tot hon ca P3P va S-P o %d/%d chuoi, p (mot phia) = %.4f' % (wins, len(DAY), sign))

    worst = 0.0
    for lat, lon in [W.L['ST']['c2'], W.L['ST']['t46']]:
        lat0, lon0 = W.L['ST']['d8']; a = enu(lat, lon, lat0, lon0); b = enu_exact(lat, lon, lat0, lon0)[:2]
        worst = max(worst, float(np.linalg.norm(a - b))); print('ENU: |d| %.1f m, lech xap xi %.2e m' % (np.linalg.norm(b), np.linalg.norm(a - b)))
    json.dump(dict(B=B, per_seq=res, sign_test=dict(wins=int(wins), n=len(DAY), p_one_sided=float(sign)), enu_max_err_m=worst),
              open(OUT / 'stats_d212.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
