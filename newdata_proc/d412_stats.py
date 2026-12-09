import sys, json
sys.argv = sys.argv[:1]
import numpy as np
import d412_cfg as C
import d212_solve as S, d212_snellius as SN, d212_improve as I, d212_stats as ST
FN = json.load(open(C.OUT / 'final_d412.json')); F = FN['F']; S.OUT = C.OUT; S.KD = (np.array(FN['K']), np.array(FN['D']))
OLD = json.load(open(S.HERE / 'd212' / 'final_d212_banco.json'))['sets']


def Rx(d):
    t = np.radians(d); c, s = np.cos(t), np.sin(t); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


if __name__ == '__main__':
    res = {}
    for nm in C.VIDS:
        fr, uv, up, tt = S.load(nm, F, FN['calib'][nm]['OFF'], Rx(FN['DELTA_old'])); PW = np.array([S.world(nm)[k] for k in S.MAIN[nm]])
        o = S.run(PW, F, fr, uv, up); p = S.p3p(PW, fr, uv, up)
        e_dx = np.hypot(o[:, 1], o[:, 2]); e_p3 = np.hypot(p[:, 1], p[:, 2]); e_sp = np.full(len(fr), np.nan)
        for j, i in enumerate(fr):
            s = SN.solve_frame(PW, uv[i], up[i])
            if s is not None: e_sp[j] = np.hypot(*s[0][:2])
        t = np.array([tt[i] for i in fr]); ok = ~np.isnan(e_sp) & ~np.isnan(e_p3)
        a = OLD[nm]['results']['de_xuat']; b = FN['sets'][nm]['de_xuat']
        r = dict(n=int(len(fr)), median=float(np.median(e_dx)), mean=float(np.mean(e_dx)), p90=float(np.percentile(e_dx, 90)),
                 ci95_median=I.block_boot(e_dx, t, B=2000),
                 d_p3p=float(np.median(e_p3[ok]) - np.median(e_dx[ok])), ci_d_p3p=ST.paired_boot(e_p3[ok], e_dx[ok], t[ok]),
                 d_sp=float(np.median(e_sp[ok]) - np.median(e_dx[ok])), ci_d_sp=ST.paired_boot(e_sp[ok], e_dx[ok], t[ok]),
                 frac_better_p3p=float(np.mean(e_dx[ok] < e_p3[ok])), frac_better_sp=float(np.mean(e_dx[ok] < e_sp[ok])),
                 spread_old=a['spread'], spread_new=b['spread'],
                 shift_EN=[b['mean_E'] - a['mean_E'], b['mean_N'] - a['mean_N']], shift=float(np.hypot(b['mean_E'] - a['mean_E'], b['mean_N'] - a['mean_N'])),
                 dH_sessions=b['H_mean'] - a['H_mean'])
        res[nm] = r
        print('%-7s n %d med %.2f [%.2f-%.2f] mean %.2f p90 %.2f | P3P-DX %+.2f [%.2f, %.2f] %.0f%% | SP-DX %+.2f [%.2f, %.2f] %.0f%% | sd %.2f->%.2f | dich E %+.2f N %+.2f (%.2f) H %+.2f'
              % (C.NAME[nm], r['n'], r['median'], *r['ci95_median'], r['mean'], r['p90'], r['d_p3p'], *r['ci_d_p3p'], 100 * r['frac_better_p3p'],
                 r['d_sp'], *r['ci_d_sp'], 100 * r['frac_better_sp'], r['spread_old'], r['spread_new'], *r['shift_EN'], r['shift'], r['dH_sessions']), flush=True)
    json.dump(res, open(C.OUT / 'stats_d412.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
