import sys, json
sys.argv = sys.argv[:1]
import numpy as np, pandas as pd
import d412_cfg as C
import d212_solve as S, d212_sync as SY, d212_improve as I, d212_stats as ST, d212_kukelova as KK
from d212_snellius import level_dirs
FN = json.load(open(C.OUT / 'final_d412.json')); F = FN['F']; K = np.array(FN['K']); D = np.array(FN['D'])
S.OUT = SY.OUT = C.OUT; I.F = F; S.KD = (K, D)
RS = json.load(open(S.HERE / 'd212' / 'restand_d212.json'))['new']


def Rx(d):
    t = np.radians(d); c, s = np.cos(t), np.sin(t); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def seg_offsets(nm, off0, sgn):
    tm, w = SY.img_rate(nm, F)
    g = pd.read_csv(C.OUT / nm / 'Gyroscope.csv').values; tg = g[:, 0]; gc = (SY.MD @ (g[:, 1:] - np.median(g[:, 1:], 0)).T).T
    big = np.linalg.norm(gc, axis=1) > 1.5; tb = tg[big]; gc = gc * sgn
    shakes = []
    for x in tb:
        if not shakes or x - shakes[-1][1] > 5: shakes.append([x, x])
        else: shakes[-1][1] = x
    k = 14; gs = np.column_stack([np.convolve(gc[:, c], np.ones(k) / k, 'same') for c in range(3)])
    edges = [tg[0]] + [0.5 * (a + b) for a, b in shakes] + [tg[-1]]; out = []
    for a, b in zip(edges[:-1], edges[1:]):
        sel = ~np.isnan(w[:, 0]) & (np.linalg.norm(w, axis=1) < 1.0) & (tm + off0 > a + 1.5) & (tm + off0 < b - 1.5)
        if sel.sum() < 60: continue
        offs = off0 + np.arange(-0.6, 0.6001, 0.002); c = []
        for o in offs:
            gi = np.column_stack([np.interp(tm[sel] + o, tg, gs[:, q]) for q in range(3)])
            c.append(np.sum(w[sel] * gi) / np.sqrt(np.sum(w[sel] ** 2) * np.sum(gi ** 2)))
        out.append(dict(t0=float(a), t1=float(b), OFF=float(offs[int(np.argmax(c))]), corr=float(max(c)), n=int(sel.sum())))
    return [[float(a), float(b)] for a, b in shakes], out


if __name__ == '__main__':
    res = {}
    for nm in C.VIDS:
        off = FN['calib'][nm]['OFF']; sh, sg = seg_offsets(nm, off, SY.sync(nm, F)['sign'])
        fr, uv, up, t = S.load(nm, F, off, Rx(FN['DELTA_old'])); PW = np.array([S.world(nm)[k] for k in S.MAIN[nm]])
        o = S.run(PW, F, fr, uv, up); xy = {m: [] for m in ('de_xuat', 'kukelova', 'huber', 'map_prior')}; Hs = {m: [] for m in xy}; tt = []
        for j, i in enumerate(fr):
            r = I.solve_new(PW, uv[i], up[i])
            if r is None: continue
            tt.append(t[i]); xy['de_xuat'].append(o[j, 1:3]); Hs['de_xuat'].append(o[j, 4])
            for m in ('kukelova', 'huber', 'map_prior'): xy[m].append(r[m][:2]); Hs[m].append(r[m][3])
        excl = []
        for i in fr:
            v = level_dirs(uv[i], up[i]); best = None
            for a, b, k in ((0, 1, 2), (0, 2, 1), (1, 2, 0)):
                for q in KK.two_point(PW[a], PW[b], v[a], v[b]):
                    er = KK.ang_err(q, PW[k], v[k])
                    if best is None or er < best[0]: best = (er, k)
            if best is not None: excl.append(best[1])
        excl = np.bincount(excl, minlength=3) / max(len(excl), 1)
        tt = np.array(tt); e = {m: np.hypot(*np.array(v).T) for m, v in xy.items()}
        st = {m: dict(median=float(np.median(v)), mean=float(np.mean(v)), p90=float(np.percentile(v, 90)), ci95=I.block_boot(v, tt, B=1000),
                      dH=float(np.mean(Hs[m]) - S.H_TRUE[nm]), mean_E=float(np.mean(np.array(xy[m])[:, 0])), mean_N=float(np.mean(np.array(xy[m])[:, 1])))
              for m, v in e.items()}
        d = float(np.median(e['kukelova']) - np.median(e['de_xuat'])); ci = ST.paired_boot(e['kukelova'], e['de_xuat'], tt)
        res[nm] = dict(n=len(tt), shakes=sh, seg_sync=sg, methods=st, kuke_minus_dx=d, ci_kuke_minus_dx=ci,
                       frac_dx_better=float(np.mean(e['de_xuat'] < e['kukelova'])), kuke_excluded=dict(zip(S.MAIN[nm], excl.round(3).tolist())),
                       d212=dict(de_xuat=RS[nm]['de_xuat']['median'], kukelova=RS[nm]['kukelova']['median']))
        print('%-7s giat %d lan | OFF tung doan %s (chung %+.3f) corr %s' % (C.NAME[nm], len(sh), ' '.join('%+.3f' % s['OFF'] for s in sg), off,
                                                                         ' '.join('%.2f' % s['corr'] for s in sg)), flush=True)
        print('        Data4_12: ' + ' | '.join('%s %.2f [%.2f-%.2f] dH %+.2f' % (m, v['median'], *v['ci95'], v['dH']) for m, v in st.items())
              + ' | Kuke-DX %+.2f [%.2f, %.2f], DX tot hon %.0f%% khung' % (d, *ci, 100 * res[nm]['frac_dx_better']), flush=True)
        print('        Kukelova loai moc: ' + ', '.join('%s %.0f%%' % (q, 100 * x) for q, x in res[nm]['kuke_excluded'].items()) + ' | lan giat (s): ' + ' '.join('%.0f-%.0f' % tuple(x) for x in sh), flush=True)
        print('        Data2_12: de_xuat %.2f | kukelova %.2f' % (res[nm]['d212']['de_xuat'], res[nm]['d212']['kukelova']), flush=True)
    json.dump(res, open(C.OUT / 'kuke_d412.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
