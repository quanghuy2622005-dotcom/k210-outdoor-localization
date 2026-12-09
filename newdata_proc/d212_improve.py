import os, json
from multiprocessing import Pool
import numpy as np
from scipy.optimize import least_squares
import d212_solve as S
import d212_montecarlo as M
import d212_kukelova as KK
from d212_snellius import K, D, F, DELTA, cal, DAY, FIN, OUT

SPX, SMAP, HUB = 2.0, 1.0, 5.0
METH = ['de_xuat', 'kukelova', 'lm_kinit', 'huber', 'map_prior']
NAME = {'c2': 'C2T2-Đ', 't3d6': 'D6T3-C', 't4d6': 'D6T4-C', 't4d6xd': 'D6T4-B', 'd8': 'D8T4-C', 'd8xd': 'D8T4-B'}


def _proj(p, P, R0):
    d = (P - np.array([p[0], p[1], p[3]])) @ (S.Rz(p[2]) @ R0); return d[:, :2] / d[:, 2:3]


def lm_l2(PW, uvn, R0, x0, loss='linear'):
    f = lambda p: (F * (_proj(p, PW, R0) - uvn)).ravel()
    if loss == 'linear': return least_squares(f, x0, method='lm').x
    return least_squares(f, x0, method='trf', loss=loss, f_scale=HUB).x


def lm_map(PW, uvn, R0, x0):
    def f(q):
        P = PW.copy(); P[:, :2] += q[4:].reshape(3, 2)
        return np.r_[(F * (_proj(q[:4], P, R0) - uvn)).ravel() / SPX, q[4:] / SMAP]
    return least_squares(f, np.r_[x0, np.zeros(6)], method='lm').x[:4]


def solve_new(PW, uvn, up):
    k = KK.solve_frame(PW, uvn, up)
    if k is None: return None
    b = k[0]; x0 = np.array([b[0], b[1], b[3], b[2]]); R0 = S.level_rot(up)
    return dict(kukelova=x0, lm_kinit=lm_l2(PW, uvn, R0, x0), huber=lm_l2(PW, uvn, R0, x0, 'huber'), map_prior=lm_map(PW, uvn, R0, x0))


def causal_median(t, xy, win=1.0):
    out = np.empty_like(xy)
    for j in range(len(t)):
        m = (t > t[j] - win) & (t <= t[j]); out[j] = np.median(xy[m], axis=0)
    return out


def block_boot(e, t, blk_s=2.0, B=1000, seed=0):
    rng = np.random.default_rng(seed); n = len(e); fps = 1 / np.median(np.diff(t)); L = max(1, int(round(blk_s * fps)))
    nb = int(np.ceil(n / L)); meds = []
    for _ in range(B):
        st = rng.integers(0, n - L + 1, nb); idx = np.concatenate([np.arange(s, s + L) for s in st])[:n]
        meds.append(np.median(e[idx]))
    return [float(np.percentile(meds, 2.5)), float(np.percentile(meds, 97.5))]


def run_field():
    S.KD = (K, D); tr = np.radians(DELTA); X = np.array([[1, 0, 0], [0, np.cos(tr), -np.sin(tr)], [0, np.sin(tr), np.cos(tr)]])
    res = {}
    for nm in DAY:
        fr, uv, up, tt = S.load(nm, F, cal[nm]['OFF'], X); PW = np.array([S.world(nm)[k] for k in S.MAIN[nm]]); Ht = S.H_TRUE[nm]
        o = S.run(PW, F, fr, uv, up); sol = {m: [] for m in METH}; keep = []
        for j, i in enumerate(fr):
            r = solve_new(PW, uv[i], up[i])
            if r is None: continue
            keep.append(j); sol['de_xuat'].append(o[j, 1:5])
            for m in METH[1:]: sol[m].append(r[m])
        t = np.array([tt[fr[j]] for j in keep]); st = {}
        for m in METH:
            s = np.array(sol[m]); e = np.hypot(s[:, 0], s[:, 1]); ef = np.hypot(*causal_median(t, s[:, :2]).T)
            st[m] = dict(median=float(np.median(e)), p90=float(np.percentile(e, 90)), H_mean=float(s[:, 3].mean()),
                         ci95=block_boot(e, t), median_loc_1s=float(np.median(ef)), p90_loc_1s=float(np.percentile(ef, 90)))
        res[nm] = dict(n=len(keep), H_true=Ht, frame_ratio=len(keep) / len(fr), methods=st, paper_de_xuat=FIN['sets'][nm]['results']['de_xuat']['median'])
        print('%-7s n %d | ' % (NAME[nm], len(keep)) + ' | '.join('%s %.2f [%.2f-%.2f] loc %.2f H %.1f' % (m, v['median'], *v['ci95'], v['median_loc_1s'], v['H_mean'])
                                                           for m, v in st.items()), flush=True)
    return res


SCEN = {'chi_px_2': dict(px=2.0), 'chi_tilt_0.5': dict(tilt=0.5), 'chi_map_1': dict(map=1.0),
        'thuc_te_map_0': dict(M.BASE, map=0.0), 'thuc_te_map_1': dict(M.BASE, map=1.0), 'thuc_te_map_2': dict(M.BASE, map=2.0)}


def mc_job(a):
    sn, b, nm, g, trials = a; sc = SCEN[sn]; S.KD = (K, D)
    rng = np.random.default_rng(9000 + 13 * b + 101 * len(sn)); PW = np.array(g['PW']); Ht = g['H']; med = {m: [] for m in METH}
    for _ in range(trials):
        s = {k: sc.get(k, 0.0) for k in ('px', 'tilt', 'f', 'map')}
        PWm = PW.copy(); PWm[:, :2] += rng.normal(0, s['map'], (3, 2))
        tb = rng.normal(0, np.radians(s['tilt']), 2); fe = 1 + rng.normal(0, s['f']); e = {m: [] for m in METH}; prev = None
        for yaw, up in zip(g['yaw'], np.array(g['up'])):
            uv = M.proj(PW, np.array([0, 0, Ht]), yaw, up)
            uvm = (uv + rng.normal(0, s['px'], uv.shape) / F) / fe; upm = M.tilt_noise(up, rng, tb, 0.1 if s['tilt'] else 0.0)
            p, _ = S.s3.solve_frame(PWm, uvm, upm, F, prev if prev is not None else np.array([0, 0, yaw, Ht])); prev = p
            e['de_xuat'].append(np.hypot(p[0], p[1])); r = solve_new(PWm, uvm, upm)
            for m in METH[1:]: e[m].append(np.hypot(r[m][0], r[m][1]) if r is not None else np.nan)
        for m in METH: med[m].append(float(np.nanmedian(e[m])))
    return sn, nm, {m: dict(median=float(np.median(v)), p90=float(np.percentile(v, 90))) for m, v in med.items()}


if __name__ == '__main__':
    field = run_field()
    G = M.prep(); jobs = [(sn, b, nm, G[nm], 300) for sn in SCEN for b, nm in enumerate(DAY)]
    with Pool(max(1, (os.cpu_count() or 2) - 1)) as pool: R = pool.map(mc_job, jobs)
    mc = {sn: {} for sn in SCEN}
    for sn, nm, v in R: mc[sn][nm] = v
    for sn in SCEN:
        print('%-14s' % sn, ' || '.join('%s ' % m + ' '.join('%.2f' % mc[sn][nm][m]['median'] for nm in DAY) for m in METH), flush=True)
    json.dump(dict(DELTA=DELTA, SPX=SPX, SMAP=SMAP, HUBER_px=HUB, field=field, mc=mc), open(OUT / 'improve_d212.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
