import json
import numpy as np
import d212_solve as S
import d212_montecarlo as M
from d212_snellius import level_dirs, K, D, F, DELTA, cal, DAY, FIN, OUT, wrap


def two_point(P1, P2, v1, v2):
    a1, a2 = np.arctan2(v1[1], v1[0]), np.arctan2(v2[1], v2[0])
    k1 = np.hypot(v1[0], v1[1]) / -v1[2]; k2 = np.hypot(v2[0], v2[1]) / -v2[2]
    if k1 <= 0 or k2 <= 0: return []
    da = wrap(a2 - a1); L2 = np.sum((P2[:2] - P1[:2]) ** 2); cd = np.cos(da)

    m1, m2 = k1 * P1[2], k2 * P2[2]
    A = k1 ** 2 + k2 ** 2 - 2 * k1 * k2 * cd
    B = -2 * k1 * m1 - 2 * k2 * m2 + 2 * cd * (k1 * m2 + k2 * m1)
    Cc = m1 ** 2 + m2 ** 2 - 2 * cd * m1 * m2 - L2
    disc = B * B - 4 * A * Cc
    if disc < 0: disc = 0.0
    out = []
    for H in {(-B + np.sqrt(disc)) / (2 * A), (-B - np.sqrt(disc)) / (2 * A)}:
        d1, d2 = k1 * H - m1, k2 * H - m2
        if H <= max(P1[2], P2[2]) or d1 <= 0 or d2 <= 0: continue

        p, q = P1[:2], P2[:2]; L = np.sqrt(L2); e = (q - p) / L; aa = (d1 ** 2 - d2 ** 2 + L2) / (2 * L)
        hh = np.sqrt(max(d1 ** 2 - aa ** 2, 0.0)); base = p + aa * e; nrm = np.array([-e[1], e[0]])
        for C in (base + hh * nrm, base - hh * nrm):
            t1 = np.arctan2(*(p - C)[::-1]); t2 = np.arctan2(*(q - C)[::-1])
            if abs(wrap((t2 - t1) - da)) < 1e-6 + 0.02:
                out.append(np.array([C[0], C[1], H, wrap(t1 - a1)]))
    return out


def ang_err(sol, P, v):
    x, y, H, psi = sol; w = P - np.array([x, y, H]); c, s = np.cos(-psi), np.sin(-psi)
    w = np.array([c * w[0] - s * w[1], s * w[0] + c * w[1], w[2]])
    return np.arccos(np.clip(w @ v / np.linalg.norm(w) / np.linalg.norm(v), -1, 1))


def solve_frame(PW, uvn, up):
    v = level_dirs(uvn, up); cands = []; means = []
    for i, j, k in ((0, 1, 2), (0, 2, 1), (1, 2, 0)):
        sols = two_point(PW[i], PW[j], v[i], v[j])
        for s in sols: cands.append((ang_err(s, PW[k], v[k]), s))
        if sols: means.append(min(sols, key=lambda s: ang_err(s, PW[k], v[k])))
    if not cands: return None
    best = min(cands, key=lambda c: c[0])[1]
    return best, np.mean(means, axis=0)


def run_field():
    S.KD = (K, D); t = np.radians(DELTA); X = np.array([[1, 0, 0], [0, np.cos(t), -np.sin(t)], [0, np.sin(t), np.cos(t)]])
    sn = json.load(open(OUT / 'snellius_d212.json'))['field']; res = {}
    for nm in DAY:
        fr, uv, up, _ = S.load(nm, F, cal[nm]['OFF'], X); PW = np.array([S.world(nm)[k] for k in S.MAIN[nm]])
        ob, om = [], []
        for i in fr:
            r = solve_frame(PW, uv[i], up[i])
            if r is None: continue
            ob.append([i, r[0][0], r[0][1], r[0][3], r[0][2]]); om.append([i, r[1][0], r[1][1], r[1][3], r[1][2]])
        Ht = S.H_TRUE[nm]; st = S.stats(np.array(ob), Ht); st['mean3pairs'] = S.stats(np.array(om), Ht); st['solved_frac'] = len(ob) / len(fr)
        st['proposed_median'] = FIN['sets'][nm]['results']['de_xuat']['median']
        st['p3p_median'] = FIN['sets'][nm]['results']['P3P_IMU_chon_nghiem']['median']; st['snellius_median'] = sn[nm]['median']
        res[nm] = st
        print('%-7s Kukelova-2d %.2f m (p90 %.2f, H %.2f do %.2f, giai %.0f%%) | TB 3 cap %.2f | de xuat %.2f | Snellius %.2f | P3P %.2f' %
              (nm, st['median'], st['p90'], st['H_mean'], Ht, 100 * st['solved_frac'], st['mean3pairs']['median'],
               st['proposed_median'], st['snellius_median'], st['p3p_median']), flush=True)
    return res


def mc(G, trials=300):
    scen = {'chi_px_2': dict(px=2.0), 'chi_tilt_0.5': dict(tilt=0.5), 'chi_f_1%': dict(f=0.01), 'chi_map_1': dict(map=1.0),
            'thuc_te_map_0': dict(M.BASE, map=0.0), 'thuc_te_map_1': dict(M.BASE, map=1.0)}
    out = {}
    for sn, sc in scen.items():
        out[sn] = {}
        for b, nm in enumerate(DAY):
            g = G[nm]; rng = np.random.default_rng(7000 + 13 * b + 101 * len(sn)); PW = np.array(g['PW']); Ht = g['H']; med = []
            for _ in range(trials):
                s = {k: sc.get(k, 0.0) for k in ('px', 'tilt', 'f', 'map')}
                PWm = PW.copy(); PWm[:, :2] += rng.normal(0, s['map'], (3, 2))
                tb = rng.normal(0, np.radians(s['tilt']), 2); fe = 1 + rng.normal(0, s['f']); e = []
                for yaw, up in zip(g['yaw'], np.array(g['up'])):
                    uv = M.proj(PW, np.array([0, 0, Ht]), yaw, up)
                    uvm = (uv + rng.normal(0, s['px'], uv.shape) / F) / fe
                    r = solve_frame(PWm, uvm, M.tilt_noise(up, rng, tb, 0.1 if s['tilt'] else 0.0))
                    e.append(np.hypot(r[0][0], r[0][1]) if r is not None else np.nan)
                med.append(float(np.nanmedian(e)))
            out[sn][nm] = dict(median=float(np.median(med)), p10=float(np.percentile(med, 10)), p90=float(np.percentile(med, 90)))
        print('%-14s' % sn, ' '.join('%s %.2f' % (nm, v['median']) for nm, v in out[sn].items()), flush=True)
    return out


if __name__ == '__main__':
    field = run_field()
    G = M.prep(); m = mc(G)
    json.dump(dict(DELTA=DELTA, field=field, mc=m), open(OUT / 'kukelova_d212.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
