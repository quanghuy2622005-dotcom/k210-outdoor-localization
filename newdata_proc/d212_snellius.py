import json
import numpy as np
from scipy.optimize import least_squares
import d212_solve as S
import d212_montecarlo as M

OUT = S.OUT; DAY = ['c2', 't3d6', 't4d6', 't4d6xd', 'd8', 'd8xd']
CB = json.load(open(OUT / 'calib_ban_co.json'))['k1k2']; K = np.array(CB['K']); D = np.array(CB['D']); F = K[0, 0]
FIN = json.load(open(OUT / 'final_d212_banco.json')); DELTA = FIN['DELTA']; cal = json.load(open(OUT / 'cal_cache.json'))
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi


def level_dirs(uvn, up):
    R0 = S.level_rot(up); r = np.column_stack([uvn, np.ones(len(uvn))])
    return r @ R0.T


def tienstra(P, az):
    idx = np.arange(3)
    if (P[1, 0] - P[0, 0]) * (P[2, 1] - P[0, 1]) - (P[1, 1] - P[0, 1]) * (P[2, 0] - P[0, 0]) < 0: idx = idx[[0, 2, 1]]
    A, B, C = P[idx]; tA, tB, tC = az[idx]
    al = (tC - tB) % (2 * np.pi); be = (tA - tC) % (2 * np.pi); ga = (tB - tA) % (2 * np.pi)
    ang = lambda p, q, r: np.arccos(np.clip((q - p) @ (r - p) / np.linalg.norm(q - p) / np.linalg.norm(r - p), -1, 1))
    cA, cB, cC = ang(A, B, C), ang(B, C, A), ang(C, A, B)
    cot = lambda x: np.cos(x) / np.sin(x)
    with np.errstate(divide='ignore', invalid='ignore'):
        k = np.array([1 / (cot(cA) - cot(al)), 1 / (cot(cB) - cot(be)), 1 / (cot(cC) - cot(ga))])
    if not np.all(np.isfinite(k)) or abs(k.sum()) < 1e-12: return None
    return (k[0] * A + k[1] * B + k[2] * C) / k.sum()


def snellius_ls(P, az, x0):
    def res(p):
        return wrap(np.arctan2(P[:, 1] - p[1], P[:, 0] - p[0]) - az - p[2])
    psi0 = np.angle(np.mean(np.exp(1j * (np.arctan2(P[:, 1] - x0[1], P[:, 0] - x0[0]) - az))))
    r = least_squares(res, [x0[0], x0[1], psi0], method='lm'); return r.x


def solve_frame(PW, uvn, up):
    v = level_dirs(uvn, up); az = np.arctan2(v[:, 1], v[:, 0])
    xy = tienstra(PW[:, :2], az)
    if xy is None: return None
    d = np.hypot(*(PW[:, :2] - xy).T); tanel = v[:, 2] / np.hypot(v[:, 0], v[:, 1])
    H = float(np.mean(PW[:, 2] - d * tanel))
    return np.array([xy[0], xy[1], H]), az


def run_field():
    S.KD = (K, D); t = np.radians(DELTA); X = np.array([[1, 0, 0], [0, np.cos(t), -np.sin(t)], [0, np.sin(t), np.cos(t)]])
    res = {}
    for nm in DAY:
        fr, uv, up, _ = S.load(nm, F, cal[nm]['OFF'], X); PW = np.array([S.world(nm)[k] for k in S.MAIN[nm]])
        o = []; chk = []
        for i in fr:
            s = solve_frame(PW, uv[i], up[i])
            if s is None: continue
            p, az = s; o.append([i, p[0], p[1], np.nan, p[2]])
            if len(chk) < 50 and i % 7 == 0: chk.append(np.hypot(*(snellius_ls(PW[:, :2], az, p[:2] + 5)[:2] - p[:2])))
        o = np.array(o); st = S.stats(o, S.H_TRUE[nm]); st['tienstra_vs_LS_max_m'] = float(max(chk)) if chk else None
        st['proposed_median'] = FIN['sets'][nm]['results']['de_xuat']['median']; st['p3p_median'] = FIN['sets'][nm]['results']['P3P_IMU_chon_nghiem']['median']
        res[nm] = st
        print('%-7s Snellius %.2f m (p90 %.2f, H %.2f do %.2f) | de xuat %.2f | P3P %.2f | Tienstra-LS max %.1e m' %
              (nm, st['median'], st['p90'], st['H_mean'], S.H_TRUE[nm], st['proposed_median'], st['p3p_median'], st['tienstra_vs_LS_max_m']), flush=True)
    return res


def mc(G, trials=300):
    scen = {'chi_px_2': dict(px=2.0), 'chi_tilt_0.5': dict(tilt=0.5), 'chi_f_1%': dict(f=0.01), 'chi_map_1': dict(map=1.0),
            'thuc_te_map_0': dict(M.BASE, map=0.0), 'thuc_te_map_1': dict(M.BASE, map=1.0)}
    out = {}
    for sn, sc in scen.items():
        out[sn] = {}
        for b, nm in enumerate(DAY):
            g = G[nm]; rng = np.random.default_rng(5000 + 13 * b + 101 * len(sn)); PW = np.array(g['PW']); Ht = g['H']; med = []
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


def dop(G):
    r = {}
    for nm in DAY:
        g = G[nm]; i = len(g['yaw']) // 2; PW = np.array(g['PW']); up = np.array(g['up'][i]); yaw = g['yaw'][i]
        uv = M.proj(PW, np.array([0, 0, g['H']]), yaw, up).ravel(); h = 1e-7; J = []
        for k in range(6):
            dv = np.zeros(6); dv[k] = h / F
            a = solve_frame(PW, (uv + dv).reshape(3, 2), up)[0][:2]; b = solve_frame(PW, (uv - dv).reshape(3, 2), up)[0][:2]
            J.append((a - b) / (2 * h))
        J = np.array(J).T; r[nm] = float(np.sqrt(np.trace(J @ J.T)))
    print('Snellius m/px:', {k: round(v, 3) for k, v in r.items()})
    return r


if __name__ == '__main__':
    field = run_field()
    G = M.prep(); dp = dop(G); m = mc(G)
    json.dump(dict(DELTA=DELTA, field=field, dop_m_per_px=dp, mc=m), open(OUT / 'snellius_d212.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
