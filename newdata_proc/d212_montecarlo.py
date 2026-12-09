import sys, json
from multiprocessing import Pool
import numpy as np, cv2

TRIALS = int(sys.argv[1]) if len(sys.argv) > 1 else 300
DAY = ['c2', 'd8', 'd8xd', 't3d6', 't4d6', 't4d6xd']
NFR = 20
BASE = dict(px=2.0, tilt=0.3, f=0.005, map=0.0, H=0.3)
SCEN = {'chi_px_1': dict(px=1.0), 'chi_px_2': dict(px=2.0), 'chi_px_6': dict(px=6.0),
        'chi_tilt_0.25': dict(tilt=0.25), 'chi_tilt_0.5': dict(tilt=0.5), 'chi_tilt_1': dict(tilt=1.0),
        'chi_f_1%': dict(f=0.01), 'chi_f_3%': dict(f=0.03),
        'chi_map_1': dict(map=1.0), 'chi_map_2': dict(map=2.0), 'chi_map_3': dict(map=3.0),
        'chi_H_0.5': dict(H=0.5), 'chi_H_1': dict(H=1.0),
        **{'thuc_te_map_%g' % m: dict(BASE, map=m) for m in (0, 0.5, 1, 1.5, 2, 3, 4)}}


def rot(axis, ang):
    return cv2.Rodrigues(np.asarray(axis, float) * ang)[0]


def proj(PW, C, yaw, up):
    import d212_solve as S
    d = (PW - C) @ (S.Rz(yaw) @ S.level_rot(up)); return d[:, :2] / d[:, 2:3]


def tilt_noise(up, rng, bias, s_frame):
    a = np.cross(up, [1.0, 0, 0]); a /= np.linalg.norm(a); b = np.cross(up, a)
    ang = bias + rng.normal(0, np.radians(s_frame), 2)
    return rot(a * ang[0] + b * ang[1], 1.0) @ up if np.any(ang) else up


def trial_set(args):
    nm, sc, geo, seed = args
    import d212_solve as S
    rng = np.random.default_rng(seed); F = geo['F']; PW = np.array(geo['PW']); Ht = geo['H']
    yaws = geo['yaw']; ups = np.array(geo['up']); out = {'de_xuat': [], 'co_dinh_H': [], 'P3P': []}; hs = []
    for _ in range(TRIALS):
        s = {k: sc.get(k, 0.0) for k in ('px', 'tilt', 'f', 'map', 'H')}
        PWm = PW.copy(); PWm[:, :2] += rng.normal(0, s['map'], (len(PW), 2))
        tb = rng.normal(0, np.radians(s['tilt']), 2); fe = 1 + rng.normal(0, s['f']); He = Ht + rng.normal(0, s['H'])
        e = {k: [] for k in out}; prev = prevH = None; hh = []
        for yaw, up in zip(yaws, ups):
            uv = proj(PW, np.array([0, 0, Ht]), yaw, up)
            uvm = (uv + rng.normal(0, s['px'], uv.shape) / F) / fe
            upm = tilt_noise(up, rng, tb, 0.1 if s['tilt'] else 0.0)
            p, _ = S.s3.solve_frame(PWm, uvm, upm, F, prev if prev is not None else np.array([0, 0, yaw, Ht])); prev = p
            e['de_xuat'].append(np.hypot(p[0], p[1])); hh.append(p[3])
            q, _ = S.s3.solve_frame(PWm, uvm, upm, F, prevH if prevH is not None else np.array([0, 0, yaw, He]), H_fix=He); prevH = q
            e['co_dinh_H'].append(np.hypot(q[0], q[1]))
            c = S.s3.p3p_imu(PWm, uvm, upm)
            e['P3P'].append(np.hypot(c[0], c[1]) if c is not None else np.nan)
        for k in out: out[k].append(float(np.nanmedian(e[k])))
        hs.append(float(np.mean(hh)) - Ht)
    return nm, out, hs


def geometry(nm, geo):
    import d212_solve as S
    PW = np.array(geo['PW']); Ht = geo['H']; F = geo['F']; i = len(geo['yaw']) // 2; yaw = geo['yaw'][i]; up = np.array(geo['up'][i])
    C = np.array([0, 0, Ht]); dh = PW[:, :2] - C[:2]; dist = np.hypot(dh[:, 0], dh[:, 1]); az = np.degrees(np.arctan2(dh[:, 1], dh[:, 0]))
    dep = np.degrees(np.arctan2(Ht - PW[:, 2], dist))
    a, b, c = PW[:, :2]; area = 0.5 * abs((b - a)[0] * (c - a)[1] - (b - a)[1] * (c - a)[0])
    sides = [np.linalg.norm(b - c), np.linalg.norm(a - c), np.linalg.norm(a - b)]; Rc = np.prod(sides) / (4 * area)
    A = np.array([[2 * (b - a)[0], 2 * (b - a)[1]], [2 * (c - a)[0], 2 * (c - a)[1]]]); cc = np.linalg.solve(A, [b @ b - a @ a, c @ c - a @ a])

    def model(p6):
        ax = np.cross(up, [1.0, 0, 0]); ax /= np.linalg.norm(ax); bx = np.cross(up, ax)
        u2 = rot(ax * p6[4] + bx * p6[5], 1.0) @ up if (p6[4] or p6[5]) else up
        return (F * proj(PW, np.array([p6[0], p6[1], p6[2]]), p6[3], u2)).ravel()
    x0 = np.array([0, 0, Ht, yaw, 0, 0.0]); h = 1e-6
    J = np.column_stack([(model(x0 + h * np.eye(6)[k]) - model(x0 - h * np.eye(6)[k])) / (2 * h) for k in range(6)])
    def hstd(cols):
        Jc = J[:, cols]; cov = np.linalg.pinv(Jc.T @ Jc); return float(np.sqrt(cov[0, 0] + cov[1, 1])), float(np.linalg.cond(Jc))
    dop = {'de_xuat_xyHyaw': hstd([0, 1, 2, 3]), 'co_dinh_H_xyyaw': hstd([0, 1, 3]), 'P3P_6bac_tu_do': hstd([0, 1, 2, 3, 4, 5])}

    Jp = J[:, [0, 1, 2, 3]]; G = np.linalg.pinv(Jp)
    tilt = [float(np.hypot(*(G @ (J[:, 4 + k] * np.radians(1)))[:2])) for k in (0, 1)]
    def dmap(k, ax):
        P2 = PW.copy(); P2[k, ax] += 1.0
        return (F * proj(P2, C, yaw, up)).ravel() - model(x0)
    mp = [float(np.hypot(*(G @ -dmap(k, ax))[:2])) for k in range(3) for ax in (0, 1)]
    return dict(H=Ht, dist_m=dist.round(1).tolist(), az_span_deg=float(np.ptp(az)), depression_deg=dep.round(1).tolist(),
                tri_area_m2=float(area), circumradius_m=float(Rc), cam_to_circumcircle_m=float(abs(np.linalg.norm(cc - C[:2]) - Rc)),
                cam_to_circumcenter_m=float(np.linalg.norm(cc - C[:2])),
                dop_m_per_px={k: v[0] for k, v in dop.items()}, cond={k: v[1] for k, v in dop.items()},
                m_per_deg_tilt=tilt, m_per_m_map_rms=float(np.sqrt(np.mean(np.square(mp)))))


def prep():
    import d212_solve as S
    OUT = S.OUT; cal = json.load(open(OUT / 'cal_cache.json'))
    CB = json.load(open(OUT / 'calib_ban_co.json'))['k1k2']; K = np.array(CB['K']); D = np.array(CB['D']); F = K[0, 0]
    DELTA = json.load(open(OUT / 'final_d212_banco.json'))['DELTA']; S.KD = (K, D)
    t = np.radians(DELTA); X = np.array([[1, 0, 0], [0, np.cos(t), -np.sin(t)], [0, np.sin(t), np.cos(t)]])
    G = {}
    for nm in DAY:
        fr, uv, up, _ = S.load(nm, F, cal[nm]['OFF'], X); PW = np.array([S.world(nm)[k] for k in S.MAIN[nm]])
        sel = [fr[int(j)] for j in np.linspace(0, len(fr) - 1, NFR)]
        o = S.run(PW, F, sel, uv, up)
        G[nm] = dict(F=F, PW=PW.tolist(), H=S.H_TRUE[nm], yaw=o[:, 3].tolist(), up=[up[i].tolist() for i in sel])
    return G


if __name__ == '__main__':
    import d212_solve as S
    G = prep(); fld = json.load(open(S.OUT / 'final_d212_banco.json'))['sets']
    geo = {nm: geometry(nm, G[nm]) for nm in DAY}
    for nm, g in geo.items():
        print('%-7s H %.1f dist %s az_span %.0f do  R_ngoai %.0f m, camera cach duong tron ngoai tiep %.1f m | DOP m/px: de_xuat %.3f  co_dinh_H %.3f  P3P %.3f | m/do nghieng %s | m/m ban do %.2f' %
              (nm, g['H'], g['dist_m'], g['az_span_deg'], g['circumradius_m'], g['cam_to_circumcircle_m'], g['dop_m_per_px']['de_xuat_xyHyaw'],
               g['dop_m_per_px']['co_dinh_H_xyyaw'], g['dop_m_per_px']['P3P_6bac_tu_do'], np.round(g['m_per_deg_tilt'], 2), g['m_per_m_map_rms']), flush=True)
    jobs = [(nm, sc, G[nm], 1000 * a + 7 * b) for a, (sn, sc) in enumerate(SCEN.items()) for b, nm in enumerate(DAY)]
    keys = [(sn, nm) for sn in SCEN for nm in DAY]
    with Pool(min(22, len(jobs))) as pool: R = pool.map(trial_set, jobs)
    mc = {}
    for (sn, nm), (_, out, hs) in zip(keys, R):
        mc.setdefault(sn, {})[nm] = {k: dict(median=float(np.nanmedian(v)), p10=float(np.nanpercentile(v, 10)), p90=float(np.nanpercentile(v, 90)), samples=np.round(v, 3).tolist())
                                    for k, v in out.items()}
        mc[sn][nm]['de_xuat']['dH_mean'] = float(np.mean(hs))

    field = {nm: fld[nm]['results']['de_xuat']['median'] for nm in DAY}
    place = {}
    for m in (0, 0.5, 1, 1.5, 2, 3, 4):
        sn = 'thuc_te_map_%g' % m
        place[sn] = {nm: float(np.mean(np.array(mc[sn][nm]['de_xuat']['samples']) <= field[nm])) for nm in DAY}

        ll = 0
        for nm in DAY:
            s = np.array(mc[sn][nm]['de_xuat']['samples']); bw = 1.06 * s.std() * len(s) ** -0.2 + 1e-3
            ll += np.log(np.mean(np.exp(-0.5 * ((field[nm] - s) / bw) ** 2)) / bw + 1e-12)
        place[sn]['_loglik'] = float(ll)
    for sn in SCEN:
        print('%-18s' % sn, ' '.join('%s %.2f[%.2f-%.2f]/P3P %.1f' % (nm, v['de_xuat']['median'], v['de_xuat']['p10'], v['de_xuat']['p90'], v['P3P']['median'])
                                     for nm, v in mc[sn].items()), flush=True)
    print('thuc dia:', field)
    for sn, v in place.items(): print('phan vi thuc dia', sn, {k: round(x, 2) for k, x in v.items()})
    json.dump(dict(TRIALS=TRIALS, NFR=NFR, BASE=BASE, scenarios=SCEN, geometry=geo, mc=mc, field=field, field_percentile=place),
              open(S.OUT / 'montecarlo_d212.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
