import json, sys
import numpy as np
from scipy.optimize import least_squares, minimize_scalar
from scipy.spatial.transform import Rotation as Rot
import d212_landmarks as M
from d212_world import xd_points
from common import enu, Z_PT, Rz, level_rot

O = M.O; L = M.L; F = M.F; OUT = M.OUT; RES = {}
LMK = dict(M.LMK, cot1='Đ1', cot2='Đ2', cot4='Đ3')
GM = {**M.GROUPS['C (chau cay)']['gmap'], **M.GROUPS['B (cay trong bon)']['gmap'], **{k: enu(*L['POLES_GMAP'][k], *O) for k in ('cot1', 'cot2', 'cot4')}}
XDG = xd_points(*O)[0]
GN = {**{k: v[:2] for k, v in XDG.items()}, **{k: enu(*L['POLES'][k], *O) for k in ('cot1', 'cot2', 'cot4')}}
ZL = dict(T1=Z_PT, T2=Z_PT, T3=Z_PT, cay1=0.0, cay2=0.0, cay3=0.0, cot1=0.0, cot2=0.0, cot4=0.0)


def pairs(P, ks): return {'%s-%s' % (LMK[a], LMK[b]): float(np.hypot(*(np.asarray(P[a])[:2] - np.asarray(P[b])[:2]))) for i, a in enumerate(ks) for b in ks[i + 1:]}


def cam_true(C, target, roll_deg=0.0):
    f = target - C; f /= np.linalg.norm(f); x = np.cross(f, [0, 0, 1.0]); x /= np.linalg.norm(x); y = np.cross(f, x)
    R = np.c_[x, y, f]
    return R @ Rot.from_rotvec([0, 0, np.radians(roll_deg)]).as_matrix()


def synth(name, C, P, R, keys):
    d = (P - C) @ R; up = R.T @ np.array([0, 0, 1.0])
    return dict(v=name, C=np.asarray(C, float), fr=[0], uv=(d[:, :2] / d[:, 2:3])[None], up=up[None], keys=keys)


def jac_rank(cams, P, mode, z_free=False, delta=False, known=()):
    nl = len(P); unk = [i for i in range(nl) if i not in known]; npl = 3 if z_free else 2

    def res(x):
        Pk = P.copy(); j = 0
        for i in unk: Pk[i, :npl] = x[j:j + npl]; j += npl
        d0 = 0.0
        if delta: d0 = x[j]; j += 1
        r = []
        for C, R in cams:
            if mode == 'grav':
                up = Rot.from_rotvec([np.radians(d0), 0, 0]).as_matrix() @ (R.T @ [0, 0, 1.0])
                R0 = level_rot(up / np.linalg.norm(up)); psi0 = np.arctan2(*(R @ R0.T)[[1, 0], 0])
                Rw = Rz(psi0 + x[j]) @ R0; j += 1
            elif mode == 'free': Rw = R @ Rot.from_rotvec(x[j:j + 3]).as_matrix(); j += 3
            else: Rw = R
            d = (Pk - C) @ Rw; r.append(F * d[:, :2] / d[:, 2:3])
        return np.concatenate([a.ravel() for a in r])
    n = len(unk) * npl + (1 if delta else 0) + len(cams) * {'grav': 1, 'free': 3, 'pose': 0}[mode]
    x0 = np.zeros(n); j = 0
    for i in unk: x0[j:j + npl] = P[i, :npl]; j += npl
    eps = 1e-6; f0 = res(x0); J = np.array([(res(x0 + eps * e) - f0) / eps for e in np.eye(n)]).T
    s = np.linalg.svd(J, compute_uv=False); rk = int(np.sum(s > s[0] * 1e-9))
    return dict(an=n, phuong_trinh=len(f0), hang=rk, thieu=n - rk, s_min=float(s[rk - 1]), s_max=float(s[0]))


def part1():
    P = np.array([np.r_[GM[k], Z_PT] for k in ('T1', 'T2', 'T3')]); cen = P.mean(0)
    C6a, C6b, C8 = M.center('t3d6'), M.center('t4d6'), M.center('d8')
    cam = lambda C, yaw=0: (C, cam_true(C, cen + [yaw * 10, 0, 0]))
    rot = [cam(C6a, s) for s in (-1, 0, 1)]
    Cx = np.r_[cen[:2] + Rz(np.pi / 2)[:2, :2] @ (C6a[:2] - cen[:2]), 13.0]
    cases = {
        'A  biet du tu the (K, R, C) + mat phang': ([cam(C6a)], 'pose', {}),
        'B  1 diem dung, IMU trong luc, chua biet ψ': ([cam(C6a)], 'grav', {}),
        'B+ 1 diem dung, IMU, ψ, + 1 moc tham chieu da biet': ([cam(C6a)], 'grav', dict(known=(0,))),
        'C  1 tam, 3 khung quay, IMU (ψ moi khung)': (rot, 'grav', {}),
        'C- 1 tam, 3 khung quay, KHONG IMU': (rot, 'free', {}),
        'D1 D6 H13 + D6 H17.5 (cung E,N), IMU, + δ chung': ([cam(C6a), cam(C6b)], 'grav', dict(delta=True)),
        'D2 D6 + D8, IMU, + δ chung': ([cam(C6a), cam(C8)], 'grav', dict(delta=True)),
        'D3 D6 + D8, KHONG IMU, moc tren mat phang': ([cam(C6a), cam(C8)], 'free', {}),
        'D4 D6H13 + D6H17.5 + D8, KHONG IMU, z moc tu do': ([cam(C6a), cam(C6b), cam(C8)], 'free', dict(z_free=True)),
        'D5 D6 + diem dung gia dinh ben kia (giao ~90°), IMU, + δ': ([cam(C6a), cam(Cx)], 'grav', dict(delta=True)),
        'F  1 diem dung, IMU, z moc tu do (khong gia thiet mat dat)': ([cam(C6a)], 'grav', dict(z_free=True)),
    }
    out = {}
    print('\n=== PHAN 1: tinh xac dinh (hinh hoc that, quan sat mo phong) ===')
    for k, (cams, mode, kw) in cases.items():
        r = jac_rank([(np.asarray(C, float), R) for C, R in cams], P.copy(), mode, **kw); out[k] = r
        print('%-62s an %2d  pt %2d  hang %2d  thieu %d  s_min %.3g' % (k, r['an'], r['phuong_trinh'], r['hang'], r['thieu'], r['s_min']))
    RES['phan1'] = out; return Cx


def shape(Vd, delta, Z, H=None):
    C = Vd['C'].copy()
    if H is not None: C[2] = H
    R = M.rays(Vd, delta); P = M.hit(C, R, Z)
    ks = Vd['keys']; dd = {}; rg = {}
    for i, a in enumerate(ks):
        rg[LMK[a]] = (float(np.median(np.hypot(*(P[:, i] - C[:2]).T))), float(np.std(np.hypot(*(P[:, i] - C[:2]).T))))
        for b_, b in enumerate(ks[i + 1:], i + 1):
            x = np.hypot(*(P[:, i] - P[:, b_]).T); dd['%s-%s' % (LMK[a], LMK[b])] = (float(np.median(x)), float(np.std(x)))
    return dd, rg


def part2():
    print('\n=== PHAN 2: du lieu THAT, khong dung toa do moc ===')
    V = {v: M.load(v) for v in ('t3d6', 't4d6', 'd8', 't4d6xd', 'd8xd', 'c2')}
    out = {}

    def cost(d):
        a = shape(V['t3d6'], d, Z_PT)[1]; b = shape(V['t4d6'], d, Z_PT)[1]
        return sum((a[k][0] - b[k][0]) ** 2 for k in a)
    r = minimize_scalar(cost, bounds=(-3, 3), method='bounded'); dmf = float(r.x)
    a, b = shape(V['t3d6'], dmf, Z_PT)[1], shape(V['t4d6'], dmf, Z_PT)[1]
    print('δ khong ban do (D6T3 vs D6T4 cung tam xa): %.2f°  | tam xa D6T3 %s | D6T4 %s' % (dmf, {k: round(v[0], 1) for k, v in a.items()}, {k: round(v[0], 1) for k, v in b.items()}))

    sens = {}
    for dh3, dh4 in ((0.3, 0), (0, 0.3), (0.3, 0.3)):
        c = lambda d: sum((shape(V['t3d6'], d, Z_PT, 13 + dh3)[1][k][0] - shape(V['t4d6'], d, Z_PT, 17.5 + dh4)[1][k][0]) ** 2 for k in a)
        sens['H3%+.1f H4%+.1f' % (dh3, dh4)] = round(float(minimize_scalar(c, bounds=(-3, 3), method='bounded').x), 2)
    print('   do nhay δ_mf theo sai so do cao:', sens)
    out['delta_map_free'] = dict(delta=round(dmf, 2), sens=sens, delta_ban_co_co_dung_ban_do=M.DELTA_MAP)

    refs = {}
    for v in V:
        ks = V[v]['keys']; refs[v] = dict(gmap=pairs(GM, ks), gnss=pairs(GN, ks) if ks[0] in GN else None)
    tab = {}
    for v, Vd in V.items():
        Z = ZL[Vd['keys'][0]]; row = {}
        for lab, d in (('δ=0', 0.0), ('δ_mf=%.2f' % dmf, dmf), ('δ_banco=%.2f (ro ri ban do)' % M.DELTA_MAP, M.DELTA_MAP)):
            dd, rg = shape(Vd, d, Z); row[lab] = dict(pair={k: round(x[0], 2) for k, x in dd.items()}, pair_std={k: round(x[1], 2) for k, x in dd.items()},
                                                      range={k: round(x[0], 1) for k, x in rg.items()})
        gm_rg = {LMK[k]: round(float(np.hypot(*(GM[k] - Vd['C'][:2]))), 1) for k in Vd['keys']}
        tab[v] = dict(H=float(Vd['C'][2]), shape=row, ref=refs[v], range_gmap=gm_rg)
        print('\n%s (%s, H %.2f)  tam xa gmap %s' % (M.NAME.get(v, v), v, Vd['C'][2], gm_rg))
        print('   khoang cach cap  gmap:', {k: round(x, 2) for k, x in refs[v]['gmap'].items()}, ' GNSS:', {k: round(x, 2) for k, x in refs[v]['gnss'].items()} if refs[v]['gnss'] else '-')
        for lab, x in row.items(): print('   %-30s cap %s  (std khung %s)  tam xa %s' % (lab, x['pair'], x['pair_std'], x['range']))
    out['shape'] = tab

    RES['phan2'] = out; return V, dmf


def part3(Cx, dmf, n=300, seed=1):
    print('\n=== PHAN 3: Monte Carlo (MO PHONG tren hinh hoc that, khong phai ket qua thuc nghiem) ===')
    rng = np.random.default_rng(seed); ks = ['T1', 'T2', 'T3']
    P = np.array([np.r_[GM[k], Z_PT] for k in ks]); cen = P.mean(0)
    st = dict(D6H13=M.center('t3d6'), D6H17=M.center('t4d6'), D8=M.center('d8'), X90=Cx)

    def noisy(name, Ct, sig):
        R = cam_true(Ct, cen, rng.normal(0, 2)); V = synth(name, Ct, P, R, ks)
        V['uv'] = V['uv'] + rng.normal(0, sig['px'] / F, V['uv'].shape)
        b = np.radians(rng.normal(0, sig['tilt'], 2)); V['up'] = (Rot.from_rotvec([b[0], 0, b[1]]).as_matrix() @ V['up'][0])[None]
        V['C'] = Ct + np.r_[rng.normal(0, sig['xy'], 2), rng.normal(0, sig['H'])]
        return V
    G = {k: P[i, :2] for i, k in enumerate(ks)}
    configs = {
        'S1 1 diem dung D6H13 + 1 moc tham chieu (σ ban do 1 m)': (['D6H13'], 'ref'),
        'S2 D6H13 + D8 (giao ~21°), khong ban do': (['D6H13', 'D8'], 'ba'),
        'S3 D6H13 + D6H17 + D8, khong ban do': (['D6H13', 'D6H17', 'D8'], 'ba'),
        'S4 D6H13 + diem dung ben kia ho (giao ~90°), khong ban do': (['D6H13', 'X90'], 'ba'),
    }
    levels = {'hien tai (diem dung gmap σ1 m, H σ0.3 m, nghieng σ0.3°, 2 px)': dict(xy=1.0, H=0.3, tilt=0.3, px=2.0),
              'diem dung RTK (σ5 cm, H σ5 cm), nghieng σ0.3°': dict(xy=0.05, H=0.05, tilt=0.3, px=2.0),
              'RTK + nghieng σ0.1° (δ hieu chuan tot)': dict(xy=0.05, H=0.05, tilt=0.1, px=2.0)}
    out = {}
    for lv, sig in levels.items():
        print('-- muc nhieu:', lv)
        for cname, (sts, meth) in configs.items():
            e = []
            for t in range(n):
                Vs = [noisy('%s_%d' % (s, t), st[s], sig) for s in sts]
                if meth == 'ref':
                    Gr = {k: G[k] + rng.normal(0, 1.0, 2) for k in ks}
                    r = M.m1(Vs[0], Z_PT, Gr, 0.0)['T1']; e += [np.hypot(*(r[k] - G[k])) for k in ('T2', 'T3')]
                else:
                    o = M.ba(Vs, Z_PT, {k: G[k] + rng.normal(0, 3, 2) for k in ks}, 0.0, imu=True)
                    e += [np.hypot(*(o['P'][k][:2] - G[k])) for k in ks]
            e = np.array(e); out.setdefault(lv, {})[cname] = dict(median=round(float(np.median(e)), 2), p90=round(float(np.percentile(e, 90)), 2), ty_le_duoi_1m=round(float(np.mean(e < 1)), 2))
            print('   %-60s trung vi %.2f m  p90 %.2f m  <1 m: %d%%' % (cname, np.median(e), np.percentile(e, 90), 100 * np.mean(e < 1)))
    RES['phan3_mo_phong'] = out


if __name__ == '__main__':
    Cx = part1()
    V, dmf = part2()
    part3(Cx, dmf, n=int(sys.argv[1]) if len(sys.argv) > 1 else 300)
    json.dump(RES, open(OUT / 'inverse_study.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
