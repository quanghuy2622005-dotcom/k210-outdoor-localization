import sys, json, types
import numpy as np


def _undistort(pts, K, D):
    p = np.asarray(pts, float).reshape(-1, 2); K = np.asarray(K); d = np.r_[np.ravel(D), np.zeros(5)][:5]
    x0 = (p - K[:2, 2]) / [K[0, 0], K[1, 1]]; x = x0.copy()
    for _ in range(20):
        r2 = (x ** 2).sum(1); rad = 1 + d[0] * r2 + d[1] * r2 ** 2 + d[4] * r2 ** 3
        dx = np.c_[2 * d[2] * x[:, 0] * x[:, 1] + d[3] * (r2 + 2 * x[:, 0] ** 2), d[2] * (r2 + 2 * x[:, 1] ** 2) + 2 * d[3] * x[:, 0] * x[:, 1]]
        x = (x0 - dx) / rad[:, None]
    return x.reshape(-1, 1, 2)


try:
    import cv2
except ImportError:
    cv2 = types.ModuleType('cv2'); cv2.undistortPoints = _undistort
    cv2.__getattr__ = lambda n: (_ for _ in ()).throw(AttributeError('cv2 gia lap: ' + n)); sys.modules['cv2'] = cv2

from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
import d212_solve as S
from d212_world import ST, H_TRUE, L
from common import enu, Z_PT, Rz, level_rot

OUT = S.OUT
cal = json.load(open(OUT / 'cal_cache.json')); CB = json.load(open(OUT / 'calib_ban_co.json'))['k1k2']
K = np.array(CB['K']); D = np.array(CB['D']); F = K[0, 0]; S.KD = (K, D)
DELTA_MAP = json.load(open(OUT / 'final_d212_banco.json'))['DELTA']
O = L['ST']['t46']
NSUB = 40
GROUPS = {
    'C (chau cay)': dict(vids=['t3d6', 't4d6', 'd8'], Z=Z_PT, gmap={k: enu(*v, *O) for k, v in zip(('T1', 'T2', 'T3'), L['NEWT'])}),
    'B (cay trong bon)': dict(vids=['t4d6xd', 'd8xd'], Z=0.0, gmap={k: enu(*v, *O) for k, v in L['XD_GMAP'].items()},
                              gnss={k: enu(*v, *O) for k, v in L['XD'].items()}),
}
NAME = dict(c2='C2T2', t3d6='D6T3', t4d6='D6T4', t4d6xd='D6T4', d8='D8T4', d8xd='D8T4')
LMK = dict(T1='C1', T2='C2', T3='C3', cay1='B1', cay2='B2', cay3='B3')


def Rx(d):
    t = np.radians(d); c, s = np.cos(t), np.sin(t); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def center(v):
    return np.r_[enu(*ST[v], *O), H_TRUE[v]]


def load(v):
    fr, uv, up, _ = S.load(v, F, cal[v]['OFF'], np.eye(3))
    sel = np.linspace(0, len(fr) - 1, min(NSUB, len(fr))).round().astype(int)
    fr = [fr[i] for i in sel]
    return dict(v=v, C=center(v), fr=fr, uv=np.array([uv[i] for i in fr]), up=np.array([up[i] for i in fr]), keys=S.MAIN[v])


def R0(up, delta):
    u = Rx(delta) @ up; return level_rot(u / np.linalg.norm(u))


def rays(Vd, delta, yaw=None):
    out = []
    for j in range(len(Vd['fr'])):
        Rw = R0(Vd['up'][j], delta)
        if yaw is not None: Rw = Rz(yaw[j]) @ Rw
        out.append((Rw @ np.c_[Vd['uv'][j], np.ones(3)].T).T)
    return np.array(out)


def hit(C, r, Z):
    s = (Z - C[2]) / r[..., 2]; return C[:2] + s[..., None] * r[..., :2]


def ang(a): return np.arctan2(a[..., 1], a[..., 0])


def m1(Vd, Z, G, delta):
    R = rays(Vd, delta); C = Vd['C']; ks = Vd['keys']; res = {}
    for a, ref in enumerate(ks):
        yaw = ang(G[ref] - C[:2]) - ang(R[:, a, :2])
        Rr = np.einsum('fij,fkj->fki', np.array([Rz(y) for y in yaw]), R)
        P = hit(C, Rr, Z); res[ref] = {k: np.median(P[:, b], axis=0) for b, k in enumerate(ks) if k != ref}
    return res


def m2(Vd, Z, G, delta):
    R = rays(Vd, delta); C = Vd['C']; ks = Vd['keys']; P0 = hit(C, R, Z) - C[:2]
    T = np.array([G[k] - C[:2] for k in ks]); out = []
    for q in P0:
        y = np.arctan2(np.sum(q[:, 0] * T[:, 1] - q[:, 1] * T[:, 0]), np.sum(q[:, 0] * T[:, 0] + q[:, 1] * T[:, 1]))
        out.append((Rz(y)[:2, :2] @ q.T).T + C[:2])
    out = np.median(np.array(out), axis=0); return {k: out[b] for b, k in enumerate(ks)}


def ba(Vs, Z, P_init, delta0, imu=True, z_free=False, fix_delta=False, rot_init=None):
    ks = Vs[0]['keys']; nl = len(ks); npl = 3 if z_free else 2
    x0 = [np.array([P_init[k] if not z_free else np.r_[P_init[k], Z] for k in ks]).ravel()]
    if imu and not fix_delta: x0.append([delta0])
    for Vd in Vs:
        if imu:
            R = rays(Vd, delta0); q = hit(Vd['C'], R, Z) - Vd['C'][:2]; T = np.array([P_init[k] - Vd['C'][:2] for k in ks])
            x0.append([np.arctan2(np.sum(p[:, 0] * T[:, 1] - p[:, 1] * T[:, 0]), np.sum(p[:, 0] * T[:, 0] + p[:, 1] * T[:, 1])) for p in q])
        else:
            x0.append(np.ravel(rot_init[Vd['v']]))
    x0 = np.concatenate([np.ravel(a) for a in x0])

    def unpack(x):
        i = nl * npl; P = x[:i].reshape(nl, npl)
        P = np.c_[P, np.full(nl, Z)] if not z_free else P
        if imu and not fix_delta: d = x[i]; i += 1
        else: d = delta0
        per = []
        for Vd in Vs:
            n = len(Vd['fr']) * (1 if imu else 3); per.append(x[i:i + n]); i += n
        return P, d, per

    def res(x):
        P, d, per = unpack(x); r = []
        for Vd, p in zip(Vs, per):
            if imu: Rw = [Rz(y) @ R0(u, d) for y, u in zip(p, Vd['up'])]
            else: Rw = Rot.from_rotvec(p.reshape(-1, 3)).as_matrix()
            for j, R in enumerate(Rw):
                dc = (P - Vd['C']) @ R
                r.append(F * (dc[:, :2] / dc[:, 2:3] - Vd['uv'][j]))
        return np.concatenate([a.ravel() for a in r])

    sol = least_squares(res, x0, method='trf', x_scale='jac', max_nfev=400)
    P, d, per = unpack(sol.x); J = sol.jac; dof = max(len(sol.fun) - len(sol.x), 1)
    s2 = 2 * sol.cost / dof
    try:
        cov = np.linalg.pinv(J.T @ J) * s2; sig = np.sqrt(np.diag(cov)[:nl * npl]).reshape(nl, npl)
    except Exception:
        sig = np.full((nl, npl), np.nan)
    rot = {Vd['v']: (Rot.from_matrix([Rz(y) @ R0(u, d) for y, u in zip(p, Vd['up'])]).as_rotvec() if imu else p.reshape(-1, 3))
           for Vd, p in zip(Vs, per)}
    return dict(P={k: P[b] for b, k in enumerate(ks)}, delta=d, rms_px=float(np.sqrt(np.mean(sol.fun ** 2))), sig=sig, rot=rot)


def err(P, G):
    return {LMK[k]: round(float(np.hypot(*(np.asarray(P[k])[:2] - G[k]))), 2) for k in P}


def pair_d(P, ks):
    return {'%s-%s' % (LMK[a], LMK[b]): round(float(np.hypot(*(np.asarray(P[a])[:2] - np.asarray(P[b])[:2]))), 2)
            for i, a in enumerate(ks) for b in ks[i + 1:]}


if __name__ == '__main__':
    rng = np.random.default_rng(0); OUTJ = {}
    for gname, g in GROUPS.items():
        Gm = g['gmap']; Z = g['Z']; Vs = [load(v) for v in g['vids']]; ks = Vs[0]['keys']; R = OUTJ[gname] = {}
        print('\n==== nhom moc', gname, '| video', [NAME[v] + '(%s, H %.2f, %d khung)' % (v, H_TRUE[v], len(Vd['fr'])) for v, Vd in zip(g['vids'], Vs)])
        print('khoang cach giua moc theo gmap:', pair_d(Gm, ks))
        for delta, lab in ((DELTA_MAP, 'δ=%.2f (ban co)' % DELTA_MAP), (0.0, 'δ=0')):
            for Vd in Vs:
                r1 = m1(Vd, Z, Gm, delta); e1 = {LMK[ref]: err(v, Gm) for ref, v in r1.items()}
                e2 = err(m2(Vd, Z, Gm, delta), Gm)
                R.setdefault('M1', {})['%s %s' % (Vd['v'], lab)] = e1; R.setdefault('M2', {})['%s %s' % (Vd['v'], lab)] = e2
                print('  M1 1 video %-7s %s  sai so vs gmap (moc tham chieu -> cac moc con lai):' % (NAME[Vd['v']] + '/' + Vd['v'], lab), e1)
                print('  M2 1 video %-7s %s  xoay khop 3 moc gmap, sai so tung moc:' % (NAME[Vd['v']] + '/' + Vd['v'], lab), e2)

        for z_free in (False, True):
            outs = []
            for trial in range(3):
                Pi = {k: Gm[k] + (rng.normal(0, 10, 2) if trial else 0) for k in ks}
                outs.append(ba(Vs, Z, Pi, DELTA_MAP, imu=True, z_free=z_free))
            o = outs[0]; spread = max(np.hypot(*(oo['P'][k][:2] - o['P'][k][:2])) for oo in outs[1:] for k in ks)
            lab = 'M3 BA IMU %s' % ('z tu do' if z_free else 'z=%.1f' % Z)
            R[lab] = dict(err=err(o['P'], Gm), delta=round(float(o['delta']), 2), rms_px=round(o['rms_px'], 2), sigma_m=o['sig'].round(2).tolist(),
                          P={LMK[k]: np.round(v, 2).tolist() for k, v in o['P'].items()}, pair=pair_d(o['P'], ks), init_spread_m=round(float(spread), 3))
            print('  %s: sai so vs gmap %s | δ %.2f° | rms %.1f px | σ(BA) %s | lech giua cac lan khoi tao %.3f m' % (lab, R[lab]['err'], o['delta'], o['rms_px'], o['sig'].round(2).tolist(), spread))
            print('     khoang cach giua moc:', R[lab]['pair'], ' Z:', {LMK[k]: round(float(v[2]), 2) for k, v in o['P'].items()} if z_free else '')
            if 'gnss' in g: print('     so voi GNSS:', err(o['P'], g['gnss']), '| gmap vs GNSS:', err(Gm, g['gnss']))

        if len(Vs) == 3:
            for pair in ((0, 2), (1, 2), (0, 1)):
                Vp = [Vs[i] for i in pair]; o = ba(Vp, Z, Gm, DELTA_MAP, imu=True)
                lab = 'M3 BA IMU cap %s+%s' % (Vp[0]['v'], Vp[1]['v'])
                R[lab] = dict(err=err(o['P'], Gm), delta=round(float(o['delta']), 2), sigma_m=o['sig'].round(2).tolist())
                print('  %s: sai so vs gmap %s | δ %.2f | σ %s' % (lab, R[lab]['err'], o['delta'], o['sig'].round(2).tolist()))

        o3 = ba(Vs, Z, Gm, DELTA_MAP, imu=True)
        for z_free in ((False, True) if len(Vs) == 3 else (False,)):
            outs = []
            for trial in range(3):
                Pi = {k: Gm[k] + (rng.normal(0, 10, 2) if trial else 0) for k in ks}
                outs.append(ba(Vs, Z, Pi, 0.0, imu=False, z_free=z_free, rot_init=o3['rot']))
            o = outs[0]; spread = max(np.hypot(*(oo['P'][k][:2] - o['P'][k][:2])) for oo in outs[1:] for k in ks)
            lab = 'M4 BA khong IMU %s' % ('z tu do' if z_free else 'z=%.1f' % Z)
            R[lab] = dict(err=err(o['P'], Gm), rms_px=round(o['rms_px'], 2), sigma_m=o['sig'].round(2).tolist(), pair=pair_d(o['P'], ks), init_spread_m=round(float(spread), 3))
            print('  %s: sai so vs gmap %s | rms %.1f px | σ %s | lech khoi tao %.3f m' % (lab, R[lab]['err'], o['rms_px'], o['sig'].round(2).tolist(), spread))
    json.dump(OUTJ, open(OUT / 'landmarks_inverse.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
