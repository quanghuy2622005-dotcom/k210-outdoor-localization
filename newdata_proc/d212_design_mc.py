import numpy as np, sys
import d212_landmarks as M, d212_inverse_study as S
from common import enu, Z_PT, OLD_STAND, Rz
rng = np.random.default_rng(7); ks = ['T1', 'T2', 'T3']; F = M.F
P = np.array([np.r_[S.GM[k], Z_PT] for k in ks]); cen = P.mean(0); G = {k: P[i, :2] for i, k in enumerate(ks)}
st = dict(D6=M.center('t3d6'), D8=M.center('d8'), OLD=np.r_[enu(*OLD_STAND, *M.O), 16.85])
def noisy(name, Ct, sig):
    from scipy.spatial.transform import Rotation as Rot
    R = S.cam_true(Ct, cen, rng.normal(0, 2)); V = S.synth(name, Ct, P, R, ks)
    V['uv'] = V['uv'] + rng.normal(0, sig['px'] / F, V['uv'].shape)
    b = np.radians(rng.normal(0, sig['tilt'], 2)); V['up'] = (Rot.from_rotvec([b[0], 0, b[1]]).as_matrix() @ V['up'][0])[None]
    V['C'] = Ct + np.r_[rng.normal(0, sig['xy'], 2), rng.normal(0, sig['H'])]; V['Rtrue'] = R; return V
def compass(V, Ct, sig_yaw):
    R = Rz(np.radians(rng.normal(0, sig_yaw))) @ V['Rtrue']

    R0 = M.R0(V['up'][0], 0.0); psi = np.arctan2(*(R @ R0.T)[[1, 0], 0]); Rw = Rz(psi) @ R0
    r = (Rw @ np.c_[V['uv'][0], np.ones(3)].T).T; return M.hit(V['C'], r, Z_PT)
levels = {'hien tai (gmap σ1 m, H σ0.3, nghieng σ0.3°)': dict(xy=1.0, H=0.3, tilt=0.3, px=2.0),
          'RTK diem dung + H σ0.05, nghieng σ0.3°': dict(xy=0.05, H=0.05, tilt=0.3, px=2.0),
          'RTK + nghieng σ0.1°': dict(xy=0.05, H=0.05, tilt=0.1, px=2.0)}
n = int(sys.argv[1]) if len(sys.argv) > 1 else 200
for lv, sig in levels.items():
    print('--', lv)
    for cname, sts in (('D6 + OLD (giao 95-133°)', ['D6', 'OLD']), ('D6 + D8 + OLD', ['D6', 'D8', 'OLD']), ('OLD mot minh + 1 moc tham chieu', ['OLD'])):
        e = []
        for t in range(n):
            Vs = [noisy('%s%d' % (s, t), st[s], sig) for s in sts]
            if len(Vs) == 1:
                Gr = {k: G[k] + rng.normal(0, 1.0, 2) for k in ks}; r = M.m1(Vs[0], Z_PT, Gr, 0.0)['T1']; e += [np.hypot(*(r[k] - G[k])) for k in ('T2', 'T3')]
            else:
                o = M.ba(Vs, Z_PT, {k: G[k] + rng.normal(0, 3, 2) for k in ks}, 0.0, imu=True); e += [np.hypot(*(o['P'][k][:2] - G[k])) for k in ks]
        e = np.array(e); print('   %-34s trung vi %.2f m p90 %.2f m <1m %d%%' % (cname, np.median(e), np.percentile(e, 90), 100 * np.mean(e < 1)))
    for sy in (2.0, 5.0, 10.0):
        e = []
        for t in range(n):
            V = noisy('c%d' % t, st['D6'], sig); Q = compass(V, st['D6'], sy); e += [np.hypot(*(Q[i] - P[i, :2])) for i in range(3)]
        e = np.array(e); print('   D6 + la ban σψ %4.1f°%17s trung vi %.2f m p90 %.2f m <1m %d%%' % (sy, '', np.median(e), np.percentile(e, 90), 100 * np.mean(e < 1)))
