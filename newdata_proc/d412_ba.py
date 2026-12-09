import json, numpy as np, cv2
import d212_landmarks as M
import d412_compass as Q
from d412_run import Rq, A, imu, K, Dd, FD


def build(key, n=40):
    folder, st, H, ks, Z = Q.VID[key]; C = np.r_[Q.enu(*Q.L['ST'][st], *Q.O), H]
    J = json.load(open(Q.OUT / key / 'homog.json')); t = np.load(Q.OUT / key / 'motion.npz')['t']; o, g = imu(folder); off = FD['calib'][key]['OFF']
    fr, uv, up = [], [], []
    for i, r in enumerate(J['tracks'].values()):
        if r is None or J['inliers'][i] < 40: continue
        p = np.array([r[k] for k in ks])
        if not np.all((p[:, 0] > 20) & (p[:, 0] < 1900) & (p[:, 1] > 20) & (p[:, 1] < 1060)): continue
        ti = t[i] + off
        if ti < max(o[0, 0], g[0, 0]) or ti > min(o[-1, 0], g[-1, 0]): continue
        if np.linalg.norm([np.interp(ti, g[:, 0], g[:, c]) for c in (1, 2, 3)]) > 0.6: continue
        q = np.array([np.interp(ti, o[:, 0], o[:, c]) for c in (1, 2, 3, 4)]); Rw = Rq(q / np.linalg.norm(q)) @ A
        fr.append(i); up.append(Rw.T @ [0, 0, 1.0]); uv.append(cv2.undistortPoints(p.reshape(-1, 1, 2), K, Dd).reshape(-1, 2))
    sel = np.linspace(0, len(fr) - 1, min(n, len(fr))).round().astype(int)
    return dict(v=key, C=C, fr=[fr[i] for i in sel], uv=np.array(uv)[sel], up=np.array(up)[sel], keys=ks), Z


M.F = float(K[0, 0]); res = {}
G = {k: Q.GM[k] for k in ('T1', 'T2', 'T3')}
V = {k: build(k)[0] for k in ('t3d6', 't4d6', 'd8')}
rng = np.random.default_rng(3)
for combo in (('t3d6', 'd8'), ('t4d6', 'd8'), ('t3d6', 't4d6', 'd8')):
    Vs = [V[k] for k in combo]; outs = []
    for tr in range(3):
        Pi = {k: G[k] + (rng.normal(0, 10, 2) if tr else 0) for k in G}
        outs.append(M.ba(Vs, Q.Z_PT, Pi, 0.0, imu=True))
    o = outs[0]; spread = max(np.hypot(*(oo['P'][k][:2] - o['P'][k][:2])) for oo in outs[1:] for k in G)
    e = M.err(o['P'], G); pr = M.pair_d(o['P'], list(G))
    shift = np.mean([o['P'][k][:2] - G[k] for k in G], axis=0)
    res['+'.join(combo)] = dict(P={k: np.round(o['P'][k][:2], 2).tolist() for k in G}, err=e, delta=round(float(o['delta']), 2), rms_px=round(o['rms_px'], 2), pair=pr, mean_shift_EN=np.round(shift, 2).tolist(), init_spread=round(float(spread), 3))
    print('%-16s sai so vs gmap %s | δ %+.2f° | rms %.1f px | cap %s | dich TB (E,N) %s | lech khoi tao %.3f m' % ('+'.join(combo), e, o['delta'], o['rms_px'], pr, np.round(shift, 2), spread))

V['t4d6']['C'] = V['t4d6']['C'] + [0, 0, 0.6]
o = M.ba([V['t3d6'], V['t4d6'], V['d8']], Q.Z_PT, G, 0.0, imu=True); res['3 diem, H4=18.1'] = dict(err=M.err(o['P'], G), delta=round(float(o['delta']), 2))
print('3 diem dung, H tang4 = 18.1:', M.err(o['P'], G), 'δ %+.2f' % o['delta'])
json.dump(res, open(Q.OUT / 'ba_multistand.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
