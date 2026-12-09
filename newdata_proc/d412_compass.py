import json
from pathlib import Path
import numpy as np, pandas as pd, cv2
HERE = Path(__file__).resolve().parent; OUT = HERE / 'd412'
import sys; sys.path.insert(0, str(HERE))
from common import enu, Z_PT
from d412_run import Rq, A, imu, K, Dd, FD, L, O
from d212_world import xd_points
VID = {'t3d6': ('d6t3', 't46', 13.0, ['T1', 'T2', 'T3'], Z_PT), 't4d6': ('d6t4', 't46', 17.5, ['T1', 'T2', 'T3'], Z_PT),
       'd8': ('d8t4', 'd8', 14.75, ['T1', 'T2', 'T3'], Z_PT), 't4d6xd': ('d6t4xd', 't46', 17.5, ['cay1', 'cay2', 'cay3'], 0.0)}
LMK = dict(T1='C1', T2='C2', T3='C3', cay1='B1', cay2='B2', cay3='B3')
GM = {**{k: enu(*t, *O) for k, t in zip(('T1', 'T2', 'T3'), L['NEWT'])}, **{k: enu(*v, *O) for k, v in L['XD_GMAP'].items()}}
GN = {k: v[:2] for k, v in xd_points(*O)[0].items()}
W, H_ = 1920, 1080; MARG = 20


def per_video(key):
    folder, st, H, ks, Z = VID[key]; C = np.r_[enu(*L['ST'][st], *O), H]
    J = json.load(open(OUT / key / 'homog.json')); t = np.load(OUT / key / 'motion.npz')['t']
    o, g = imu(folder); off = FD['calib'][key]['OFF']; out = []
    for i, r in enumerate(J['tracks'].values()):
        if r is None or J['inliers'][i] < 40: continue
        p = np.array([r[k] for k in ks])
        if not np.all((p[:, 0] > MARG) & (p[:, 0] < W - MARG) & (p[:, 1] > MARG) & (p[:, 1] < H_ - MARG)): continue
        ti = t[i] + off
        if ti < max(o[0, 0], g[0, 0]) or ti > min(o[-1, 0], g[-1, 0]): continue
        if np.linalg.norm([np.interp(ti, g[:, 0], g[:, c]) for c in (1, 2, 3)]) > 0.6: continue
        q = np.array([np.interp(ti, o[:, 0], o[:, c]) for c in (1, 2, 3, 4)]); Rw = Rq(q / np.linalg.norm(q)) @ A
        uv = cv2.undistortPoints(p.reshape(-1, 1, 2), K, Dd).reshape(-1, 2); rays = (Rw @ np.c_[uv, np.ones(3)].T).T
        if np.any(rays[:, 2] >= 0): continue
        s = (Z - H) / rays[:, 2]; out.append(dict(i=i, P=C[:2] + s[:, None] * rays[:, :2], az=np.arctan2(rays[:, 0], rays[:, 1])))
    P = np.array([x['P'] for x in out]); AZ = np.array([x['az'] for x in out])
    return dict(C=C, ks=ks, P=P, AZ=AZ, n=len(out))


def report(key, R):
    C, ks = R['C'], R['ks']; med = np.median(R['P'], axis=0); res = {}
    for j, k in enumerate(ks):
        G = GM[k]; a, b = med[j] - C[:2], G - C[:2]
        dpsi = np.degrees(np.arctan2(b[0] * a[1] - b[1] * a[0], a @ b))
        res[LMK[k]] = dict(E=round(float(med[j, 0]), 2), N=round(float(med[j, 1]), 2), err_gmap=round(float(np.hypot(*(med[j] - G))), 2),
                           d_phuongvi_deg=round(float(-dpsi), 2), d_tamxa=round(float(np.hypot(*a) - np.hypot(*b)), 2),
                           std_khung=np.round(R['P'][:, j].std(0), 2).tolist(), err_gnss=round(float(np.hypot(*(med[j] - GN[k]))), 2) if k in GN else None)
    pairs = {'%s-%s' % (LMK[a], LMK[b]): (round(float(np.median(np.hypot(*(R['P'][:, i] - R['P'][:, j]).T))), 2), round(float(np.hypot(*(GM[a] - GM[b]))), 2))
             for i, a in enumerate(ks) for j, b in enumerate(ks) if j > i}
    yaw_bias = float(np.mean([v['d_phuongvi_deg'] for v in res.values()]))
    return res, pairs, yaw_bias


def bearing_intersect(R1, R2):
    out = {}
    for j, k in enumerate(R1['ks']):
        a1 = np.median(R1['AZ'][:, j]); a2 = np.median(R2['AZ'][:, j])
        d1 = np.array([np.sin(a1), np.cos(a1)]); d2 = np.array([np.sin(a2), np.cos(a2)])
        M = np.c_[d1, -d2]; s = np.linalg.solve(M, R2['C'][:2] - R1['C'][:2]); P = R1['C'][:2] + s[0] * d1
        gam = np.degrees(np.arccos(abs(d1 @ d2)))
        out[LMK[k]] = dict(E=round(float(P[0]), 2), N=round(float(P[1]), 2), err_gmap=round(float(np.hypot(*(P - GM[k]))), 2), goc_giao=round(float(gam), 1))
    return out


if __name__ == '__main__':
    RES = {}; Rs = {}
    for key in VID:
        R = per_video(key); Rs[key] = R
        res, pairs, yb = report(key, R); RES[key] = dict(n=R['n'], landmarks=res, pairs_est_vs_gmap=pairs, yaw_bias_deg=round(yb, 2))
        print('\n%s (%d khung)  lech phuong vi la ban TB %+.2f°' % (key, R['n'], yb))
        for k, v in res.items(): print('   %s: sai so vs gmap %.2f m | lech phuong vi %+.2f° | lech tam xa %+.2f m | std khung %s%s' % (k, v['err_gmap'], v['d_phuongvi_deg'], v['d_tamxa'], v['std_khung'], (' | vs GNSS %.2f' % v['err_gnss']) if v['err_gnss'] is not None else ''))
        print('   khoang cach cap (uoc luong, gmap):', pairs)
    for a, b in (('t3d6', 'd8'), ('t4d6', 'd8')):
        bi = bearing_intersect(Rs[a], Rs[b]); RES['A2_%s+%s' % (a, b)] = bi; print('\nA2 giao phuong vi la ban %s + %s:' % (a, b), bi)
    m = np.mean([np.median(Rs[k]['P'], axis=0) for k in ('t3d6', 't4d6', 'd8')], axis=0)
    a3 = {LMK[k]: round(float(np.hypot(*(m[j] - GM[k]))), 2) for j, k in enumerate(['T1', 'T2', 'T3'])}; RES['A3_tb_3_video'] = a3; print('A3 trung binh 3 video (chau):', a3)
    json.dump(RES, open(OUT / 'compass_inverse.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
