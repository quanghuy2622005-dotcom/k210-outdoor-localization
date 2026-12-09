import json, sys
from pathlib import Path
import numpy as np, cv2
HERE = Path(__file__).resolve().parent; OUT = HERE / 'd412' / 'hgA'; sys.path.insert(0, str(HERE))
from d412_run import Rq, A, imu, K, Dd, FD
from hgA_edges import ray, plane_az
from common import Z_PT
VID = {'t3d6': ('d6t3', 13.0, ['T1', 'T2', 'T3'], Z_PT), 't4d6': ('d6t4', 17.5, ['T1', 'T2', 'T3'], Z_PT),
       'd8': ('d8t4', 14.75, ['T1', 'T2', 'T3'], Z_PT), 't4d6xd': ('d6t4xd', 17.5, ['cay1', 'cay2', 'cay3'], 0.0)}
W, Hh, M = 1920, 1080, 20
wrap = lambda a: (a + 180) % 360 - 180


def frames(key, step=2, gmax=0.6):
    folder, H, ks, Z = VID[key]; S = json.load(open(OUT / 'segs.json'))[key]['segs']
    J = json.load(open(HERE / 'd412' / key / 'homog.json')); t = np.load(HERE / 'd412' / key / 'motion.npz')['t']
    o, g = imu(folder); off = FD['calib'][key]['OFF']; F = []
    for i in range(0, len(t), step):
        Hm, tr = J['H_ref_to_i'][i], J['tracks'].get(str(i))
        if Hm is None or tr is None or J['inliers'][i] < 40: continue
        ti = t[i] + off
        if ti < max(o[0, 0], g[0, 0]) or ti > min(o[-1, 0], g[-1, 0]): continue
        if np.linalg.norm([np.interp(ti, g[:, 0], g[:, c]) for c in (1, 2, 3)]) > gmax: continue
        q = np.array([np.interp(ti, o[:, 0], o[:, c]) for c in (1, 2, 3, 4)]); Rw = Rq(q / np.linalg.norm(q)) @ A
        p = np.array([tr[k] for k in ks]); ok = (p[:, 0] > M) & (p[:, 0] < W - M) & (p[:, 1] > M) & (p[:, 1] < Hh - M)
        r = (Rw @ ray(p).T).T; ok &= r[:, 2] < -1e-3
        s = (Z - H) / np.where(r[:, 2] < 0, r[:, 2], -1); rng = s * np.hypot(r[:, 0], r[:, 1])
        azl = np.degrees(np.arctan2(r[:, 0], r[:, 1])) % 360
        aze = np.full(len(S), np.nan)
        for j, sg in enumerate(S):
            x1, y1, x2, y2 = sg['p']; P = np.array([[x1, y1], [x2, y2], [(x1 + x2) / 2, (y1 + y2) / 2]], float)
            Q = cv2.perspectiveTransform(P.reshape(-1, 1, 2), np.array(Hm)).reshape(-1, 2)
            if np.all((Q[:, 0] > 10) & (Q[:, 0] < W - 10) & (Q[:, 1] > 0) & (Q[:, 1] < Hh)): aze[j] = plane_az(Rw, Q)[0]
        F.append(dict(i=i, azl=np.where(ok, azl, np.nan), rng=np.where(ok, rng, np.nan), aze=aze))
    return F, S, ks


if __name__ == '__main__':
    OUTJ = {}
    for key in VID:
        F, S, ks = frames(key)
        AZL = np.array([f['azl'] for f in F]); RNG = np.array([f['rng'] for f in F]); AZE = np.array([f['aze'] for f in F])
        print('\n%s: %d khung | yaw RV: sd phuong vi moc giua cac khung %s' % (key, len(F), np.round(np.nanstd(AZL, 0), 2)))
        print('   tam xa moc (nghieng + H) trung vi %s  sd %s' % (np.round(np.nanmedian(RNG, 0), 2), np.round(np.nanstd(RNG, 0), 2)))
        rel = {}
        for j, sg in enumerate(S):
            for kk, k in enumerate(ks):
                d = wrap(AZL[:, kk] - AZE[:, j]); d = d[~np.isnan(d)]
                if len(d) < 10: continue
                rel['%d|%s' % (j, k)] = dict(med=round(float(np.median(d)), 3), sd=round(float(np.std(d)), 3), n=len(d))
        for j in range(len(S)):
            row = ['%s %+8.3f±%.2f (%d)' % (k, rel['%d|%s' % (j, k)]['med'], rel['%d|%s' % (j, k)]['sd'], rel['%d|%s' % (j, k)]['n']) for k in ks if '%d|%s' % (j, k) in rel]
            if row: print('   canh %2d (x_ref %4.0f): az(moc) - az(canh) = %s' % (j, (S[j]['p'][0] + S[j]['p'][2]) / 2, ' | '.join(row)))
        OUTJ[key] = dict(ks=ks, rng_med=np.nanmedian(RNG, 0).round(3).tolist(), rng_sd=np.nanstd(RNG, 0).round(3).tolist(), rel=rel,
                         seg_x=[(s['p'][0] + s['p'][2]) / 2 for s in S])
    json.dump(OUTJ, open(OUT / 'relative.json', 'w'), indent=1)
