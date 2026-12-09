import sys, json
import numpy as np
from d212_solve import load, OUT, MAIN, world, H_TRUE
from d212_sync import sync, handeye
from common import level_rot
FC = json.load(open(OUT / 'fcal.json'))
for nm in sys.argv[1:]:
    key = nm.split('@')[0]; f = FC[key]['f']; off = sync(key, f)['OFF']; X = handeye(key, f, off)[0]
    fr, uv, up, t = load(nm, f, off, X); ks = MAIN[key]; Wd = world(nm); Ht = H_TRUE[key]
    az, el = [], []
    for i in fr:
        r = np.column_stack([uv[i], np.ones(3)]); L = (level_rot(up[i]) @ r.T).T
        az.append(np.degrees(np.arctan2(-L[:, 1], L[:, 0]))); el.append(np.degrees(np.arctan2(L[:, 2], np.hypot(L[:, 0], L[:, 1]))))
    az, el = np.array(az), np.array(el); daz = (az - az[:, :1] + 180) % 360 - 180
    P = np.array([Wd[k] for k in ks]); b = np.degrees(np.arctan2(P[:, 0], P[:, 1])); db = (b - b[0] + 180) % 360 - 180
    dep = np.degrees(np.arctan2(P[:, 2] - Ht, np.hypot(P[:, 0], P[:, 1])))
    print(nm, 'n', len(fr))
    for j, k in enumerate(ks):
        print('  %-5s phuong vi so voi %s: quan sat %7.2f (std %.2f)  du doan %7.2f | goc nhin: quan sat %6.2f (std %.2f) du doan %6.2f (H=%.1f, cu ly %.1f m)' % (
            k, ks[0], np.median(daz[:, j]), daz[:, j].std(), db[j], np.median(el[:, j]), el[:, j].std(), dep[j], Ht, np.hypot(*P[j, :2])))
