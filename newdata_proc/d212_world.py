import json
from pathlib import Path
import numpy as np
from common import enu, Z_PT
OUT = Path(__file__).resolve().parent / 'd212'

import os
L = json.load(open(OUT / ('landmarks.json' if os.environ.get('D212_STAND') == 'v1' or not (OUT / 'landmarks_v2.json').exists() else 'landmarks_v2.json')))
G = json.load(open(OUT / 'gnss_points.json'))
ST = {'c2': L['ST']['c2'], 'd8': L['ST']['d8'], 'd8xd': L['ST']['d8'], 't3d6': L['ST']['t46'], 't4d6': L['ST']['t46'],
      't4d6xd': L['ST']['t46']}
H_TRUE = {'c2': 6.1, 'd8': 14.75, 'd8xd': 14.75, 't3d6': 13.0, 't4d6': 17.5, 't4d6xd': 17.5}
for _k in ('t3d6', 't4d6', 't4d6xd'): ST[_k + 'toi'] = ST[_k]; H_TRUE[_k + 'toi'] = H_TRUE[_k]
OFFSET = 0.8; Z_XD = 0.0


def xd_points(lat0, lon0):
    P = {k: enu(*L['XD'][k], lat0, lon0) for k in ('cay1', 'cay2', 'cay3')}
    d = P['cay1'] - P['cay3']; d /= np.linalg.norm(d); n = np.array([-d[1], d[0]])
    pond = np.mean([enu(*t, lat0, lon0) for t in L['NEWT']], axis=0)
    if n @ (pond - P['cay2']) < 0: n = -n
    return {k: np.r_[P[k] + OFFSET * n, Z_XD] for k in P}, n


def world(name):
    key = name.split('@')[0]; src = name.split('@')[1] if '@' in name else 'gmap'; lat0, lon0 = ST[key]
    if key == 'c2':
        P = L['POLES'] if src == 'gnss' else L['POLES_GMAP']
        return {k: np.r_[enu(*P[k], lat0, lon0), 0.0] for k in P}
    if 'xd' in key:
        if src == 'gnss': return xd_points(lat0, lon0)[0]
        return {k: np.r_[enu(*v, lat0, lon0), Z_XD] for k, v in L['XD_GMAP'].items()}
    return {k: np.r_[enu(*t, lat0, lon0), Z_PT] for k, t in zip(('T1', 'T2', 'T3'), L['NEWT'])}


if __name__ == '__main__':
    P, n = xd_points(*ST['d8']); print('huong vuong goc ve phia ho (E,N):', n.round(3), 'phuong vi %.1f do' % np.degrees(np.arctan2(n[0], n[1])))
    for nm in ST:
        W = world(nm); print(nm, {k: (v.round(1).tolist(), round(float(np.hypot(*v[:2])), 1), round(float(np.degrees(np.arctan2(v[0], v[1])) % 360), 1)) for k, v in W.items()})


def stand_shift(name):
    key = name.split('@')[0]; old = L.get('ST_old')
    if not old: return np.zeros(2)
    k2 = {'c2': 'c2', 'd8': 'd8', 'd8xd': 'd8'}.get(key, 't46')
    return enu(*L['ST'][k2], *old[k2])[:2]
