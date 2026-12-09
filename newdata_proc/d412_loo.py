import numpy as np, json
import d412_compass as Q
out = {}
for key in Q.VID:
    R = Q.per_video(key); C = R['C'][:2]; ks = R['ks']; med = np.median(R['P'], axis=0); r = {}
    for a, ref in enumerate(ks):
        v = med[a] - C; g = Q.GM[ref] - C; d = np.arctan2(v[0] * g[1] - v[1] * g[0], v @ g)
        Rz = np.array([[np.cos(d), -np.sin(d)], [np.sin(d), np.cos(d)]])
        r[Q.LMK[ref]] = {Q.LMK[k]: round(float(np.hypot(*(C + Rz @ (med[b] - C) - Q.GM[k]))), 2) for b, k in enumerate(ks) if k != ref}
    out[key] = r; print(key, r)
json.dump(out, open(Q.OUT / 'compass_loo.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
