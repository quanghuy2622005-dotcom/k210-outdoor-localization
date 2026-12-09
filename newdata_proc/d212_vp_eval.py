import sys, json
sys.argv = sys.argv[:1]
import numpy as np
import d212_solve as S
from d212_snellius import K, D, F, cal, DAY, OUT, FIN
NAME = {'c2': 'C2T2-Đ', 't3d6': 'D6T3-C', 't4d6': 'D6T4-C', 't4d6xd': 'D6T4-B', 'd8': 'D8T4-C', 'd8xd': 'D8T4-B'}
VP = json.load(open(OUT / 'vp_delta.json'))
def Rx(d):
    t = np.radians(d); c, s = np.cos(t), np.sin(t); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
DEL = {'H_do': FIN['DELTA'], 'zero': 0.0, 'anh': round(VP['delta_vp_median_of_seq'], 2)}
S.KD = (K, D); res = {}
for nm in DAY:
    PW = np.array([S.world(nm)[k] for k in S.MAIN[nm]]); Ht = S.H_TRUE[nm]; res[nm] = {}
    for k, d in DEL.items():
        fr, uv, up, t = S.load(nm, F, cal[nm]['OFF'], Rx(d)); o = S.run(PW, F, fr, uv, up); st = S.stats(o, Ht); res[nm][k] = st
    print('%-7s H %.2f | ' % (NAME[nm], Ht) + ' | '.join('d=%+.2f: e %.2f, H %.2f (%+.2f), N %+.2f' % (DEL[k], v['median'], v['H_mean'], v['dH'], v['mean_N'])
                                                    for k, v in res[nm].items()), flush=True)
json.dump(dict(deltas=DEL, res=res), open(OUT / 'vp_eval.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
