import json
import numpy as np
import d212_world as W
import d212_solve as S
import d212_kukelova as KK
import d212_snellius as SN
import d212_improve as I
from d212_snellius import K, D, F, DELTA, cal, DAY, OUT

NEW = {'d8': [21.003957724452714, 105.84297596686888], 't46': [21.004221005263794, 105.84297386652466]}
L2 = json.load(open(OUT / 'landmarks.json')); L2['ST_old'] = dict(L2['ST']); L2['ST'].update(NEW)
json.dump(L2, open(OUT / 'landmarks_v2.json', 'w'), indent=1)
NAME = I.NAME


def evaluate(st_map):
    W.ST.update(st_map); S.KD = (K, D); tr = np.radians(DELTA)
    X = np.array([[1, 0, 0], [0, np.cos(tr), -np.sin(tr)], [0, np.sin(tr), np.cos(tr)]]); res = {}
    for nm in DAY:
        fr, uv, up, _ = S.load(nm, F, cal[nm]['OFF'], X); PW = np.array([S.world(nm)[k] for k in S.MAIN[nm]])
        o = S.run(PW, F, fr, uv, up); xy = {'de_xuat': o[:, 1:3]}; acc = {m: [] for m in ('kukelova', 'huber', 'map_prior', 'snellius')}
        for i in fr:
            r = I.solve_new(PW, uv[i], up[i])
            if r is not None:
                for m in ('kukelova', 'huber', 'map_prior'): acc[m].append(r[m][:2])
            s = SN.solve_frame(PW, uv[i], up[i])
            if s is not None: acc['snellius'].append(s[0][:2])
        for m, v in acc.items(): xy[m] = np.array(v)
        xy['P3P'] = S.p3p(PW, fr, uv, up)[:, 1:3]
        res[nm] = {m: dict(median=float(np.median(np.hypot(*v.T))), p90=float(np.percentile(np.hypot(*v.T), 90)),
                           bias_E=float(v[:, 0].mean()), bias_N=float(v[:, 1].mean())) for m, v in xy.items()}
    return res


if __name__ == '__main__':
    old = {k: W.ST[k] for k in W.ST}
    new = {k: NEW['d8'] for k in ('d8', 'd8xd')}; new.update({k: NEW['t46'] for k in ('t3d6', 't4d6', 't4d6xd')})
    R_old = evaluate(old); R_new = evaluate(new)
    for nm in DAY:
        print('%-7s' % NAME[nm], ' | '.join('%s %.2f->%.2f' % (m, R_old[nm][m]['median'], R_new[nm][m]['median']) for m in R_new[nm]),
              '| lech TB moi (E %+.2f, N %+.2f)' % (R_new[nm]['de_xuat']['bias_E'], R_new[nm]['de_xuat']['bias_N']), flush=True)
    json.dump(dict(new_stands=NEW, old=R_old, new=R_new), open(OUT / 'restand_d212.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
