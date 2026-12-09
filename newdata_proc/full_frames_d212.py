import sys, json
sys.argv = sys.argv[:1]
import numpy as np
import d212_solve as S
FIN = json.load(open(S.OUT / 'final_d212_banco.json')); cal = json.load(open(S.OUT / 'cal_cache.json'))
K = np.array(FIN['K']); D = np.array(FIN['D']); F = K[0, 0]; S.KD = (K, D); DELTA = FIN['DELTA']


def Rx(d):
    t = np.radians(d); c, s = np.cos(t), np.sin(t); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


res = {}
for nm in ('c2', 't3d6', 't4d6', 't4d6xd', 'd8', 'd8xd'):
    Ht = S.H_TRUE[nm]; PW = np.array([S.world(nm)[k] for k in S.MAIN[nm]])
    fr, uv, up, t = S.load(nm, F, cal[nm]['OFF'], Rx(0.0)); d0 = S.stats(S.run(PW, F, fr, uv, up), Ht)
    fr, uv, up, t = S.load(nm, F, cal[nm]['OFF'], Rx(DELTA)); hk = S.stats(S.run(PW, F, fr, uv, up, Ht), Ht)
    res[nm] = dict(delta_0=d0, H_biet=hk)
    print('%-7s n %d | delta=0 %.3f (cu %.3f) | H biet %.3f (cu %.3f)' % (nm, d0['n'], d0['median'], FIN['sets'][nm]['results']['chua_hieu_chinh_lech_truc']['median'],
                                                                     hk['median'], FIN['sets'][nm]['results']['IMU_co_dinh_H']['median']), flush=True)
json.dump(res, open(S.OUT / 'full_frames_d212.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
