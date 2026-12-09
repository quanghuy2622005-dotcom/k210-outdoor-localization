import sys, json
sys.argv = sys.argv[:1]
import d412_cfg as C
import d212_solve as S
import d412_final as FL
FN = json.load(open(C.OUT / 'final_d412.json')); F = FN['F']
res = {}
for nm in C.VIDS:
    Ht = S.H_TRUE[nm]; off = FN['calib'][nm]['OFF']
    d0 = S.stats(FL.solve(nm, F, off, 0.0), Ht); hk = S.stats(FL.solve(nm, F, off, FN['DELTA_old'], H_fix=Ht), Ht)
    res[nm] = dict(delta_0=d0, H_biet=hk)
    print('%-7s n %d | delta=0 %.3f (cu %.3f) | H biet %.3f (cu %.3f, n %d)' % (C.NAME[nm], hk['n'], d0['median'], FN['sets'][nm]['delta_0']['median'],
                                                                          hk['median'], FN['sets'][nm]['H_biet']['median'], FN['sets'][nm]['H_biet']['n']), flush=True)
json.dump(res, open(C.OUT / 'full_frames_d412.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
