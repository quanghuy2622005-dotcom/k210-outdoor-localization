import sys, json
sys.argv = sys.argv[:1]
import numpy as np
import d412_cfg as C
import d212_yolo_eval as Y, d212_solve as S
R = json.load(open(C.OUT / 'refs.json')); FN = json.load(open(C.OUT / 'final_d412.json'))
S.OUT = Y.OUT = C.OUT; Y.DATA, Y.VIDS = C.D, C.VIDS
Y.REFS = {k: (v['ref'], {q: tuple(p) for q, p in v['pts'].items()}) for k, v in R.items()}
Y.cal = {k: dict(OFF=v['OFF']) for k, v in FN['calib'].items()}
Y.K = np.array(FN['K']); Y.Dd = np.array(FN['D']); Y.F = FN['F']; Y.DELTA = FN['DELTA_old']
if __name__ == '__main__':
    res = {}
    for nm in ['t3d6', 't4d6', 'd8', 't4d6xd']:
        r = Y.run(nm); res[nm] = r; d = r['detection']; l = r['localization']
        print('%-7s P %.2f R %.2f loi diem %s px | giai %d/%d ghep dung %.0f%% | YOLO %.2f m H %.2f | tay cung khung %.2f'
              % (C.NAME[nm], d['precision'], d['recall'], d['point_err_px_median'] and round(d['point_err_px_median'], 1), l['solved'], l['frames'],
                 100 * l['assoc_correct'], l['yolo_median'], l['yolo_H_mean'], l['hand_same_median']), flush=True)
    json.dump(res, open(C.OUT / 'yolo_d412.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
