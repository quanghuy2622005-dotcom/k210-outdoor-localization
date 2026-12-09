import sys, json, shutil
import numpy as np, cv2
sys.argv = sys.argv[:1] + ['3', '30']
import d212_yolo_eval as Y
from d212_track import REFS

OUT = Y.S.HERE / 'yolo'; POOL = OUT / 'pool_d212'; STEP = 3; W, H = 1920, 1080; TOP, BOT = 0.12, 0.32
VIDS = ['t3d6', 't4d6', 'd8', 't3d6toi', 't4d6toi']


def offsets(nm):
    J = json.load(open(Y.OUT / nm / 'homog.json'))['tracks']; ref = REFS[nm][1]
    fr = [int(k) for k, r in J.items() if r][::15]; dets = Y.frames(nm, set(fr), 'toi' in nm); acc = {k: [] for k in ref}
    for i in fr:
        for u, v, s in dets[i]:
            d = {k: np.hypot(u - J[str(i)][k][0], v - J[str(i)][k][1]) for k in ref if k in J[str(i)]}
            k = min(d, key=d.get)
            if d[k] < 0.4 * ref[k][2]: acc[k].append([u - J[str(i)][k][0], v - J[str(i)][k][1]])
    return {k: (np.median(a, 0).tolist() if len(a) >= 10 else [0.0, 0.0], len(a)) for k, a in acc.items()}


def make_pool():
    if POOL.exists(): shutil.rmtree(POOL)
    (POOL / 'images').mkdir(parents=True); (POOL / 'labels').mkdir(parents=True); index = {}; corr = {}
    for nm in VIDS:
        off = offsets(nm); corr[nm] = off; ref = REFS[nm][1]
        print(nm, 'hieu chinh (du, dv) px:', {k: (np.round(v[0], 1).tolist(), v[1]) for k, v in off.items()}, flush=True)
        Jf = json.load(open(Y.OUT / nm / 'homog.json')); J = Jf['tracks']; inl = Jf['inliers']
        cap = cv2.VideoCapture(str(Y.DATA / Y.VIDS[nm][0])); i = 0; keep = []
        while True:
            ok, f = cap.read()
            if not ok: break
            r = J.get(str(i))
            if i % STEP == 0 and r and inl[i] >= 40:
                lines = []; bad = False
                for k, (_, _, w) in ref.items():
                    u, v = np.array(r[k]) + off[k][0]
                    x1, y1, x2, y2 = u - w / 2, v - TOP * w, u + w / 2, v + BOT * w
                    if x2 < 0 or x1 > W or y2 < 0 or y1 > H: continue
                    cx1, cy1, cx2, cy2 = max(0, x1), max(0, y1), min(W, x2), min(H, y2)
                    if (cx2 - cx1) < 0.6 * (x2 - x1) or (cy2 - cy1) < 0.6 * (y2 - y1): bad = True; break
                    lines.append('0 %.6f %.6f %.6f %.6f' % ((cx1 + cx2) / 2 / W, (cy1 + cy2) / 2 / H, (cx2 - cx1) / W, (cy2 - cy1) / H))
                if not bad:
                    stem = 'd212%s_f%04d' % (nm, i)
                    cv2.imwrite(str(POOL / 'images' / (stem + '.jpg')), cv2.resize(f, (320, 240), interpolation=cv2.INTER_AREA), [cv2.IMWRITE_JPEG_QUALITY, 92])
                    (POOL / 'labels' / (stem + '.txt')).write_text('\n'.join(lines) + ('\n' if lines else '')); keep.append(stem)
            i += 1
        index[nm] = keep; print(nm, 'anh:', len(keep), flush=True)
    json.dump(dict(index=index, offsets=corr, STEP=STEP), open(POOL / 'index.json', 'w'), indent=1)
    return index


def build(fold, test_video, index):
    root = OUT / fold
    if root.exists(): shutil.rmtree(root)
    for s in ('train', 'val', 'test'):
        (root / 'images' / s).mkdir(parents=True); (root / 'labels' / s).mkdir(parents=True)
    cnt = {'train': 0, 'val': 0, 'test': 0}
    old = json.load(open(OUT / 'index.json'))['index']
    items = [(nm, ['%s_f%04d' % (nm, i) for i, _ in v], OUT / 'pool') for nm, v in old.items()] + [(nm, v, POOL) for nm, v in index.items()]
    for nm, stems, src in items:
        n = len(stems)
        for k, stem in enumerate(stems):
            s = 'test' if nm == test_video else ('train' if k < 0.85 * n else 'val')
            shutil.copy(src / 'images' / (stem + '.jpg'), root / 'images' / s); shutil.copy(src / 'labels' / (stem + '.txt'), root / 'labels' / s)
            cnt[s] += 1
    (root / 'classes.txt').write_text('planter\n')
    json.dump(dict(test_video=test_video, counts=cnt, LAND_K=Y.LAND_K, box=dict(top=TOP, bottom=BOT)), open(root / 'info.json', 'w'), indent=1)
    print(fold, cnt, flush=True)


if __name__ == '__main__':
    idx = make_pool()
    build('n1_test_t3d6toi', 't3d6toi', idx)
    build('n2_test_t4d6toi', 't4d6toi', idx)
