import json, shutil
from pathlib import Path
import numpy as np, cv2
import common as C

OUT = C.HERE / 'yolo'
LAND_K = 0.12 / 0.44 - 0.5 + 0.5
TOP, BOT = 0.12, 0.32
LAND_K = (0.5 * (TOP + BOT) - TOP) / (TOP + BOT)
W, H = 1920, 1080


WID = {'data1': {'T1': 92, 'X': 65, 'T2': 60, 'T3': 84}, 'data2': {'T1': 109, 'X': 73, 'T2': 70, 'T3': 83},
       'data3': {'L': 108, 'P2': 87, 'M': 78, 'R': 77, 'P5': 77},
       'cu': {'L': 90, 'P2': 74, 'M': 66, 'R': 65, 'P5': 65}}
VIDEO = {'cu': str(C.ROOT / '3moc.mp4'), **{k: C.SETS[k]['video'] for k in ('data1', 'data2', 'data3')}}
TRACKS = {'cu': C.HERE / 'cu' / 'tracks.json', **{k: C.HERE / k / 'tracks.json' for k in ('data1', 'data2', 'data3')}}
STEP = {'cu': 1, 'data1': 2, 'data2': 2, 'data3': 2}


def labels_for(name, rec):
    lines = []
    for k, st in rec.items():
        w = WID[name][k]
        if st[0] == 'OK':
            u, v = st[1], st[2]
            if name == 'cu': v = v - 0.06 * w
            x1, y1, x2, y2 = u - w / 2, v - TOP * w, u + w / 2, v + BOT * w
            cx1, cy1, cx2, cy2 = max(0, x1), max(0, y1), min(W, x2), min(H, y2)
            if (cx2 - cx1) < 0.6 * (x2 - x1) or (cy2 - cy1) < 0.6 * (y2 - y1): return None
            lines.append('0 %.6f %.6f %.6f %.6f' % ((cx1 + cx2) / 2 / W, (cy1 + cy2) / 2 / H, (cx2 - cx1) / W, (cy2 - cy1) / H))
        else:
            u, v = st[1], st[2]
            if -w < u < W + w and -60 < v < H + 60: return None
    return lines


pool = OUT / 'pool'; (pool / 'images').mkdir(parents=True, exist_ok=True); (pool / 'labels').mkdir(parents=True, exist_ok=True)
index = {}
for name in ('cu', 'data1', 'data2', 'data3'):
    tr = json.load(open(TRACKS[name])); cap = cv2.VideoCapture(VIDEO[name]); i = 0; keep = []
    while True:
        ok, f = cap.read()
        if not ok: break
        if i % STEP[name] == 0 and str(i) in tr:
            lab = labels_for(name, tr[str(i)])
            if lab is not None:
                stem = '%s_f%04d' % (name, i)
                cv2.imwrite(str(pool / 'images' / (stem + '.jpg')), cv2.resize(f, (320, 240), interpolation=cv2.INTER_AREA), [cv2.IMWRITE_JPEG_QUALITY, 92])
                (pool / 'labels' / (stem + '.txt')).write_text('\n'.join(lab) + ('\n' if lab else ''))
                keep.append((i, len(lab)))
        i += 1
    index[name] = keep
    print(name, 'anh:', len(keep), 'khong co bon:', sum(1 for _, n in keep if n == 0), flush=True)


def build(fold, test_video):
    root = OUT / fold
    if root.exists(): shutil.rmtree(root)
    for s in ('train', 'val', 'test'):
        (root / 'images' / s).mkdir(parents=True); (root / 'labels' / s).mkdir(parents=True)
    cnt = {'train': 0, 'val': 0, 'test': 0}
    for name, items in index.items():
        n = len(items)
        for k, (i, _) in enumerate(items):
            if name == test_video: s = 'test'
            else: s = 'train' if k < 0.85 * n else 'val'
            stem = '%s_f%04d' % (name, i)
            shutil.copy(pool / 'images' / (stem + '.jpg'), root / 'images' / s); shutil.copy(pool / 'labels' / (stem + '.txt'), root / 'labels' / s)
            cnt[s] += 1
    (root / 'classes.txt').write_text('planter\n')
    json.dump(dict(test_video=test_video, counts=cnt, LAND_K=LAND_K, box=dict(top=TOP, bottom=BOT)), open(root / 'info.json', 'w'), indent=1)
    print(fold, cnt)


build('foldA_test_data3', 'data3')
build('foldB_test_data2', 'data2')
build('all', None)
json.dump(dict(LAND_K=LAND_K, index={k: v for k, v in index.items()}), open(OUT / 'index.json', 'w'))
