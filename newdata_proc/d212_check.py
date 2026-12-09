import sys, json
from pathlib import Path
import numpy as np, cv2
HERE = Path(__file__).resolve().parent; D = HERE.parent / 'Data2_12'; OUT = HERE / 'd212'
sys.path.insert(0, str(HERE))
from d212_prep import VIDS
name = sys.argv[1]; J = json.load(open(OUT / name / 'homog.json')); tr = J['tracks']; n = len(tr)
idx = [int(x) for x in np.linspace(0, n - 1, 8)]
cap = cv2.VideoCapture(str(D / VIDS[name][0])); tiles = []; i = 0
while True:
    ok, f = cap.read()
    if not ok: break
    if i in idx:
        r = tr[str(i)]
        if r:
            for k, (x, y) in r.items():
                cv2.circle(f, (int(x), int(y)), 14, (0, 255, 255), 3); cv2.putText(f, k, (int(x) + 16, int(y) - 10), 0, 1.3, (0, 255, 255), 3)
        cv2.putText(f, '%s f%d inl %d' % (name, i, J['inliers'][i]), (20, 60), 0, 2, (0, 0, 255), 4); tiles.append(cv2.resize(f, (800, 450)))
    i += 1
rows = [np.hstack(tiles[k:k + 2]) for k in range(0, len(tiles), 2)]; cv2.imwrite(str(OUT / (name + '_hcheck.jpg')), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 80])
