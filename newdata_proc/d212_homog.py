import sys, json
from pathlib import Path
import numpy as np, cv2
HERE = Path(__file__).resolve().parent; D = HERE.parent / 'Data2_12'; OUT = HERE / 'd212'
sys.path.insert(0, str(HERE))
from d212_prep import VIDS
from d212_track import REFS
SC = 0.5; S = np.diag([SC, SC, 1.0]); Si = np.linalg.inv(S)
sift = cv2.SIFT_create(2500); bf = cv2.BFMatcher(cv2.NORM_L2)


LUT = np.array([255 * (i / 255) ** 0.45 for i in range(256)], np.uint8); CL = cv2.createCLAHE(2.0, (8, 8)); NIGHT = False


def feats(g):
    if NIGHT: g = CL.apply(cv2.LUT(g, LUT))
    k, d = sift.detectAndCompute(g, None); return np.float32([p.pt for p in k]), d


def match(fa, fb):
    (pa, da), (pb, db) = fa, fb
    if da is None or db is None or len(pa) < 8 or len(pb) < 8: return None, 0
    m = bf.knnMatch(da, db, k=2); good = [a for a, b in (x for x in m if len(x) == 2) if a.distance < 0.75 * b.distance]
    if len(good) < 12: return None, 0
    A = pa[[g.queryIdx for g in good]]; B = pb[[g.trainIdx for g in good]]
    Hm, inl = cv2.findHomography(A, B, cv2.USAC_MAGSAC, 1.5, maxIters=5000, confidence=0.999)
    if Hm is None: return None, 0
    return Hm, int(inl.sum())


def run(name):
    global NIGHT
    NIGHT = name.endswith('toi'); ref_i, PL = REFS[name]
    cap = cv2.VideoCapture(str(D / VIDS[name][0])); F = []
    while True:
        ok, f = cap.read()
        if not ok: break
        F.append(feats(cv2.cvtColor(cv2.resize(f, None, fx=SC, fy=SC, interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)))
    n = len(F); Hr = [None] * n; NI = np.zeros(n, int); Hn = [None] * n; Hr[ref_i] = np.eye(3); NI[ref_i] = 9999
    for i in range(1, n):
        Hn[i], _ = match(F[i - 1], F[i])
    for step in (1, -1):
        kf = ref_i; last = ref_i; i = ref_i + step; anchors = [ref_i]
        while 0 <= i < n:
            Hm, ni = match(F[kf], F[i])
            if Hm is None or ni < 40:
                if kf != last:
                    kf = last; continue
                found = False
                for a in anchors[::-1][:12]:
                    if a == kf: continue
                    Ha, na = match(F[a], F[i])
                    if Ha is not None and na >= 60: kf = a; found = True; break
                if found: continue
                Hr[i] = None; NI[i] = ni; i += step; continue
            Hr[i] = Hm @ Hr[kf]; NI[i] = ni
            if ni < 250 and kf != last: kf = last
            if ni > 300 and abs(i - anchors[-1]) >= 15: anchors.append(i)
            last = i; i += step
    pts = np.float64([v[:2] for v in PL.values()]) * SC
    tr = {}
    for i in range(n):
        if Hr[i] is None: tr[str(i)] = None; continue
        p = cv2.perspectiveTransform(pts.reshape(-1, 1, 2), Hr[i]).reshape(-1, 2) / SC
        tr[str(i)] = {k: [float(p[j, 0]), float(p[j, 1])] for j, k in enumerate(PL)}
    Hfull = lambda M: (Si @ M @ S).tolist() if M is not None else None
    json.dump(dict(ref=ref_i, inliers=NI.tolist(), H_ref_to_i=[Hfull(M) for M in Hr], H_prev_to_i=[Hfull(M) for M in Hn], tracks=tr), open(OUT / name / 'homog.json', 'w'))
    ok = sum(1 for v in Hr if v is not None)
    print(name, 'frames', n, 'dang ky duoc', ok, 'inlier trung vi', int(np.median(NI[NI > 0])), 'min', int(NI.min()), flush=True)


if __name__ == '__main__':
    for nm in (sys.argv[1:] or [k for k in REFS if not k.endswith('toi')]): run(nm)
