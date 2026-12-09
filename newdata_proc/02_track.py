import sys, json
import numpy as np, cv2
from common import SETS, HERE

REFS = {
    'data1': (120, {'T1': (194, 721, 92), 'X': (579, 636, 65), 'T2': (945, 624, 60), 'T3': (1457, 656, 84)}),
    'data2': (60, {'T1': (312, 787, 109), 'X': (618, 652, 73), 'T2': (1015, 618, 70), 'T3': (1601, 620, 83)}),
    'data3': (120, {'L': (196, 858, 108), 'P2': (695, 791, 87), 'M': (1097, 726, 78), 'R': (1470, 706, 77), 'P5': (1634, 726, 77)}),
    'cu': (299, {'L': (353.0, 879.5, 90), 'P2': (771.0, 839.0, 74), 'M': (1111.8, 801.0, 66), 'R': (1427.5, 795.5, 65), 'P5': (1566.0, 812.0, 65)}),
}
MAIN = {'data1': ['T1', 'T2', 'T3'], 'data2': ['T1', 'T2', 'T3'], 'data3': ['L', 'M', 'R'], 'cu': ['L', 'M', 'R']}
TW, TH = 70, 45
ANG = np.arange(-24, 24.1, 2.0)
W, H = 1920, 1080


def sub(a, b, c):
    d = a - 2 * b + c
    return 0 if abs(d) < 1e-9 else 0.5 * (a - c) / d


def run(name):
    ref_i, PL = REFS[name]
    import common as Cm
    cap = cv2.VideoCapture(Cm.VIDEO_CU if name == 'cu' else SETS[name]['video']); gray = []
    while True:
        ok, f = cap.read()
        if not ok: break
        gray.append(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
    m = np.load(HERE / name / 'motion.npz'); dx, dy = m['dx'].copy(), m['dy'].copy()

    bad = np.hypot(dx, dy) > 120
    for i in np.where(bad)[0]:
        nb = [j for j in (i - 2, i - 1, i + 1, i + 2) if 0 <= j < len(dx) and not bad[j]]
        dx[i] = np.mean(dx[nb]) if nb else 0; dy[i] = np.mean(dy[nb]) if nb else 0
    print(name, 'buoc dich bat thuong da loai:', int(bad.sum()))
    ref = gray[ref_i]; tm = {}
    for k, (x, y, w) in PL.items():
        lst = []
        for a in ANG:
            M = cv2.getRotationMatrix2D((x, y), a, 1.0)
            rot = cv2.warpAffine(ref, M, (W, H), flags=cv2.INTER_LINEAR)
            lst.append(rot[int(y) - TH:int(y) + TH, int(x) - TW:int(x) + TW].copy())
        tm[k] = lst

    small_t = {k: [cv2.resize(t, None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA) for t in tm[k]] for k in PL}

    def reacquire(g, pos, ang):
        gs = cv2.resize(g, None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA); best = (-1, None)
        for k in PL:
            for j in [j for j, a in enumerate(ANG) if abs(a - ang[k]) <= 8]:
                r = cv2.matchTemplate(gs, small_t[k][j], cv2.TM_CCOEFF_NORMED)
                _, mv, _, ml = cv2.minMaxLoc(r)
                if mv > best[0]: best = (mv, k, np.array([ml[0] * 4 + TW, ml[1] * 4 + TH], float))
        if best[0] < 0.6: return False
        mv, k, p = best; d = p - pos[k]
        for q in pos: pos[q] = pos[q] + d
        return True

    def track(direction):
        out = {}; pos = {k: np.array(v[:2], float) for k, v in PL.items()}; ang = {k: 0.0 for k in PL}
        rng = range(ref_i, len(gray)) if direction > 0 else range(ref_i, -1, -1); prev = None; miss = 0
        for i in rng:
            g = gray[i]
            if prev is not None:
                s = np.array([dx[i], dy[i]]) if direction > 0 else -np.array([dx[prev], dy[prev]])
                for k in pos: pos[k] = pos[k] + s
            if miss >= 3:
                if reacquire(g, pos, ang): miss = 0
            res = {}
            order = sorted(PL, key=lambda k: -PL[k][2])
            corr = []; pred0 = {k: pos[k].copy() for k in PL}
            for k in order:

                pos[k] = pred0[k] + (np.median(np.array(corr), axis=0) if corr else 0)
                px, py = pos[k]; R = 90
                x0, y0, x1, y1 = int(px - TW - R), int(py - TH - R), int(px + TW + R), int(py + TH + R)
                if x0 < 0 or y0 < 0 or x1 > W or y1 > H:
                    res[k] = ('OUT', float(px), float(py)); continue
                win = g[y0:y1, x0:x1]; best = (-1, None, None)
                cand = [j for j, a in enumerate(ANG) if abs(a - ang[k]) <= 6] if prev is not None else range(len(ANG))
                for j in cand:
                    r = cv2.matchTemplate(win, tm[k][j], cv2.TM_CCOEFF_NORMED)
                    _, mv, _, ml = cv2.minMaxLoc(r)
                    if mv > best[0]:
                        lx, ly = ml
                        ox = sub(r[ly, lx - 1], r[ly, lx], r[ly, lx + 1]) if 0 < lx < r.shape[1] - 1 else 0
                        oy = sub(r[ly - 1, lx], r[ly, lx], r[ly + 1, lx]) if 0 < ly < r.shape[0] - 1 else 0
                        best = (mv, (x0 + lx + ox + TW, y0 + ly + oy + TH), j)
                mv, p, j = best
                if mv > 0.55:
                    corr.append(np.array(p) - pred0[k])
                    pos[k] = np.array(p); ang[k] = ANG[j]; res[k] = ('OK', float(p[0]), float(p[1]), float(mv), float(ANG[j]))
                else:
                    res[k] = ('LOST', float(px), float(py))
            if corr:
                c = np.median(np.array(corr), axis=0)
                for k in PL:
                    if res[k][0] != 'OK': pos[k] = pred0[k] + c
                miss = 0
            else:
                miss += 1
            out[i] = res; prev = i
        return out

    a = track(+1); b = track(-1); a.update(b)
    json.dump({str(k): v for k, v in sorted(a.items())}, open(HERE / name / 'tracks.json', 'w'))
    n3 = sum(all(a[i][k][0] == 'OK' for k in MAIN[name]) for i in a)
    print(name, 'frames', len(gray), 'du 3 moc chinh:', n3, {k: sum(a[i][k][0] == 'OK' for i in a) for k in PL})


if __name__ == '__main__':
    for n in (sys.argv[1:] or ['data1', 'data2', 'data3']): run(n)
