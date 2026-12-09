import math


def _sigmoid(value):
    return 1.0 / (1.0 + math.exp(-max(-60.0, min(60.0, value))))


def _box_iou(a, b):
    left = max(a[2], b[2]); top = max(a[3], b[3])
    right = min(a[4], b[4]); bottom = min(a[5], b[5])
    inter = max(0.0, right - left) * max(0.0, bottom - top)
    aa = max(0.0, a[4] - a[2]) * max(0.0, a[5] - a[3])
    bb = max(0.0, b[4] - b[2]) * max(0.0, b[5] - b[3])
    return inter / (aa + bb - inter + 1e-9)


class YoloDecoder:
    def __init__(self, anchors, threshold=0.15, nms=0.3, max_candidates=32):
        if len(anchors) != 6 or not 0.0 < threshold < 1.0 or max_candidates < 1:
            raise ValueError('Invalid fixed-head decoder configuration')
        self.anchors = anchors
        self.threshold = threshold
        self.nms = nms
        self.max_candidates = max_candidates
        self.objectness_logit_min = math.log(threshold / (1.0 - threshold))
        self.slice_ok = None

    def decode(self, fmap):
        fm = fmap
        lo = self.objectness_logit_min
        thr = self.threshold
        kmax = self.max_candidates
        exp = math.exp
        anchors = self.anchors
        cands = []
        min_score = -1.0
        min_idx = 0
        for anchor in range(3):
            base = anchor * 1568
            aw = anchors[anchor * 2] * 16.0
            ah = anchors[anchor * 2 + 1] * 16.0
            objs = None
            if self.slice_ok is not False:
                try:
                    objs = fm[base + 784:base + 980]
                    if len(objs) != 196:
                        objs = None
                    elif self.slice_ok is None and (objs[0] != fm[base + 784] or objs[195] != fm[base + 979]):
                        objs = None
                    self.slice_ok = objs is not None
                except Exception:
                    self.slice_ok = False; objs = None
            for offset in range(base, base + 196):
                ol = objs[offset - base] if objs is not None else fm[offset + 784]
                if not ol >= lo:
                    continue
                l0 = fm[offset + 980]; l1 = fm[offset + 1176]; l2 = fm[offset + 1372]
                cls = 0; big = l0
                if l1 > big: cls = 1; big = l1
                if l2 > big: cls = 2; big = l2
                if ol > 60.0: ol = 60.0
                score = 1.0 / ((1.0 + exp(-ol)) * (exp(l0 - big) + exp(l1 - big) + exp(l2 - big)))
                if not score >= thr:
                    continue
                full = len(cands) >= kmax
                if full and score <= min_score:
                    continue
                tx = fm[offset]; ty = fm[offset + 196]; tw = fm[offset + 392]; th = fm[offset + 588]
                if tx != tx or ty != ty or tw != tw or th != th:
                    continue
                cell = offset - base
                cx = (_sigmoid(tx) + cell % 14) * 16.0
                cy = (_sigmoid(ty) + cell // 14) * 16.0
                w2 = exp(max(-5.0, min(5.0, tw))) * aw * 0.5
                h2 = exp(max(-5.0, min(5.0, th))) * ah * 0.5
                box = (cls, score, max(0.0, min(224.0, cx - w2)), max(0.0, min(224.0, cy - h2)),
                       max(0.0, min(224.0, cx + w2)), max(0.0, min(224.0, cy + h2)))
                if not full:
                    cands.append(box)
                    if len(cands) < kmax:
                        continue
                else:
                    cands[min_idx] = box
                min_idx = 0; min_score = cands[0][1]
                for j in range(1, kmax):
                    sj = cands[j][1]
                    if sj < min_score: min_score = sj; min_idx = j
        cands.sort(key=lambda c: -c[1])
        keep = []
        nms = self.nms
        for box in cands:
            ok = True
            for acc in keep:
                if acc[0] == box[0] and _box_iou(acc, box) > nms:
                    ok = False
                    break
            if ok:
                keep.append(box)
        return keep
