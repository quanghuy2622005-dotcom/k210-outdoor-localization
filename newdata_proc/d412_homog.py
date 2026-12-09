import sys, json
import d212_homog as Hm, d412_cfg as C
R = json.load(open(C.OUT / 'refs.json'))
Hm.D, Hm.OUT, Hm.VIDS = C.D, C.OUT, C.VIDS
Hm.REFS = {k: (v['ref'], {q: tuple(p) for q, p in v['pts'].items()}) for k, v in R.items()}
if __name__ == '__main__':
    for n in (sys.argv[1:] or C.VIDS): Hm.run(n)
