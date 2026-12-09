import sys
import d212_prep as P, d412_cfg as C
P.D, P.OUT, P.VIDS = C.D, C.OUT, C.VIDS
if __name__ == '__main__':
    for n in (sys.argv[1:] or C.VIDS): P.run(n)
