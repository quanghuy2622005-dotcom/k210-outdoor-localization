import sys, json, importlib.util
from pathlib import Path
HERE = Path(__file__).resolve().parent; D = HERE.parent / 'Data2_12'; OUT = HERE / 'd212'
sys.path.insert(0, str(HERE))
spec = importlib.util.spec_from_file_location('trk', HERE / '02_track.py'); T = importlib.util.module_from_spec(spec); spec.loader.exec_module(T)
from d212_prep import VIDS

REFS = {
    'c2': (60, {'cot1': (259, 760, 70), 'cot2': (476, 655, 60), 'cot4': (1345, 625, 50)}),
    'd8xd': (60, {'cay1': (355, 302, 50), 'cay2': (1001, 476, 60), 'cay3': (1537, 895, 90)}),
    't4d6xd': (60, {'cay1': (358, 700, 60), 'cay2': (1062, 746, 70), 'cay3': (1644, 898, 90)}),
    'd8': (120, {'T1': (245, 842, 88), 'X': (621, 760, 60), 'T2': (972, 750, 62), 'T3': (1468, 790, 78)}),
    't3d6': (60, {'T1': (198, 757, 110), 'X': (519, 623, 65), 'T2': (908, 580, 68), 'T3': (1456, 581, 77)}),
    't4d6': (60, {'T1': (326, 768, 103), 'X': (622, 602, 70), 'T2': (994, 573, 66), 'T3': (1546, 601, 78)}),

    't3d6toi': (930, {'T1': (416, 916, 95), 'X': (721, 785, 70), 'T2': (1109, 771, 70), 'T3': (1695, 783, 80)}),
    't4d6toi': (277, {'T1': (438, 975, 100), 'X': (735, 812, 70), 'T2': (1120, 784, 70), 'T3': (1698, 805, 80)}),
    't4d6xdtoi': (810, {'cay1': (208, 489, 60), 'cay2': (940, 519, 70), 'cay3': (1500, 645, 90)}),
}
MAIN = {k: [q for q in v[1] if q != 'X'] for k, v in REFS.items()}
if __name__ == '__main__':
    names = sys.argv[1:] or [k for k in REFS if not k.endswith('toi')]
    T.HERE = OUT; T.REFS = REFS; T.MAIN = MAIN
    T.SETS = {n: {'video': str(D / VIDS[n][0])} for n in VIDS}
    for n in names: T.run(n)
