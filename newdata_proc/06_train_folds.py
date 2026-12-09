import sys, importlib.util, shutil
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
PL = HERE.parent / 'k210_tree_replay' / 'planter'
EPOCHS = int(sys.argv[1]); FOLDS = sys.argv[2:]
for fold in FOLDS:
    sys.argv = [sys.argv[0], str(EPOCHS)]
    spec = importlib.util.spec_from_file_location('tp', PL / '02_train_planter.py'); tp = importlib.util.module_from_spec(spec); spec.loader.exec_module(tp)
    tp.DATA = HERE / 'yolo' / fold
    tp.OUT = HERE / 'yolo' / ('run_' + fold); tp.OUT.mkdir(exist_ok=True)
    if (PL / 'run' / 'preflight.kmodel').exists() and not (tp.OUT / 'preflight.kmodel').exists():
        shutil.copy(PL / 'run' / 'preflight.kmodel', tp.OUT / 'preflight.kmodel')
    tp.EPOCHS = EPOCHS
    tp.t.ANCHORS = np.array([[.45, .38], [.60, .48], [.82, .62]], np.float32)
    if not any((tp.DATA / 'labels' / 'test').glob('*.txt')):
        for f in (tp.DATA / 'images' / 'val').glob('*.jpg'): shutil.copy(f, tp.DATA / 'images' / 'test')
        for f in (tp.DATA / 'labels' / 'val').glob('*.txt'): shutil.copy(f, tp.DATA / 'labels' / 'test')
    print('=== FOLD', fold, flush=True)
    tp.main()
