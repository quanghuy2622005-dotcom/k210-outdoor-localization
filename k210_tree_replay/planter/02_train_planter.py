import importlib.util, json, random, sys, time
from pathlib import Path
import numpy as np, cv2, torch
from torch.utils.data import DataLoader

HERE = Path(__file__).resolve().parent
KPU = HERE.parent.parent / 'k210_kpu_landmark_upgrade'
spec = importlib.util.spec_from_file_location('t08', KPU / '08_train_tiny_yolo.py')
t = importlib.util.module_from_spec(spec); spec.loader.exec_module(t)
t.ANCHORS = np.array([[.42, .38], [.55, .45], [.75, .55]], np.float32)
DATA = HERE / 'dataset'; OUT = HERE / 'run'; OUT.mkdir(exist_ok=True)
EPOCHS = int(sys.argv[1]) if len(sys.argv) > 1 else 80
SIZE = t.SIZE


class Planters(t.Markers):
    def __getitem__(self, index):
        rgb = self.images[index].copy(); labels = self.labels[index].copy()
        if self.augment:
            if random.random() < .10:
                for _ in range(30):
                    w = random.randint(35, 80); h = random.randint(35, 80); x = random.randint(0, SIZE - w); y = random.randint(0, SIZE - h)
                    if not any(not (x + w < a - bw / 2 - 5 or x > a + bw / 2 + 5 or y + h < b - bh / 2 - 5 or y > b + bh / 2 + 5) for _, a, b, bw, bh in labels):
                        rgb = cv2.resize(rgb[y:y + h, x:x + w], (SIZE, SIZE)); labels = np.zeros((0, 5), np.float32); break
            m = cv2.getRotationMatrix2D((SIZE / 2, SIZE / 2), random.uniform(-15, 15), random.uniform(.8, 1.2))
            m[:, 2] += np.array([random.uniform(-25, 25), random.uniform(-25, 25)])
            rgb = cv2.warpAffine(rgb, m, (SIZE, SIZE), borderValue=(85, 85, 80)); tr = []
            for c, x, y, w, h in labels:
                cs = np.array([[x - w / 2, y - h / 2, 1], [x + w / 2, y - h / 2, 1], [x + w / 2, y + h / 2, 1], [x - w / 2, y + h / 2, 1]]) @ m.T
                lo = np.maximum(cs.min(0), 0); hi = np.minimum(cs.max(0), SIZE)
                if min(hi - lo) >= 3: tr.append([c, *((lo + hi) / 2), *(hi - lo)])
            labels = np.array(tr, np.float32).reshape(-1, 5)
            if random.random() < .5:
                rgb = np.ascontiguousarray(rgb[:, ::-1]); labels[:, 1] = SIZE - labels[:, 1]
            rgb = rgb.astype(np.float32) / 255
            gray = rgb.mean(2, keepdims=True); rgb = gray + (rgb - gray) * random.uniform(.75, 1.25)
            rgb = rgb * random.uniform(.65, 1.35) * np.array([random.uniform(.93, 1.07) for _ in range(3)])
            rgb = np.clip(rgb, 0, 1).astype(np.float32)
        else:
            rgb = rgb.astype(np.float32) / 255
        return torch.from_numpy(np.ascontiguousarray(rgb.transpose(2, 0, 1))), torch.from_numpy(labels)


def main():
    random.seed(11015); np.random.seed(11015); torch.manual_seed(11015); torch.set_num_threads(4)
    model = t.TinyMarkers()
    if not (OUT / 'preflight.kmodel').exists():
        t.export_onnx(model, OUT / 'preflight.onnx')
        t.compile_model(OUT / 'preflight.onnx', OUT / 'preflight.kmodel', DATA / 'images/train', OUT / 'compile_preflight.log')
        print('preflight kmodel ok', (OUT / 'preflight.kmodel').stat().st_size, flush=True)
    train = Planters(DATA, 'train', True); val = Planters(DATA, 'val'); test = Planters(DATA, 'test')
    print('images train/val/test', len(train), len(val), len(test), flush=True)
    loader = DataLoader(train, batch_size=16, shuffle=True, num_workers=0, collate_fn=t.collate)
    opt = torch.optim.AdamW(model.parameters(), lr=.002, weight_decay=.0001)
    sch = torch.optim.lr_scheduler.CosineAnnealingLR(opt, EPOCHS, eta_min=.00008)
    hist = []; best = (-1, -1); start = time.monotonic()
    for ep in range(1, EPOCHS + 1):
        model.train(); losses = []
        for x, y in loader:
            opt.zero_grad(set_to_none=True); loss = t.loss_fn(model(x), y)
            if not torch.isfinite(loss): raise RuntimeError('loss NaN')
            loss.backward(); torch.nn.utils.clip_grad_norm_(model.parameters(), 10); opt.step(); losses.append(float(loss))
        sch.step()
        if ep % 5 == 0 or ep == 1:
            m = t.evaluate_predictions(val, t.inference(model, val, 'cpu'), .25)
            row = dict(epoch=ep, loss=float(np.mean(losses)), val_f1=m['f1'], val_iou=m['mean_matched_iou'],
                       val_center_px320=m['matched_bbox_center_error_original_px_mean'], s=round(time.monotonic() - start))
            hist.append(row); print(json.dumps(row), flush=True)
            sc = (m['f1'], m['mean_matched_iou'] or 0)
            if sc > best: best = sc; torch.save(dict(state=model.state_dict(), epoch=ep), OUT / 'best.pt')
            (OUT / 'history.json').write_text(json.dumps(hist, indent=1))
    ck = torch.load(OUT / 'best.pt', weights_only=True); model.load_state_dict(ck['state'])
    vr = t.inference(model, val, 'cpu')
    cands = [t.evaluate_predictions(val, vr, z) for z in [.15, .2, .25, .3, .35, .4, .5, .6]]
    vm = max(cands, key=lambda m: (m['f1'], m['mean_matched_iou'] or 0, -m['threshold']))
    tm = t.evaluate_predictions(test, t.inference(model, test, 'cpu'), vm['threshold'])
    det = t.export_onnx(model, OUT / 'planter.onnx')
    t.compile_model(OUT / 'planter.onnx', OUT / 'planter.kmodel', DATA / 'images/train', OUT / 'compile_planter.log')
    cfg = dict(classes=['planter', 'unused1', 'unused2'], input_size=[224, 224], camera_size=[320, 240], output_shape=[24, 14, 14],
               anchor_num=3, anchors=t.ANCHORS.reshape(-1).tolist(), threshold=vm['threshold'], nms=.3,
               parameters=det['parameters'], kmodel_bytes=(OUT / 'planter.kmodel').stat().st_size, best_epoch=ck['epoch'],
               train_images=len(train), validation_images=len(val), test_images=len(test), epochs=EPOCHS,
               training_seconds=round(time.monotonic() - start),
               notes=['Nhan tu dong tu template matching, chua duoc nguoi duyet.', '1 video, 1 vi tri dung: chua chung minh tong quat hoa.',
                      'Chia train/val/test theo doan thoi gian cua cung 1 video.'])
    for m in (vm, tm): m.pop('records', None)
    (OUT / 'model_config.json').write_text(json.dumps(cfg, indent=1, ensure_ascii=False), encoding='utf-8')
    (OUT / 'metrics_float.json').write_text(json.dumps(dict(config=cfg, val=vm, test=tm), indent=1), encoding='utf-8')
    print('DONE', json.dumps(dict(best_epoch=ck['epoch'], thr=vm['threshold'], val_f1=vm['f1'], test_f1=tm['f1'],
                                   test_center_px320=tm['matched_bbox_center_error_original_px_mean'])), flush=True)


if __name__ == '__main__':
    main()
