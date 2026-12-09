import numpy as np, onnxruntime as ort, cv2, json, importlib.util, collections, os
from pathlib import Path
spec=importlib.util.spec_from_file_location('t08','../k210_kpu_landmark_upgrade/08_train_tiny_yolo.py'); t=importlib.util.module_from_spec(spec); spec.loader.exec_module(t)
cfg=json.load(open('yolo/run_all/model_config.json',encoding='utf-8')); t.ANCHORS=np.array(cfg['anchors'],np.float32).reshape(3,2)
s=ort.InferenceSession('yolo/run_all/planter.onnx',providers=['CPUExecutionProvider'])
fp=collections.Counter(); n=collections.Counter(); ex={}
for p in sorted(Path('yolo/all/images/val').glob('*.jpg')):
    im=cv2.imread(str(p)); x=cv2.resize(cv2.cvtColor(im,cv2.COLOR_BGR2RGB),(224,224)).astype(np.float32).transpose(2,0,1)[None]/255
    dets=t.decode(s.run(None,{'image':x})[0][0],cfg['threshold'])
    lp=Path('yolo/all/labels/val')/(p.stem+'.txt')
    gt=[[float(v)*224 for v in l.split()[1:]] for l in lp.read_text().split('\n') if l.strip()]
    vid=p.stem.split('_f')[0]; n[vid]+=1
    for d in dets:
        b=d['box']; cx,cy=(b[0]+b[2])/2,(b[1]+b[3])/2
        if not any(abs(cx-g[0])<g[2] and abs(cy-g[1])<g[3] for g in gt):
            fp[vid]+=1
            if vid not in ex or len(ex[vid])<2: ex.setdefault(vid,[]).append((p,b))
print('so anh val:',dict(n)); print('hop thua:',dict(fp))
tiles=[]
for vid,lst in ex.items():
    for p,b in lst:
        im=cv2.resize(cv2.imread(str(p)),(448,336)); x1,y1,x2,y2=[int(v*2) for v in (b[0]*320/224,b[1]*240/224,b[2]*320/224,b[3]*240/224)]
        cv2.rectangle(im,(x1-5,y1-5),(x2+5,y2+5),(0,0,255),2); cv2.putText(im,p.stem,(5,20),0,.6,(0,255,255),2); tiles.append(im)
while len(tiles)%3: tiles.append(np.zeros_like(tiles[0]))
cv2.imwrite('fp_check.jpg',np.vstack([np.hstack(tiles[i:i+3]) for i in range(0,len(tiles),3)]))
