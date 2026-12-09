import numpy as np, onnxruntime as ort, cv2, json, importlib.util
from pathlib import Path
spec=importlib.util.spec_from_file_location('t08','../k210_kpu_landmark_upgrade/08_train_tiny_yolo.py'); t=importlib.util.module_from_spec(spec); spec.loader.exec_module(t)
cfg=json.load(open('yolo/run_all/model_config.json',encoding='utf-8')); t.ANCHORS=np.array(cfg['anchors'],np.float32).reshape(3,2)
s=ort.InferenceSession('yolo/run_all/planter.onnx',providers=['CPUExecutionProvider'])
tiles=[]
for stem in ('cu_f0950','cu_f1012','cu_f0300','data2_f1244'):
    p=Path('yolo/pool/images')/(stem+'.jpg')
    if not p.exists(): continue
    im=cv2.imread(str(p)); x=cv2.resize(cv2.cvtColor(im,cv2.COLOR_BGR2RGB),(224,224)).astype(np.float32).transpose(2,0,1)[None]/255
    dets=t.decode(s.run(None,{'image':x})[0][0],cfg['threshold']); big=cv2.resize(im,(640,480))
    for l in (Path('yolo/pool/labels')/(stem+'.txt')).read_text().split('\n'):
        if l.strip():
            _,cx,cy,w,h=map(float,l.split()); cv2.rectangle(big,(int((cx-w/2)*640),int((cy-h/2)*480)),(int((cx+w/2)*640),int((cy+h/2)*480)),(0,255,0),2)
    for d in dets:
        b=d['box']; cv2.rectangle(big,(int(b[0]*640/224),int(b[1]*480/224)),(int(b[2]*640/224),int(b[3]*480/224)),(0,0,255),1)
    cv2.putText(big,stem+' xanh=nhan, do=phat hien',(5,22),0,.6,(0,255,255),2); tiles.append(big)
cv2.imwrite('gt_check.jpg',np.vstack([np.hstack(tiles[i:i+2]) for i in range(0,len(tiles)-1,2)]))
print(len(tiles))
