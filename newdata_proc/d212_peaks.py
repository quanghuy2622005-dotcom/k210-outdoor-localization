import numpy as np, pandas as pd, json
from pathlib import Path
O=Path('d212')
for n in ('c2','d8','d8xd','t3d6','t3d6toi','t4d6','t4d6toi','t4d6xd','t4d6xdtoi'):
    m=np.load(O/n/'motion.npz'); ts,dx,dy=m['t'],m['dx'],m['dy']; dt=np.r_[np.diff(ts).mean(),np.diff(ts)]; vr=np.hypot(dx,dy)/1500/np.maximum(dt,1e-3)
    g=pd.read_csv(O/n/'Gyroscope.csv').values; gm=np.linalg.norm(g[:,1:],axis=1); tg=g[:,0]
    def peaks(t,v,k=4,thr=None):
        idx=np.argsort(v)[::-1]; out=[]
        for i in idx:
            if thr and v[i]<thr: break
            if all(abs(t[i]-t[j])>1.5 for j in out): out.append(i)
            if len(out)>=k: break
        return sorted(out)
    pg=peaks(tg,gm,4,4.0); pv=peaks(ts,vr,4,3.0)
    s=json.load(open(O/n/'sync.json'))
    print('%-10s OFF xcorr %+.3f | giat con quay %s | giat video %s'%(n,s['OFF'],[(round(tg[i],2),round(gm[i],1)) for i in pg],[(round(ts[i],2),round(vr[i],1)) for i in pv]))
