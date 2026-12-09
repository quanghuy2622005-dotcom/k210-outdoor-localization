import numpy as np, datetime as dt, sys
from common import enu
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from pathlib import Path
D=Path('../Data2_12')
for key,f in (('c2','c2/gnss_log_2026_12_02_17_46_31.txt'),('xd','d8xd/gnss_log_2026_12_02_18_33_18.txt')):
    a=np.array([(int(p[8])/1000,float(p[2]),float(p[3]),float(p[6]),float(p[5]) if p[5] else np.nan) for p in (l.split(',') for l in open(D/f,encoding='utf-8',errors='ignore') if l.startswith('Fix,'))])
    xy=np.array([enu(la,lo,a[:,1].mean(),a[:,2].mean()) for la,lo in a[:,1:3]])
    tz=dt.timezone(dt.timedelta(hours=7))
    fig,ax=plt.subplots(1,2,figsize=(13,4.5))
    t=(a[:,0]-a[0,0])/60
    ax[0].plot(t,xy[:,0],label='E'); ax[0].plot(t,xy[:,1],label='N'); ax[0].plot(t,a[:,3],label='accuracy',alpha=.6); ax[0].legend(); ax[0].set_xlabel('phut tu '+dt.datetime.fromtimestamp(a[0,0],tz).strftime('%H:%M:%S')); ax[0].grid(alpha=.3)
    sc=ax[1].scatter(xy[:,0],xy[:,1],c=t,s=4,cmap='viridis'); plt.colorbar(sc,ax=ax[1],label='phut'); ax[1].set_aspect('equal'); ax[1].grid(alpha=.3)
    fig.tight_layout(); fig.savefig('d212/gnss_%s.png'%key,dpi=90)

    for m in range(0,int(t[-1])+1):
        s=(t>=m)&(t<m+1)
        if s.sum(): print(key,dt.datetime.fromtimestamp(a[s][0,0],tz).strftime('%H:%M'),'E %7.1f N %7.1f acc %4.1f speed %.2f'%(xy[s,0].mean(),xy[s,1].mean(),a[s,3].mean(),np.nanmean(a[s,4])))
