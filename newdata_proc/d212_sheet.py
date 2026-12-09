import cv2, glob, numpy as np, os
vids=sorted(glob.glob('*/*.mp4')); tiles=[]
for v in vids:
    c=cv2.VideoCapture(v); n=int(c.get(7)); fps=c.get(5); w=c.get(3); h=c.get(4)
    ts=[]
    for k in range(min(n,400)):
        ok=c.grab(); ts.append(c.get(cv2.CAP_PROP_POS_MSEC))
    dt=np.diff(ts); print('%-22s %5d khung %.2f fps %dx%d  %.1f s  dt cv %.3f'%(v,n,fps,w,h,n/fps,dt.std()/dt.mean()))
    c.set(cv2.CAP_PROP_POS_FRAMES,n//3); ok,f=c.read()
    im=cv2.resize(f,(480,270)); cv2.putText(im,v.replace(os.sep,'/'),(5,22),0,.6,(0,255,255),2); tiles.append(im)
while len(tiles)%3: tiles.append(np.zeros_like(tiles[0]))
cv2.imwrite('../newdata_proc/d212_sheet.jpg',np.vstack([np.hstack(tiles[i:i+3]) for i in range(0,len(tiles),3)]))
