import cv2, glob, numpy as np
for n in ('c2','d8','d8xd','t3d6','t4d6','t4d6xd'):
    fs=sorted(glob.glob('d212/%s/f*.jpg'%n)); ims=[]
    for p in fs:
        im=cv2.resize(cv2.imread(p),(320,180)); cv2.putText(im,p[-9:-4],(4,16),0,.5,(0,255,255),1); ims.append(im)
    while len(ims)%6: ims.append(np.zeros_like(ims[0]))
    cv2.imwrite('d212/%s_sheet.jpg'%n,np.vstack([np.hstack(ims[i:i+6]) for i in range(0,len(ims),6)]),[cv2.IMWRITE_JPEG_QUALITY,75])
