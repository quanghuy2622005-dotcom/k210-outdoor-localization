import cv2, sys
from d212_prep import VIDS, D
REF={'c2':60,'d8':120,'d8xd':60,'t3d6':60,'t4d6':60,'t4d6xd':60}
for n,f in REF.items():
    cap=cv2.VideoCapture(str(D/VIDS[n][0]))
    for i in range(f+1): ok,im=cap.read()
    cv2.imwrite('d212/%s/ref%d.png'%(n,f),im)
    sm=cv2.resize(im,(1600,900))
    for x in range(0,1600,100): cv2.line(sm,(x,0),(x,899),(0,255,255),1); cv2.putText(sm,str(int(x*1.2)),(x+2,14),0,.4,(0,255,255),1)
    for y in range(0,900,100): cv2.line(sm,(0,y),(1599,y),(0,255,255),1); cv2.putText(sm,str(int(y*1.2)),(2,y+14),0,.4,(0,255,255),1)
    cv2.imwrite('d212/%s_grid.jpg'%n,sm,[cv2.IMWRITE_JPEG_QUALITY,85])
