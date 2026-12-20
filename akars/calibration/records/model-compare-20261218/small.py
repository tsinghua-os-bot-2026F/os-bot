from pathlib import Path
import csv
import numpy as np
from PIL import Image
out=Path(__file__).resolve().parent
root=out.parents[3]
src=[(root/'docs/image-1'/name,x,y) for name,x,y in [('B120--30.jpg',208,190),('B120-0.jpg',328,192),('B120-30.jpg',455,194)]]
src.append((root/'akars/calibration/race-samples/160cm.jpg',307,179))
def packed(im):
    y,u,v=im.convert('YCbCr').split()
    return y.tobytes()+b''.join(p.resize((p.width//2,p.height),Image.Resampling.BOX).tobytes() for p in (u,v))
with (out/'small.i422').open('wb') as full,(out/'tiles.i422').open('wb') as crops,(out/'small.csv').open('w',newline='',encoding='utf8') as meta:
    writer=csv.writer(meta)
    writer.writerow(['id','group','source','x','y','diameter_proxy','shift'])
    i=0
    for d in [12,14,16]:
        for f,x,y in src:
            for u in [0.15,0.85]:
                w,h=round(640*d/28),round(360*d/28)
                ox,oy=round((640-w)*u),round(194-y*h/360)
                a=np.array(Image.open(f).convert('RGB').resize((w,h),Image.Resampling.LANCZOS))
                a=np.pad(a,((oy,360-h-oy),(ox,640-w-ox),(0,0)),mode='edge')
                for blur in [1,5]:
                    outim=a
                    if blur>1:
                        tmp=np.pad(a,((0,0),(2,2),(0,0)),mode='edge').astype('uint16')
                        outim=((sum(tmp[:,j:j+640] for j in range(blur))+2)//blur).astype('uint8')
                    im=Image.fromarray(outim)
                    writer.writerow([i,'still' if blur==1 else 'blur5',f.relative_to(root).as_posix(),round(ox+x*w/640),round(oy+y*h/360),d,u])
                    full.write(packed(im))
                    for left in (0,256):crops.write(packed(im.crop((left,80,left+384,304))))
                    i+=1
print('samples',i,flush=True)
