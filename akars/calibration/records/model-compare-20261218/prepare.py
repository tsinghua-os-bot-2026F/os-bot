from pathlib import Path
from PIL import Image
import csv,numpy as np,math
root=Path(__file__).resolve().parents[4]
out=Path(__file__).resolve().parent
data=root/'akars/calibration/field-data'
reference=root/'docs/image-1'
src=[(reference/'B120--30.jpg',208,190),(reference/'B120-0.jpg',328,192),(reference/'B120-30.jpg',455,194),(root/'akars/calibration/race-samples/160cm.jpg',307,179)]
entries=[]
def add(path,group,x=0,y=0,diam=0,u=0):
    im=Image.open(path).convert('RGB')
    assert im.size==(640,360)
    if diam:
        # Geometric size proxy only. Shrink the whole photo and extend the outermost pixel.
        scale=diam/28
        w,h=round(640*scale),round(360*scale)
        ox,oy=round((640-w)*u),round(194-y*h/360)
        assert 0<=ox<=640-w and 0<=oy<=360-h
        a=np.array(im.resize((w,h),Image.Resampling.LANCZOS))
        im=Image.fromarray(np.pad(a,((oy,360-h-oy),(ox,640-w-ox),(0,0)),mode='edge'))
        x,y=round(ox+x*w/640),round(oy+y*h/360)
    entries.append((group,str(path.relative_to(root)).replace(chr(92),'/'),x,y,diam,u,im))
for f,x,y in src:add(f,'real',x,y)
for d in [20,22,16]:
    for f,x,y in src:
        for u in (0.15,0.85):add(f,'scaled',x,y,d,u)
for f in sorted(reference.glob('K*.jpg')): add(f,'negative')
for f in sorted(data.glob('grip-20*/*/before.jpg')):add(f,'grip')
def packed(im):
    y,u,v=im.convert('YCbCr').split()
    return y.tobytes()+b''.join(p.resize((p.width//2,p.height),Image.Resampling.BOX).tobytes() for p in (u,v))
with (out/'full.i422').open('wb') as full,(out/'crops.i422').open('wb') as crops,(out/'inputs.csv').open('w',newline='',encoding='utf8') as meta:
    writer=csv.writer(meta);writer.writerow(['id','group','source','x','y','diameter_proxy','shift'])
    for i,(*record,im) in enumerate(entries):
        writer.writerow([i]+record)
        full.write(packed(im))
        if record[0]!='grip':
            for left in (0,256):crops.write(packed(im.crop((left,80,left+384,304))))
print('full',len(entries),'crop',(out/'crops.i422').stat().st_size//(384*224*2))
