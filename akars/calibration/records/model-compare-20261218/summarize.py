"""Summarize the SG2002 replay logs in this directory. No board connection."""
from pathlib import Path
import csv
from statistics import median

out = Path(__file__).resolve().parent
models = ['384', '512', '640', 'roi']
def readmeta(filename):
    with (out / filename).open(encoding='utf8') as stream:
        return list(csv.DictReader(stream))

def samples(log):
    rows = []
    for line in (out / log).read_text().splitlines():
        if not line.startswith('sample,'):
            continue
        _, i, repeat, pre, fwd, post, total, n, *boxes = line.split(',')
        assert len(boxes) == 5*int(n)
        hits = [tuple(map(float, boxes[j:j+5])) for j in range(0,len(boxes),5)]
        rows.append((int(i),int(repeat),[int(t)/1000 for t in (pre,fwd,post,total)],hits))
    assert len(rows)%2 == 0
    for a,b in zip(rows[::2],rows[1::2]):
        assert a[0]==b[0] and (a[1],b[1])==(0,1) and a[3]==b[3]
    return rows

def match(m,boxes):
    if int(m['x']):
        boxes = [b for b in boxes if abs(b[1]-int(m['x']))<10 and abs(b[2]-int(m['y']))<10]
    return max(boxes,default=(0,)*5)

def crop_hit(m,boxes,left):
    valid=[]
    for score,x,y,w,h in boxes:
        if (8<=w<=64 and 8<=h<=64 and .65<=w/h<=1.5 and w/2+1<x<383-w/2
            and h/2+1<y<223-h/2 and 145<=y+80<=250):
            valid.append((score,x+left,y+80,w,h))
    return match(m,valid)

def effective(b):
    score,x,y,w,h=b
    if score<.5: return None
    if y+h/2<356 and w-h<=20: return w*h/230400
    if x-w/2>4 and x+w/2<636 and .55<=h/w<=1.08: return max(w*h,w*w)/230400
    return None

def write(name, items):
    with (out/name).open('w',newline='',encoding='utf-8-sig') as stream:
        writer=csv.DictWriter(stream,fieldnames=items[0].keys())
        writer.writeheader()
        writer.writerows(items)

timings=[]
for tag in models:
    times = [r[2] for suffix in ('','b') for r in samples(tag+suffix+'.log')]
    pre,fwd,post,total = [round(median(t),3) for t in zip(*times)]
    item = dict(model=tag, measures=len(times),pre_ms=pre,tpu_ms=fwd,post_ms=post,model_ms=total,
                serial_hsv_ms='',parallel_hsv_ms='',paired_saving_ms='')
    if tag!='roi':
        log=(out/('parallel'+tag+'.log')).read_text()
        assert 'matched 70' in log
        pairs=[l.split(',') for l in log.splitlines() if l.startswith('pair,')]
        serial,para=[{int(l[1]): int(l[7])/1000 for l in pairs if l[3]==k} for k in ('false','true')]
        assert len(serial)==len(para)==70
        item.update(serial_hsv_ms=round(median(serial.values()),3),
                    parallel_hsv_ms=round(median(para.values()),3),
                    paired_saving_ms=round(median(serial[k]-para[k] for k in serial),3))
    timings.append(item)
write('timings.csv',timings)
weak={int(m['case']):(int(m['left']),r[3]) for m,r in zip(readmeta('weak.csv'),samples('weak.log')[::2])}
for suffix,filename in [('', 'inputs.csv'),('b','small.csv')]:
    rows=readmeta(filename)
    hits=[[r[3] for r in samples(tag+suffix+'.log')[::2]] for tag in models]
    assert all(len(r)==len(rows) for r in hits[:3])
    results=[]
    for i,m in enumerate(rows):
        row=dict(m)
        best=[match(m,r[i]) for r in hits[:3]]
        for tag,(sc,x,y,w,h) in zip(models,best):
            row[tag+'_score']=sc
            row[tag+'_x']=x
            row[tag+'_width']=w
            row[tag+'_area']=round(effective((sc,x,y,w,h)),5) if effective((sc,x,y,w,h)) else ''
        row['tile_L_score']=row['tile_R_score']=row['weak_center_score']=''
        if m['group']!='grip':
            for j,code in enumerate(('L','R')):
                row['tile_'+code+'_score']=crop_hit(m,hits[3][2*i+j],256*j)[0]
            if suffix and i in weak:
                offset,boxes=weak[i]
                row['weak_center_score']=crop_hit(m,boxes,offset)[0]
        results.append(row)
    write('small-results.csv' if suffix else 'photo-results.csv',results)
    if suffix:
        for d in ['12','14','16','all']:
            sub=[r for r in results if d=='all' or r['diameter_proxy']==d]
            print(d, len(sub), [sum(r[k+'_score']>=.5 for r in sub) for k in models[:3]],
                  sum(max(r['tile_L_score'],r['tile_R_score'])>=.5 for r in sub))
        misses=[r for r in results if r['384_score']<.5]
        print('384 misses',len(misses),'weak-centered',sum((r['weak_center_score'] or 0)>=.5 for r in misses))
    else:
        for kind in ('real','scaled','negative','grip'):
            sub=[r for r in results if r['group']==kind]
            print(kind,len(sub), [sum(r[k+'_score']>=.5 for r in sub) for k in models[:3]])
        selected=[r for r in results if r['group']=='grip']
        print('512 width shift',median(r['512_width']-r['384_width'] for r in selected))
        for k in models[:3]:
            old=[r for r in selected if .38<=(r['384_area'] or 0)<.43]
            print(k,'old area retained',len(old),sum(.38<=(r[k+'_area'] or 0)<.43 for r in old))
