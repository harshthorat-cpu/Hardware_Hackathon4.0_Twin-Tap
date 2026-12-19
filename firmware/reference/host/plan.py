"""Generate a reviewable TwinTap test list from a known-good design."""
import argparse, csv, math, re
from itertools import combinations
from pathlib import Path

def points(file):
    if file.suffix.lower()=='.csv':
        with file.open(encoding='utf-8-sig',newline='') as f:
            for r in csv.DictReader(f):
                yield r['pad'],r['net'],float(r['x']),float(r['y'])
        return
    lines=file.read_text(encoding='ascii').splitlines()
    if not any(s.startswith('P  UNITS CUST 0') for s in lines):
        raise ValueError('Use KiCad IPC-D-356A CUST 0 or an approved pad CSV')
    for line in lines:
        if not line.startswith('327'):continue
        net,ref,pin=line[3:17].strip(),line[20:26].strip(),line[27:31].strip()
        match=re.search(r'A01X([+-]\d+)Y([+-]\d+)X(\d+)Y(\d+)R\d+\s+S[02]',line)
        if not match or not pin or not ref or not net or net.upper() in ('N/C','NC'):continue
        x,y,w,h=[int(v)*.00254 for v in match.groups()]
        if min(w,h or w)<1.5:continue
        yield ref+'.'+pin,net,x,y

def registered(data,center,angle):
    c,s=math.cos(math.radians(angle)),math.sin(math.radians(angle))
    for name,net,x,y in data:
        dx,dy=x-center[0],y-center[1]
        yield name,net,round(c*dx-s*dy,3),round(s*dx+c*dy,3)

def accessible(x,y,left):
    d=76+(x if left else -x)
    return abs(x)<=25 and abs(y)<=20 and 58<=math.hypot(d,y)<=96 and abs(math.atan2(y,d))<=math.radians(15)

def write(data,file,mode):
    if len(data)>250:raise ValueError('Select <=250 approved test points')
    if len(data)<2:raise ValueError('Need at least two eligible pads')
    if len({p[0] for p in data})!=len(data):raise ValueError('Duplicate pad IDs. Use approved CSV.')
    if any(not p[0] or not p[1] or not all(map(math.isfinite,p[2:])) for p in data):
        raise ValueError('Missing or invalid pad information')
    accepted=skipped=0
    with file.open('w',newline='',encoding='utf8') as f, file.with_suffix('.skipped.csv').open('w',newline='',encoding='utf8') as g:
        good,bad=csv.writer(f),csv.writer(g)
        for writer in [good,bad]:writer.writerow('mode ax ay bx by left right net_a net_b'.split())
        for a,b in combinations(sorted(data,key=lambda p:p[2]),2):
            cmd='CONT' if a[1]==b[1] else 'ISO'
            if mode not in ('ALL',cmd):continue
            ok=b[2]-a[2]>=12 and accessible(*a[2:],True) and accessible(*b[2:],False)
            (good if ok else bad).writerow([cmd,*a[2:],*b[2:],a[0],b[0],a[1],b[1]])
            accepted+=int(ok);skipped+=int(not ok)
    print(f'{len(data)} candidate pads, {accepted} planned pairs, {skipped} unreachable pairs. Review scope before running.')
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('input',type=Path)
    p.add_argument('--out',type=Path,default=Path('job.csv'))
    p.add_argument('--mode',choices=['ALL','CONT','ISO'],default='ALL')
    p.add_argument('--center',nargs=2,type=float,required=True,metavar=('CX','CY'))
    p.add_argument('--angle',type=float,default=0)
    args=p.parse_args()
    if args.input.resolve() in (args.out.resolve(),args.out.with_suffix('.skipped.csv').resolve()):p.error('Choose another output')
    write(list(registered(points(args.input),args.center,args.angle)),args.out,args.mode)
