#!/usr/bin/env python3
"""Create TUM RGB-D associations by nearest timestamp, with an explicit bound."""
import argparse
from pathlib import Path

def load(p):
    out=[]
    for line in Path(p).read_text().splitlines():
        x=line.split()
        if len(x)>=2 and not x[0].startswith('#'): out.append((float(x[0]),x[1]))
    return out

ap=argparse.ArgumentParser(); ap.add_argument('rgb'); ap.add_argument('depth'); ap.add_argument('out'); ap.add_argument('--max-dt',type=float,default=.02); a=ap.parse_args()
rgb,dep=load(a.rgb),load(a.depth); j=0; rows=[]
for t,p in rgb:
    while j+1<len(dep) and abs(dep[j+1][0]-t)<=abs(dep[j][0]-t): j+=1
    if j<len(dep) and abs(dep[j][0]-t)<=a.max_dt: rows.append(f'{t:.9f} {p} {dep[j][0]:.9f} {dep[j][1]}')
Path(a.out).write_text('\n'.join(rows)+'\n')
print(f'associations={len(rows)} rgb={len(rgb)} depth={len(dep)} max_dt={a.max_dt}')
