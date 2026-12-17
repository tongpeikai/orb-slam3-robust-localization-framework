#!/usr/bin/env python3
"""Small SE(3)-only TUM trajectory evaluator; no scale fitting."""
import argparse, math
from pathlib import Path
import numpy as np

def read(p):
    a=[]
    for line in Path(p).read_text().splitlines():
        if not line or line.lstrip().startswith('#'): continue
        x=line.split()
        if len(x)>=8: a.append([float(v) for v in x[:8]])
    return np.asarray(a)
def quat(q):
    x,y,z,w=q; n=math.sqrt(x*x+y*y+z*z+w*w)
    x,y,z,w=x/n,y/n,z/n,w/n
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def main():
    ap=argparse.ArgumentParser(); ap.add_argument("estimate"); ap.add_argument("groundtruth"); a=ap.parse_args()
    e,g=read(a.estimate),read(a.groundtruth); pairs=[]
    for row in e:
        j=np.argmin(abs(g[:,0]-row[0])) if len(g) else -1
        if j>=0 and abs(g[j,0]-row[0])<=0.02: pairs.append((row,g[j]))
    if len(pairs)<2: print('{"available":false,"reason":"insufficient_timestamp_pairs"}'); return
    # Align translation and rotation with the first matched pose only: SE(3), no scale.
    et,gt=pairs[0][0],pairs[0][1]; Re=quat(et[4:8]); Rg=quat(gt[4:8]); R=Rg@Re.T; t=gt[1:4]-R@et[1:4]
    errs=[]; rpe=[]
    for x,y in pairs:
        p=R@x[1:4]+t; errs.append(np.linalg.norm(p-y[1:4]))
    for k in range(1,len(pairs)):
        dx=R@(pairs[k][0][1:4]-pairs[k-1][0][1:4]); dg=pairs[k][1][1:4]-pairs[k-1][1][1:4]; rpe.append(np.linalg.norm(dx-dg))
    ate=float(np.sqrt(np.mean(np.square(errs))))
    rpe_rmse=float(np.sqrt(np.mean(np.square(rpe)))) if rpe else float("nan")
    print('{"available":true,"pairs":%d,"ate_rmse":%.9g,"rpe_rmse":%.9g,"coverage":%.9g}'%(len(pairs),ate,rpe_rmse,len(pairs)/max(1,len(e))))
if __name__=="__main__": main()
