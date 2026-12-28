#!/usr/bin/env python3
"""Evaluate TUM trajectories with first-pose SE(3) alignment and no scale fit."""
import argparse, math, json
from pathlib import Path
import numpy as np

def read(path):
    rows=[]
    for line in Path(path).read_text().splitlines():
        if not line or line.lstrip().startswith('#'): continue
        x=line.split()
        if len(x)>=8:
            try: rows.append([float(v) for v in x[:8]])
            except ValueError: pass
    return np.asarray(rows, dtype=float).reshape((-1,8)) if rows else np.empty((0,8))

def quat(q):
    x,y,z,w=q; n=math.sqrt(float(np.dot(q,q)))
    if not math.isfinite(n) or n==0: raise ValueError("invalid quaternion")
    x,y,z,w=q/n
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("estimate"); ap.add_argument("groundtruth")
    ap.add_argument("--expected-frames",type=int,default=None)
    ap.add_argument("--tolerance",type=float,default=0.02)
    a=ap.parse_args(); e,g=read(a.estimate),read(a.groundtruth)
    expected=a.expected_frames if a.expected_frames is not None else len(e)
    result={"available":False,"estimate_frames":int(len(e)),"gt_frames":int(len(g)),
            "expected_frames":int(expected),"matched_pairs":0,"output_coverage":0.0,
            "gt_match_rate":0.0,"duplicate_estimate_timestamps":0,
            "alignment":"first_matched_pose_se3_no_scale","rpe_definition":"consecutive_translation_rmse"}
    if expected<=0 or len(e)==0 or len(g)==0:
        result["reason"]="empty_trajectory"; print(json.dumps(result,separators=(',',':'))); return
    unique=[]; seen=set()
    for row in e:
        ts=row[0]
        if ts in seen: result["duplicate_estimate_timestamps"]+=1; continue
        seen.add(ts); unique.append(row)
    pairs=[]
    for row in unique:
        j=int(np.argmin(abs(g[:,0]-row[0])))
        if abs(g[j,0]-row[0])<=a.tolerance: pairs.append((row,g[j]))
    result["matched_pairs"]=len(pairs)
    result["output_coverage"]=len(pairs)/float(expected)
    result["gt_match_rate"]=len(pairs)/float(len(g))
    if len(pairs)<2:
        result["reason"]="insufficient_timestamp_pairs"; print(json.dumps(result,separators=(',',':'))); return
    et,gt=pairs[0]; Re=quat(et[4:8]); Rg=quat(gt[4:8]); R=Rg@Re.T; t=gt[1:4]-R@et[1:4]
    aligned=[R@x[1:4]+t for x,_ in pairs]; gtpos=[y[1:4] for _,y in pairs]
    errs=[np.linalg.norm(x-y) for x,y in zip(aligned,gtpos)]
    rpe=[np.linalg.norm((aligned[k]-aligned[k-1])-(gtpos[k]-gtpos[k-1])) for k in range(1,len(pairs))]
    result.update(available=True,ate_rmse=float(np.sqrt(np.mean(np.square(errs))),),
                  rpe_rmse=float(np.sqrt(np.mean(np.square(rpe)))))
    print(json.dumps(result,separators=(',',':')))
if __name__=="__main__": main()
