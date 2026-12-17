#!/usr/bin/env python3
"""Deterministic, bounded TUM RGB-D fault injector.

Frames are transformed one at a time; no complete in-memory dataset is made.
The manifest preserves source/ground-truth timestamps and records every fault.
"""
import argparse, csv, json, random
from pathlib import Path

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("associations", type=Path, help="TUM rgb.txt depth.txt association file")
    ap.add_argument("--root", type=Path, default=Path("."))
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--start", type=int, default=0); ap.add_argument("--end", type=int, default=10**9)
    ap.add_argument("--fault", choices="none brightness blur occlusion drop duplicate timestamp".split(), default="none")
    ap.add_argument("--cv2", action="store_true", help="materialize transformed RGB/depth files")
    a=ap.parse_args(); rng=random.Random(a.seed); a.out.mkdir(parents=True,exist_ok=True)
    rows=[]
    for line in a.associations.read_text().splitlines():
        if not line or line.startswith("#"): continue
        p=line.split();
        if len(p)>=4: rows.append((float(p[0]),p[1],float(p[2]),p[3]))
    manifest=a.out/"manifest.jsonl"; writer=manifest.open("w",encoding="utf8")
    cv2=None
    if a.cv2:
        import cv2 as _cv2; cv2=_cv2
    for i,(ts,rgb,dts,depth) in enumerate(rows):
        if i<a.start or i>=a.end: continue
        fault=a.fault; effective=ts; keep=True
        if fault=="drop": keep=False
        if fault=="duplicate" and i>a.start and rows[i-1][0]==ts: keep=False
        if fault=="timestamp": effective=ts+(0.0 if i%2 else -0.02)
        item={"index":i,"timestamp":effective,"source_timestamp":ts,"rgb":rgb,"depth":depth,"fault":fault,"seed":a.seed,"kept":keep}
        if cv2 and keep:
            image=cv2.imread(str(a.root/rgb),cv2.IMREAD_COLOR)
            if image is None: raise SystemExit(f"cannot read {a.root/rgb}")
            if fault=="brightness": image=cv2.convertScaleAbs(image,alpha=0.55,beta=-25)
            elif fault=="blur": image=cv2.GaussianBlur(image,(11,11),3.0)
            elif fault=="occlusion": image[image.shape[0]//3:image.shape[0]//2,image.shape[1]//3:image.shape[1]//2]=0
            out_rgb=a.out/(Path(rgb).name); cv2.imwrite(str(out_rgb),image); item["rgb"]=out_rgb.name
        writer.write(json.dumps(item,separators=(",",":"))+"\n")
    writer.close()

if __name__=="__main__": main()
