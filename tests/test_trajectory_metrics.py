#!/usr/bin/env python3
import tempfile
from pathlib import Path
import sys
import json
import subprocess
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import trajectory_metrics as tm

def pose(t,x): return f"{t} {x} 0 0 0 0 0 1\n"

def main():
    with tempfile.TemporaryDirectory() as d:
        root=Path(d); est=root/"est.txt"; gt=root/"gt.txt"
        est.write_text(pose(1,0)+pose(2,1)+pose(2,1)+pose(3,2))
        gt.write_text(pose(1,0)+pose(2,1)+pose(3,2)+pose(4,3))
        e,g=tm.read(est),tm.read(gt)
        def check(condition, message):
            if not condition: raise RuntimeError(message)
        check(len(e)==4 and len(g)==4, "trajectory parsing")
        unique=[]; seen=set(); duplicates=0
        for row in e:
            if row[0] in seen: duplicates+=1
            else: seen.add(row[0]); unique.append(row)
        check(duplicates==1 and len(unique)==3, "duplicate timestamp handling")
        check(len(g)==4, "ground truth parsing")
        empty=root/"empty.txt"; empty.write_text("")
        check(len(tm.read(empty))==0, "empty trajectory")
        known=root/"known.txt"; known.write_text(pose(1,0)+pose(2,1)+pose(3,2))
        out=subprocess.check_output([sys.executable, str(Path(__file__).parents[1]/"tools"/"trajectory_metrics.py"), str(known), str(gt), "--expected-frames", "4"], text=True)
        result=json.loads(out)
        check(result["matched_pairs"]==3, "known matching")
        check(result["output_coverage"]==0.75 and result["gt_match_rate"]==0.75, "coverage rates")
        check(abs(result["ate_rmse"]) < 1e-12 and abs(result["rpe_rmse"]) < 1e-12, "known ATE/RPE")
    print("trajectory_metrics boundary checks passed")

if __name__ == "__main__": main()

