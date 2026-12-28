#!/usr/bin/env python3
import tempfile
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import trajectory_metrics as tm

def pose(t,x): return f"{t} {x} 0 0 0 0 0 1\n"

def main():
    with tempfile.TemporaryDirectory() as d:
        root=Path(d); est=root/"est.txt"; gt=root/"gt.txt"
        est.write_text(pose(1,0)+pose(2,1)+pose(2,1)+pose(3,2))
        gt.write_text(pose(1,0)+pose(2,1)+pose(3,2)+pose(4,3))
        e,g=tm.read(est),tm.read(gt)
        assert len(e)==4 and len(g)==4
        unique=[]; seen=set(); duplicates=0
        for row in e:
            if row[0] in seen: duplicates+=1
            else: seen.add(row[0]); unique.append(row)
        assert duplicates==1 and len(unique)==3
        assert len(g)==4
        empty=root/"empty.txt"; empty.write_text("")
        assert len(tm.read(empty))==0
    print("trajectory_metrics boundary checks passed")

if __name__ == "__main__": main()
