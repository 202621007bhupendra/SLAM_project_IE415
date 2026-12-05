#!/usr/bin/env python3
"""Plot baseline/corrected trajectories and marker map in a common world frame."""
import argparse, csv
from pathlib import Path
import matplotlib.pyplot as plt
from common import read_pose_csv


def read_markers(path):
    rows=[]
    if not path: return rows
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f): rows.append((int(r["marker_id"]), float(r["tx"]), float(r["ty"]), float(r["tz"])))
    return rows

def main():
    ap=argparse.ArgumentParser(); ap.add_argument("--baseline", required=True); ap.add_argument("--corrected", required=True)
    ap.add_argument("--map", required=True); ap.add_argument("--out", default="results/trajectory_map.png"); args=ap.parse_args()
    _, a=read_pose_csv(args.baseline); _, b=read_pose_csv(args.corrected); marks=read_markers(args.map)
    A=[T[:3,3] for T in a]; B=[T[:3,3] for T in b]
    fig=plt.figure(figsize=(10,8)); ax=fig.add_subplot(111, projection="3d")
    ax.plot([p[0] for p in A],[p[1] for p in A],[p[2] for p in A],label="VIO baseline")
    ax.plot([p[0] for p in B],[p[1] for p in B],[p[2] for p in B],label="VIO + ArUco graph")
    if marks:
        ax.scatter([p[1] for p in marks],[p[2] for p in marks],[p[3] for p in marks],marker="^",s=70,label="ArUco landmarks")
        for mid,x,y,z in marks: ax.text(x,y,z,str(mid))
    ax.set_xlabel("X (m)"); ax.set_ylabel("Y (m)"); ax.set_zlabel("Z (m)"); ax.set_title("IE415 Visual-Inertial SLAM")
    ax.legend(); ax.grid(True); fig.tight_layout(); Path(args.out).parent.mkdir(parents=True,exist_ok=True); fig.savefig(args.out,dpi=180); print(args.out)

if __name__ == "__main__": main()
