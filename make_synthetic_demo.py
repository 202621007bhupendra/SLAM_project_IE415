#!/usr/bin/env python3
"""Create synthetic files to smoke-test the marker-aware pose graph (not project results)."""
import csv, argparse
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from common import T_to_pose_values, write_pose_csv


def pose(x,y,z,yaw):
    T=np.eye(4); T[:3,:3]=Rotation.from_euler('z',yaw).as_matrix(); T[:3,3]=[x,y,z]; return T

def inv(T):
    R=T[:3,:3]; t=T[:3,3]; U=np.eye(4); U[:3,:3]=R.T; U[:3,3]=-R.T@t; return U

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--out',default='data/synthetic'); args=ap.parse_args(); out=Path(args.out); out.mkdir(parents=True,exist_ok=True)
    n=12; ts=np.linspace(0,16,n); truth=[]; vio=[]
    for t in ts:
        a=2*np.pi*t/16
        x=1.5*np.cos(a); y=1.1*np.sin(a); yaw=np.arctan2(1.1*np.cos(a),-1.5*np.sin(a))
        T=pose(x,y,1.0,yaw); truth.append(T)
        # Artificial accumulated drift, deliberately added for software smoke testing only.
        d=t/16
        V=pose(x+0.35*d, y-0.20*d, 1.0+0.03*d, yaw+0.025*d); vio.append(V)
    write_pose_csv(out/'ground_truth.csv',ts,truth); write_pose_csv(out/'poses.csv',ts,vio)
    markers={0:pose(-2,-1.5,1.7,0),1:pose(2,-1.5,1.7,0),2:pose(2,1.5,1.7,0),3:pose(-2,1.5,1.7,0),4:pose(0,0,2.0,0)}
    with open(out/'detections.csv','w',newline='',encoding='utf-8') as f:
        w=csv.writer(f); w.writerow(['timestamp_s','frame_index','marker_id','tx','ty','tz','rx','ry','rz','reprojection_error_px'])
        for i,T in enumerate(truth):
            for mid,L in markers.items():
                if i % 10 < 2: continue # emulate some intervals with absent tags
                Z=inv(T)@L; r=Rotation.from_matrix(Z[:3,:3]).as_rotvec()
                w.writerow([ts[i],i,mid,*Z[:3,3],*r,0.4])
    print(f"Synthetic smoke-test dataset written to {out}. It is not experimental evidence.")

if __name__=='__main__': main()
