#!/usr/bin/env python3
"""Convert T_world_imu poses into T_world_camera using calibrated T_imu_camera."""
import argparse, csv, json
from pathlib import Path
import numpy as np
from common import read_pose_csv, write_pose_csv


def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--imu-poses',required=True); ap.add_argument('--extrinsic-json',required=True)
    ap.add_argument('--out',default='data/run01/poses.csv'); args=ap.parse_args()
    obj=json.loads(Path(args.extrinsic_json).read_text(encoding='utf-8'))
    T_imu_camera=np.asarray(obj['T_imu_camera'],dtype=float)
    if T_imu_camera.shape!=(4,4) or not np.allclose(T_imu_camera[3],[0,0,0,1],atol=1e-6):
        raise ValueError('T_imu_camera must be a 4x4 homogeneous transform')
    ts, imu_poses=read_pose_csv(args.imu_poses)
    camera_poses=[T @ T_imu_camera for T in imu_poses]
    write_pose_csv(args.out,ts,camera_poses)
    print(f'Converted {len(ts)} poses to T_world_camera and wrote {args.out}')

if __name__=='__main__': main()
