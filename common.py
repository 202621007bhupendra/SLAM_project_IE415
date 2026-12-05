"""Shared CSV and SE(3) helpers for the IE415 visual-inertial SLAM project."""
from __future__ import annotations
import csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

POSE_COLUMNS = ["timestamp_s", "tx", "ty", "tz", "qx", "qy", "qz", "qw"]


def pose_row_to_T(row):
    t = np.array([float(row["tx"]), float(row["ty"]), float(row["tz"])], dtype=float)
    q = np.array([float(row["qx"]), float(row["qy"]), float(row["qz"]), float(row["qw"])], dtype=float)
    if not np.all(np.isfinite(t)) or not np.all(np.isfinite(q)) or np.linalg.norm(q) < 1e-10:
        raise ValueError("Invalid position or quaternion in pose row")
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(q / np.linalg.norm(q)).as_matrix()
    T[:3, 3] = t
    return T


def T_to_pose_values(T):
    q = Rotation.from_matrix(T[:3, :3]).as_quat()  # x,y,z,w
    return [*T[:3, 3].tolist(), *q.tolist()]


def params_to_T(params):
    p = np.asarray(params, dtype=float)
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(p[3:6]).as_matrix()
    T[:3, 3] = p[:3]
    return T


def T_to_params(T):
    return np.r_[T[:3, 3], Rotation.from_matrix(T[:3, :3]).as_rotvec()]


def read_pose_csv(path):
    rows = []
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            rows.append((float(row["timestamp_s"]), pose_row_to_T(row)))
    rows.sort(key=lambda x: x[0])
    if len(rows) < 2:
        raise ValueError(f"At least two poses are required in {path}")
    stamps = np.array([r[0] for r in rows])
    if np.any(np.diff(stamps) <= 0):
        raise ValueError("Pose timestamps must be strictly increasing")
    return stamps, [r[1] for r in rows]


def write_pose_csv(path, stamps, poses):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(POSE_COLUMNS)
        for ts, T in zip(stamps, poses):
            w.writerow([f"{float(ts):.9f}", *[f"{v:.9f}" for v in T_to_pose_values(T)]])


def nearest_index(sorted_stamps, t):
    j = int(np.searchsorted(sorted_stamps, t))
    if j <= 0:
        return 0
    if j >= len(sorted_stamps):
        return len(sorted_stamps) - 1
    return j if abs(sorted_stamps[j] - t) < abs(sorted_stamps[j - 1] - t) else j - 1
