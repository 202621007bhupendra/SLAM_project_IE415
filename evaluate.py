#!/usr/bin/env python3
"""Compare an estimated trajectory with independent ground truth using nearest timestamps."""
import argparse, csv, json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from common import read_pose_csv, nearest_index


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--estimated", required=True)
    ap.add_argument("--ground-truth", required=True)
    ap.add_argument("--out", default="results/evaluation")
    ap.add_argument("--max-dt", type=float, default=0.05)
    args = ap.parse_args()
    te, Pe = read_pose_csv(args.estimated); tg, Pg = read_pose_csv(args.ground_truth)
    errors = []; orientation_errors_deg = []; aligned = []
    for i, t in enumerate(te):
        j = nearest_index(tg, t)
        if abs(tg[j] - t) > args.max_dt: continue
        d = Pe[i][:3, 3] - Pg[j][:3, 3]
        errors.append(float(np.linalg.norm(d)))
        dR = Pg[j][:3, :3].T @ Pe[i][:3, :3]
        orientation_errors_deg.append(float(np.degrees(np.linalg.norm(Rotation.from_matrix(dR).as_rotvec()))))
        aligned.append((t, d))
    if not errors: raise RuntimeError("No timestamp pairs; check shared time basis or increase --max-dt deliberately")
    e = np.asarray(errors); eo = np.asarray(orientation_errors_deg)
    # Endpoint drift is evaluated relative to the first aligned position error vector.
    endpoint = float(np.linalg.norm(aligned[-1][1]))
    drift_change = float(np.linalg.norm(aligned[-1][1] - aligned[0][1]))
    stats = {"matched_samples": len(e), "mean_position_error_m": float(e.mean()),
             "median_position_error_m": float(np.median(e)), "rmse_position_error_m": float(np.sqrt(np.mean(e**2))),
             "max_position_error_m": float(e.max()), "mean_orientation_error_deg": float(eo.mean()),
             "rmse_orientation_error_deg": float(np.sqrt(np.mean(eo**2))), "max_orientation_error_deg": float(eo.max()),
             "endpoint_position_error_m": endpoint,
             "endpoint_drift_change_m": drift_change}
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    (out / "metrics.json").write_text(json.dumps(stats, indent=2), encoding="utf-8")
    with open(out / "position_errors.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f); w.writerow(["timestamp_s", "position_error_m", "orientation_error_deg"])
        w.writerows([[f"{t:.9f}", f"{v:.9f}", f"{a:.9f}"] for (t, _), v, a in zip(aligned, e, eo)])
    print(json.dumps(stats, indent=2))

if __name__ == "__main__": main()
