#!/usr/bin/env python3
"""Detect ArUco markers in a video and estimate T_camera_marker for every detection."""
import argparse, csv
from pathlib import Path
import cv2
import numpy as np


def load_calibration(path):
    fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not fs.isOpened(): raise FileNotFoundError(path)
    K = fs.getNode("camera_matrix").mat(); D = fs.getNode("distortion_coefficients").mat()
    fs.release()
    if K is None or D is None: raise ValueError("camera.yaml must contain camera_matrix and distortion_coefficients")
    return K, D


def make_detector(dictionary):
    aruco = cv2.aruco
    params = aruco.DetectorParameters()
    if hasattr(aruco, "ArucoDetector"):
        det = aruco.ArucoDetector(dictionary, params)
        return lambda gray: det.detectMarkers(gray)
    return lambda gray: aruco.detectMarkers(gray, dictionary, parameters=params)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", required=True)
    ap.add_argument("--frames", help="frames.csv from recorder; if omitted timestamps use frame_index/FPS")
    ap.add_argument("--camera-yaml", default="config/camera.yaml")
    ap.add_argument("--marker-length-m", type=float, required=True, help="measured outer black-square side in metres")
    ap.add_argument("--dictionary", default="DICT_6X6_1000")
    ap.add_argument("--out", default="data/run01")
    args = ap.parse_args()
    if args.marker_length_m <= 0: raise ValueError("Marker length must be positive")
    K, D = load_calibration(args.camera_yaml)
    aruco = cv2.aruco; dictionary = aruco.getPredefinedDictionary(getattr(aruco, args.dictionary))
    detect = make_detector(dictionary)
    times = {}
    if args.frames:
        with open(args.frames, newline="", encoding="utf-8") as f:
            for r in csv.DictReader(f): times[int(r["frame_index"])] = float(r["timestamp_s"])
    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened(): raise RuntimeError(f"Cannot open {args.video}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    half = args.marker_length_m / 2.0
    obj = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], dtype=np.float32)
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    detections = out / "detections.csv"
    annotated = cv2.VideoWriter(str(out / "aruco_annotated.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), fps,
                                (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))))
    rows = 0; frame_index = 0
    try:
        with open(detections, "w", newline="", encoding="utf-8") as f:
            wr = csv.writer(f)
            wr.writerow(["timestamp_s", "frame_index", "marker_id", "tx", "ty", "tz", "rx", "ry", "rz", "reprojection_error_px"])
            while True:
                ok, image = cap.read()
                if not ok: break
                ts = times.get(frame_index, frame_index / fps)
                gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
                corners, ids, rejected = detect(gray)
                if ids is not None:
                    for c, marker_id in zip(corners, ids.flatten()):
                        image_points = c.reshape(4, 2).astype(np.float32)
                        okp, rvec, tvec = cv2.solvePnP(obj, image_points, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                        if not okp: continue
                        projected, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
                        err = float(np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - image_points) ** 2, axis=1))))
                        r = rvec.reshape(3); t = tvec.reshape(3)
                        wr.writerow([f"{ts:.9f}", frame_index, int(marker_id), *[f"{v:.9f}" for v in t],
                                     *[f"{v:.9f}" for v in r], f"{err:.5f}"])
                        cv2.drawFrameAxes(image, K, D, rvec, tvec, args.marker_length_m * 0.5)
                        cv2.putText(image, f"ID {int(marker_id)} {t[2]:.2f}m", tuple(image_points[0].astype(int)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                        rows += 1
                    aruco.drawDetectedMarkers(image, corners, ids)
                annotated.write(image); frame_index += 1
    finally:
        cap.release(); annotated.release()
    print(f"Processed {frame_index} frames; wrote {rows} observations to {detections}")
    print("Detection pose convention: T_camera_marker (marker coordinates transformed into camera coordinates).")

if __name__ == "__main__": main()
