#!/usr/bin/env python3
"""Calibrate a camera from chessboard images and save OpenCV YAML parameters."""
import argparse, glob
from pathlib import Path
import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", required=True, help="Glob, e.g. calibration_images/*.jpg")
    ap.add_argument("--cols", type=int, default=9, help="Inner chessboard corners across")
    ap.add_argument("--rows", type=int, default=6, help="Inner chessboard corners down")
    ap.add_argument("--square-mm", type=float, required=True, help="Measured square side in mm")
    ap.add_argument("--out", default="config/camera.yaml")
    args = ap.parse_args()
    files = sorted(glob.glob(args.images))
    if not files:
        raise FileNotFoundError(f"No calibration images matched: {args.images}")
    pattern = (args.cols, args.rows)
    obj = np.zeros((args.rows * args.cols, 3), np.float32)
    obj[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2)
    obj *= args.square_mm / 1000.0
    object_points, image_points = [], []
    image_size = None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4)
    for fn in files:
        image = cv2.imread(fn)
        if image is None:
            print(f"WARN: cannot read {fn}"); continue
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        image_size = (gray.shape[1], gray.shape[0])
        found, corners = cv2.findChessboardCorners(gray, pattern)
        if found:
            refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            object_points.append(obj.copy()); image_points.append(refined)
            print(f"Accepted: {fn}")
        else:
            print(f"Not detected: {fn}")
    if len(object_points) < 10:
        raise RuntimeError(f"Need at least 10 useful views; got {len(object_points)}")
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(object_points, image_points, image_size, None, None)
    out = Path(args.out); out.parent.mkdir(parents=True, exist_ok=True)
    fs = cv2.FileStorage(str(out), cv2.FILE_STORAGE_WRITE)
    fs.write("camera_matrix", K); fs.write("distortion_coefficients", D)
    fs.write("image_width", int(image_size[0])); fs.write("image_height", int(image_size[1]))
    fs.write("reprojection_error_px", float(rms)); fs.release()
    print(f"Saved {out}; RMS reprojection error = {rms:.4f} px; image size = {image_size}")

if __name__ == "__main__":
    main()
