#!/usr/bin/env python3
"""Generate printable ArUco markers (DICT_6X6_1000 by default)."""
import argparse
from pathlib import Path
import cv2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="data/markers")
    ap.add_argument("--ids", nargs="+", type=int, default=list(range(10)))
    ap.add_argument("--pixels", type=int, default=800)
    ap.add_argument("--dictionary", default="DICT_6X6_1000")
    args = ap.parse_args()
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("OpenCV ArUco module unavailable. Install opencv-contrib-python.")
    aruco = cv2.aruco
    if not hasattr(aruco, args.dictionary):
        raise ValueError(f"Unknown dictionary: {args.dictionary}")
    dictionary = aruco.getPredefinedDictionary(getattr(aruco, args.dictionary))
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    for marker_id in args.ids:
        if marker_id < 0 or marker_id >= dictionary.bytesList.shape[0]:
            raise ValueError(f"Marker ID {marker_id} is outside dictionary range")
        if hasattr(aruco, "generateImageMarker"):
            image = aruco.generateImageMarker(dictionary, marker_id, args.pixels)
        else:
            image = aruco.drawMarker(dictionary, marker_id, args.pixels)
        path = out / f"aruco_{marker_id:04d}.png"
        if not cv2.imwrite(str(path), image):
            raise IOError(f"Could not write {path}")
        print(path)
    print("Print each image without resizing; measure the black-square side after printing.")

if __name__ == "__main__":
    main()
