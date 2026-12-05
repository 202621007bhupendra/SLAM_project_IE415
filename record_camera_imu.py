#!/usr/bin/env python3
"""Record webcam video, frame timestamps and a serial IMU stream.

Serial protocol: one line per sample: ax,ay,az,gx,gy,gz
Units: acceleration m/s^2 and angular velocity rad/s, expressed in the IMU frame.
"""
import argparse, csv, queue, threading, time
from pathlib import Path
import cv2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="data/run01")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--fps", type=float, default=20.0)
    ap.add_argument("--serial-port", required=True, help="e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    args = ap.parse_args()
    try:
        import serial
    except ImportError as e:
        raise SystemExit("Install pyserial: pip install pyserial") from e
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened(): raise RuntimeError("Could not open camera")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)); h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    writer = cv2.VideoWriter(str(out / "camera.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), args.fps, (w, h))
    if not writer.isOpened(): raise RuntimeError("Could not create video file")
    ser = serial.Serial(args.serial_port, args.baud, timeout=0.1)
    q = queue.Queue(maxsize=10000); stop = threading.Event()
    t0 = time.monotonic()
    def read_imu():
        while not stop.is_set():
            try:
                line = ser.readline().decode("utf-8", errors="ignore").strip()
                if not line: continue
                vals = [float(x.strip()) for x in line.split(",")]
                if len(vals) != 6: continue
                item = (time.monotonic() - t0, *vals)
                try: q.put_nowait(item)
                except queue.Full: print("WARN: IMU queue full; sample dropped")
            except (ValueError, OSError):
                continue
    th = threading.Thread(target=read_imu, daemon=True); th.start()
    imu_path = out / "imu.csv"; frame_path = out / "frames.csv"
    n = 0
    try:
        with open(imu_path, "w", newline="", encoding="utf-8") as fi, open(frame_path, "w", newline="", encoding="utf-8") as ff:
            wi = csv.writer(fi); wf = csv.writer(ff)
            wi.writerow(["timestamp_s", "ax_mps2", "ay_mps2", "az_mps2", "gx_rps", "gy_rps", "gz_rps"])
            wf.writerow(["frame_index", "timestamp_s"])
            print("Recording. Press q in the camera window to stop.")
            while True:
                ok, frame = cap.read()
                if not ok: break
                ts = time.monotonic() - t0
                writer.write(frame); wf.writerow([n, f"{ts:.9f}"]); n += 1
                while not q.empty():
                    row = q.get(); wi.writerow([f"{v:.9f}" for v in row])
                cv2.imshow("IE415 recording - press q to stop", frame)
                if cv2.waitKey(1) & 0xFF == ord('q'): break
            while not q.empty(): wi.writerow([f"{v:.9f}" for v in q.get()])
    finally:
        stop.set(); th.join(timeout=1.0); ser.close(); cap.release(); writer.release(); cv2.destroyAllWindows()
    print(f"Saved {n} frames and IMU data under {out}")
    print("Check timestamps, rates, units, axis directions and camera-IMU time offset before VIO.")

if __name__ == "__main__": main()
