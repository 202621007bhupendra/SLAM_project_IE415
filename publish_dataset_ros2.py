#!/usr/bin/env python3
"""Replay camera.mp4 + frames.csv + imu.csv as ROS 2 Image/CameraInfo/Imu topics.

Run in a ROS 2 Python environment. Then record the topics with ros2 bag record.
IMU CSV units and axis conventions must already be correct.
"""
import argparse, csv, time
from pathlib import Path
import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dataset', required=True, help='Directory containing camera.mp4, frames.csv, imu.csv')
    ap.add_argument('--camera-yaml', default='config/camera.yaml')
    ap.add_argument('--rate', type=float, default=1.0, help='Playback speed multiplier')
    ap.add_argument('--image-topic', default='/cam0/image_raw')
    ap.add_argument('--info-topic', default='/cam0/camera_info')
    ap.add_argument('--imu-topic', default='/imu0')
    args = ap.parse_args()
    if args.rate <= 0: raise ValueError('--rate must be positive')
    try:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image, CameraInfo, Imu
    except ImportError as e:
        raise SystemExit('Run this script inside a sourced ROS 2 Python environment with sensor_msgs installed.') from e
    dataset = Path(args.dataset)
    fs = cv2.FileStorage(args.camera_yaml, cv2.FILE_STORAGE_READ)
    if not fs.isOpened(): raise FileNotFoundError(args.camera_yaml)
    K = fs.getNode('camera_matrix').mat(); D = fs.getNode('distortion_coefficients').mat(); fs.release()
    if K is None or D is None: raise ValueError('camera YAML is missing calibration values')
    with open(dataset/'frames.csv', newline='', encoding='utf-8') as f:
        frames = [(int(r['frame_index']), float(r['timestamp_s'])) for r in csv.DictReader(f)]
    with open(dataset/'imu.csv', newline='', encoding='utf-8') as f:
        imu_rows = [(float(r['timestamp_s']), float(r['ax_mps2']), float(r['ay_mps2']), float(r['az_mps2']),
                     float(r['gx_rps']), float(r['gy_rps']), float(r['gz_rps'])) for r in csv.DictReader(f)]
    if not frames or not imu_rows: raise RuntimeError('Dataset must contain both camera frames and IMU samples')
    cap = cv2.VideoCapture(str(dataset/'camera.mp4'))
    if not cap.isOpened(): raise RuntimeError('Cannot open camera.mp4')
    first_ok, first_frame = cap.read()
    if not first_ok: raise RuntimeError('Video has no frames')
    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
    h, w = first_frame.shape[:2]
    events = [(t, 0, i) for i, t in frames] + [(r[0], 1, j) for j, r in enumerate(imu_rows)]
    events.sort(key=lambda x: (x[0], x[1]))
    rclpy.init()
    node = rclpy.create_node('ie415_dataset_replayer')
    image_pub = node.create_publisher(Image, args.image_topic, qos_profile_sensor_data)
    info_pub = node.create_publisher(CameraInfo, args.info_topic, qos_profile_sensor_data)
    imu_pub = node.create_publisher(Imu, args.imu_topic, qos_profile_sensor_data)
    # Give graph discovery time before data playback starts.
    for _ in range(20): rclpy.spin_once(node, timeout_sec=0.05)
    start_host = time.monotonic(); start_ros_ns = node.get_clock().now().nanoseconds
    (dataset / 'ros_time_origin_ns.txt').write_text(str(start_ros_ns), encoding='utf-8')
    last_frame_index = -1; current_frame = None
    try:
        for ts, typ, idx in events:
            due = start_host + ts / args.rate
            delay = due - time.monotonic()
            if delay > 0: time.sleep(delay)
            stamp_ns = start_ros_ns + int(ts * 1e9)
            sec, nsec = divmod(stamp_ns, 1_000_000_000)
            if typ == 0:
                # Consume video frames in order.
                while last_frame_index < idx:
                    ok, current_frame = cap.read()
                    if not ok: raise RuntimeError(f'Video ended before frame {idx}')
                    last_frame_index += 1
                msg = Image(); msg.header.frame_id = 'cam0'; msg.header.stamp.sec = int(sec); msg.header.stamp.nanosec = int(nsec)
                msg.height, msg.width = current_frame.shape[:2]; msg.encoding = 'bgr8'; msg.is_bigendian = 0
                msg.step = int(current_frame.shape[1] * 3); msg.data = np.ascontiguousarray(current_frame).tobytes()
                image_pub.publish(msg)
                ci = CameraInfo(); ci.header = msg.header; ci.width = w; ci.height = h; ci.distortion_model = 'plumb_bob'
                ci.d = D.reshape(-1).astype(float).tolist(); ci.k = K.reshape(-1).astype(float).tolist()
                ci.r = np.eye(3).reshape(-1).astype(float).tolist()
                ci.p = [K[0,0], K[0,1]*0, K[0,2], 0.0, K[1,0]*0, K[1,1], K[1,2], 0.0, K[2,0]*0, K[2,1]*0, K[2,2], 0.0]
                info_pub.publish(ci)
            else:
                r = imu_rows[idx]
                msg = Imu(); msg.header.frame_id = 'imu0'; msg.header.stamp.sec = int(sec); msg.header.stamp.nanosec = int(nsec)
                msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = r[1:4]
                msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = r[4:7]
                msg.orientation_covariance[0] = -1.0
                imu_pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        cap.release(); node.destroy_node(); rclpy.shutdown()
    print(f'Published {len(frames)} images and {len(imu_rows)} IMU samples.')
    print('Now run OpenVINS against the recorded ROS 2 bag. Keep the same timestamp origin when exporting poses.csv.')

if __name__ == '__main__': main()
