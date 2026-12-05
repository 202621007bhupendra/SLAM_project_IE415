#!/usr/bin/env python3
"""Subscribe to OpenVINS nav_msgs/Odometry and export T_world_imu poses to CSV."""
import argparse, csv
from pathlib import Path


def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--topic',default='/odomimu'); ap.add_argument('--origin-ns-file',required=True)
    ap.add_argument('--out',default='data/run01/imu_poses.csv'); ap.add_argument('--duration',type=float,default=0.0,help='0 means run until Ctrl+C')
    args=ap.parse_args()
    try:
        import rclpy
        from nav_msgs.msg import Odometry
    except ImportError as e: raise SystemExit('Run after sourcing ROS 2 and building OpenVINS.') from e
    origin_ns=int(Path(args.origin_ns_file).read_text(encoding='utf-8').strip())
    out=Path(args.out); out.parent.mkdir(parents=True,exist_ok=True)
    rclpy.init(); node=rclpy.create_node('ie415_openvins_pose_exporter')
    f=open(out,'w',newline='',encoding='utf-8'); w=csv.writer(f); w.writerow(['timestamp_s','tx','ty','tz','qx','qy','qz','qw'])
    count=0; start=node.get_clock().now().nanoseconds
    def callback(msg):
        nonlocal count
        stamp_ns=int(msg.header.stamp.sec)*1_000_000_000+int(msg.header.stamp.nanosec)
        p=msg.pose.pose.position; q=msg.pose.pose.orientation
        rel=(stamp_ns-origin_ns)*1e-9
        w.writerow([f'{rel:.9f}',p.x,p.y,p.z,q.x,q.y,q.z,q.w]); f.flush(); count+=1
    sub=node.create_subscription(Odometry,args.topic,callback,20)
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=0.1)
            if args.duration>0 and (node.get_clock().now().nanoseconds-start)*1e-9>=args.duration: break
    except KeyboardInterrupt: pass
    finally:
        node.destroy_subscription(sub); f.close(); node.destroy_node(); rclpy.shutdown()
    print(f'Wrote {count} IMU poses to {out}. OpenVINS odomimu is T_world_imu; convert it to T_world_camera before using camera-relative marker measurements.')

if __name__=='__main__': main()
