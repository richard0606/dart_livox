#!/usr/bin/env python3
"""记录 FAST-LIO 里程计 (/Odometry) 为 CSV：t,x,y,z。

用法: traj_recorder.py <输出.csv> [话题名]
每写一行就 flush（L-08）：以前只在最后 close 时落盘，被 kill -9 / 崩溃时整个文件是空的，
eval_closure.sh 就会报"没有采到轨迹"。
"""
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


class TrajRecorder(Node):
    def __init__(self, path, topic):
        super().__init__('traj_recorder')
        self.count = 0
        # 行缓冲：每行 write 后立即 flush，进程被杀也不丢已采数据
        self.f = open(path, 'w', buffering=1)
        self.f.write('t,x,y,z\n')
        self.create_subscription(Odometry, topic, self.cb, 50)

    def cb(self, msg):
        p = msg.pose.pose.position
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.f.write(f'{t:.3f},{p.x:.4f},{p.y:.4f},{p.z:.4f}\n')
        self.count += 1

    def close(self):
        try:
            self.f.flush()
            self.f.close()
        except Exception:
            pass


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/traj.csv'
    topic = sys.argv[2] if len(sys.argv) > 2 else '/Odometry'
    rclpy.init()
    node = TrajRecorder(out, topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        print(f'[traj_recorder] {node.count} 行 -> {out}', file=sys.stderr)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
