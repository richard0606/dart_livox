#!/usr/bin/env python3
# 扇区测距节点
#
# 在雷达坐标系的一个方向扇区内，找最近（或最稠密）的目标并发布距离。
# 输入默认用 FAST-LIO 的 /cloud_registered_body（已运动补偿，传感器系），
# 也可换成任何 sensor_msgs/PointCloud2 话题。
#
# 目标 = 稠密体素的 26 邻域连通簇（L-03，以前只取单个体素，大目标会被切碎）：
# 先按 select 选种子体素（nearest / densest），再取种子所在的整个连通分量。
#
# 输出 std_msgs/Float32MultiArray（输出话题可配）:
#   [0] distance_m       目标簇最近点距离
#   [1] azimuth_deg      方位角 atan2(y, x)
#   [2] elevation_deg    仰角 atan2(z, sqrt(x^2+y^2))
#   [3] x, [4] y, [5] z  目标簇质心（雷达系）
#   [6] point_count      簇内点数
#   [7] cluster_size_m   簇包围盒对角线长度（粗略尺寸）
# 未找到目标时发布空 data。
#
# 参数在 __init__ 里声明一次并缓存（L-04），运行期 ros2 param set 通过回调即时生效。

import math

import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32MultiArray

from lidar_sector_tools.voxel_cluster import largest_component, unique_voxels, unpack_codes


class SectorRangeNode(Node):
    PARAMS = {
        'cloud_topic': '/cloud_registered_body',
        'output_topic': '/lidar/sector_target',
        'scan_topic': '/lidar/sector_scan',
        'sector_count': 12,          # >1 时按方位均分扇区，发布每个扇区的最近距离到 scan_topic
        'az_min_deg': -30.0,
        'az_max_deg': 30.0,
        'el_min_deg': -7.0,
        'el_max_deg': 45.0,
        'range_min_m': 0.5,
        'range_max_m': 40.0,
        'min_height_m': -2.0,        # 目标最低 z（雷达系，向上为正）
        'voxel_size_m': 0.15,
        'min_points': 5,
        # nearest: 最近的稠密体素所在簇；densest: 点数最多的簇（适合找远处大目标）
        'select': 'densest',
    }

    def __init__(self):
        super().__init__('sector_range')

        for name, default in self.PARAMS.items():
            self.declare_parameter(name, default)
        self.p = {name: self.get_parameter(name).value for name in self.PARAMS}
        self.add_on_set_parameters_callback(self._on_param)

        self.sub = self.create_subscription(
            PointCloud2, self.p['cloud_topic'], self.callback, qos_profile_sensor_data)
        self.pub = self.create_publisher(Float32MultiArray, self.p['output_topic'], 10)
        self.scan_pub = self.create_publisher(Float32MultiArray, self.p['scan_topic'], 10)
        self.get_logger().info(
            f"扇区测距: 订阅 {self.p['cloud_topic']} -> 发布 {self.p['output_topic']}")

    def _on_param(self, params):
        """运行期改参数：话题名不允许，其余直接刷新缓存。"""
        result = SetParametersResult(successful=True)
        for prm in params:
            if prm.name.endswith('_topic'):
                result.successful = False
                result.reason = f'{prm.name} 只在启动时生效，运行期不可修改'
                return result
        for prm in params:
            if prm.name in self.p:
                old = self.p[prm.name]
                self.p[prm.name] = prm.value
                self.get_logger().info(f'参数 {prm.name}: {old} -> {prm.value}')
        return result

    def callback(self, msg):
        p = self.p
        try:
            pts = point_cloud2.read_points_numpy(
                msg, field_names=('x', 'y', 'z'), skip_nans=True)
        except Exception as e:  # 点云格式异常时不崩溃
            self.get_logger().warn(f'点云解析失败: {e}', throttle_duration_sec=5.0)
            self.publish_empty()
            return

        if pts is None or len(pts) == 0:
            self.publish_empty()
            return

        x = pts[:, 0].astype(np.float64)
        y = pts[:, 1].astype(np.float64)
        z = pts[:, 2].astype(np.float64)

        horiz = np.hypot(x, y)
        r = np.sqrt(x * x + y * y + z * z)
        az = np.degrees(np.arctan2(y, x))
        el = np.degrees(np.arctan2(z, horiz))

        mask = (
            (az >= p['az_min_deg']) & (az <= p['az_max_deg'])
            & (el >= p['el_min_deg']) & (el <= p['el_max_deg'])
            & (r >= p['range_min_m']) & (r <= p['range_max_m'])
            & (z >= p['min_height_m'])
        )
        if not np.any(mask):
            self.publish_empty()
            return

        xyz = np.stack([x[mask], y[mask], z[mask]], axis=1)

        # 分扇区扫描：每个方位扇区独立取最近稠密簇的距离
        if int(p['sector_count']) > 1:
            self.publish_scan(xyz, int(p['sector_count']))

        found = self._select_cluster(xyz)
        if found is None:
            self.publish_empty()
            return
        dist, centroid, info = found

        out = Float32MultiArray()
        out.data = [
            dist,
            float(math.degrees(math.atan2(centroid[1], centroid[0]))),
            float(math.degrees(math.atan2(centroid[2], math.hypot(centroid[0], centroid[1])))),
            float(centroid[0]), float(centroid[1]), float(centroid[2]),
            float(info['points']), float(info['bbox_diag']),
        ]
        self.pub.publish(out)

    def _select_cluster(self, xyz):
        """稠密体素连通簇 -> 按 select 取目标簇。返回 (最近点距离, 质心, info) 或 None。"""
        voxel = float(self.p['voxel_size_m'])
        min_pts = int(self.p['min_points'])
        codes, counts, inverse = unique_voxels(xyz, voxel)
        found = largest_component(
            unpack_codes(codes), counts, min_points=min_pts,
            select=str(self.p['select']), voxel=voxel)
        if found is None:
            return None
        member, info = found
        sel = member[inverse]
        return float(np.linalg.norm(xyz[sel], axis=1).min()), info['centroid'], info

    def publish_scan(self, xyz, n_sectors):
        """按方位均分扇区，每区发布最近稠密簇的最近点距离（无目标填 -1）。
        数组下标 i 对应方位区间 [-180 + i*360/N, -180 + (i+1)*360/N]。"""
        az = np.degrees(np.arctan2(xyz[:, 1], xyz[:, 0]))
        edges = np.linspace(-180.0, 180.0, n_sectors + 1)
        data = []
        for i in range(n_sectors):
            m = (az >= edges[i]) & (az < edges[i + 1])
            found = self._select_cluster(xyz[m]) if np.any(m) else None
            data.append(-1.0 if found is None else found[0])
        self.scan_pub.publish(Float32MultiArray(data=data))

    def publish_empty(self):
        self.pub.publish(Float32MultiArray())


def main(args=None):
    rclpy.init(args=args)
    node = SectorRangeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
