#!/usr/bin/env python3
# DART 雷达目标检测节点
#
# 面向飞镖场景：在雷达系的一个方向扇区内同时检测两类目标
#   1) 固定目标：距离约 20~30m 的地面/基地目标，输出距离与方位；
#   2) 空中目标：高于雷达若干米（默认 4m 以上）的飞行物，输出位置、速度、轨迹与落点。
#
# 坐标约定（L-05）
#   body 系  ：x 前、y 左、z 上，原点在雷达，与 /cloud_registered_body 一致。
#   world 系 ：FAST-LIO 的里程计系（/cloud_registered、/Odometry 的 child=body、parent=camera_init），
#              以 FAST-LIO 启动位姿为原点，所以 world z≈雷达启动时刻的高度基准。
#   - 扇区方位/仰角门限在 body 系做（假设雷达固定在发射器上，扇区中心即发射方向，见 README）；
#   - 高度门限 air_min_height_m 用 world z（重力对齐，发射器俯仰不影响"高于雷达多少米"）；
#   - 跟踪、速度估计、抛体拟合全部在 world 系做（雷达/发射器微动不会污染轨迹），
#     发布时再把位置/速度/落点转回 body 系，发射器可直接使用。
#
# 输出话题（均可配）：
#   /lidar/fixed_target  Float32MultiArray [distance, az_deg, el_deg, x, y, z, points, bbox_diag]   body 系
#   /lidar/air_target    Float32MultiArray [x, y, z, vx, vy, vz, points, age_s]                     body 系
#   /lidar/air_path      nav_msgs/Path      （空中目标最近 N 帧轨迹，world 系）
#   /lidar/impact_point  Float32MultiArray [x, y, z, remaining_s, residual_m, n]                    body 系
# 没有目标时对应话题发布空数组 / 空 Path（每个点云帧都会发，下游可据此做心跳）。
#
# 背景扣除（L-01）
#   启动后先学习 bg_learn_s 秒静态场景（L-02：从第一次同时拿到 odom+世界系点云开始计时），
#   之后只有落在"非背景体素"里的点才算动态候选；命中数按"体素×帧"计（一个体素一帧最多 +1），
#   不再按点数累加，避免一个 20 点的体素一帧就顶满阈值、或者噪声体素被单点反复触发。

import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32MultiArray

from lidar_sector_tools.voxel_cluster import (
    codes_in_sorted, insert_sorted, largest_component, unique_voxels, unpack_codes, voxelize)


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def quat_to_rot(q):
    """geometry_msgs/Quaternion -> 3x3 旋转矩阵 R（body->world）。"""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class DartLidarTargets(Node):
    # 参数名 -> 默认值。只在这里声明一次，运行期读 self.p 缓存（L-04），
    # 通过 ros2 param set 修改时由 _on_param 回调刷新缓存。
    PARAMS = {
        'cloud_topic': '/cloud_registered_body',
        'world_cloud_topic': '/cloud_registered',
        'odom_topic': '/Odometry',
        'fixed_topic': '/lidar/fixed_target',
        'air_topic': '/lidar/air_target',
        'path_topic': '/lidar/air_path',
        # 背景扣除：世界系体素累积静态背景，只有新出现的点才算动态目标
        'use_background': True,
        'bg_learn_s': 5.0,            # 学习背景的时长（从首次拿到 odom+点云起算）
        'bg_voxel_m': 0.25,
        'bg_max_voxels': 3000000,
        # 缓慢更新背景：体素连续出现这么多帧后并入背景（0=不更新）。
        # 雷达小幅移动后，新视角下原本静止的物体会慢慢被重新学习为背景；
        # 飞行物只出现几帧，达不到这个阈值，不会被误吸收。
        'bg_update_hits': 30,
        'dynamic_hits': 2,            # 连续出现多少帧才确认为动态（每体素每帧最多 +1）
        'dynamic_ttl_s': 2.0,         # 动态候选记忆时长
        'odom_timeout_s': 1.0,        # odom 超过这么久没更新就不做世界系处理
        # 扇区：中心 0=正前方，180=反装；半宽默认 ±30°
        'az_center_deg': 0.0,
        'az_half_width_deg': 30.0,
        'el_min_deg': -7.0,
        'el_max_deg': 52.0,
        # 固定目标：约 25m 左右
        'fixed_range_min_m': 18.0,
        'fixed_range_max_m': 32.0,
        'fixed_voxel_m': 0.4,
        'fixed_min_points': 8,
        # 空中目标：高于雷达约 6m（world z）
        'air_min_height_m': 4.0,
        'air_max_range_m': 100.0,
        'air_voxel_m': 0.3,
        'air_min_points': 2,
        'air_assoc_gate_m': 3.0,
        'air_max_age_s': 1.5,
        'air_path_len': 60,
        # 落点预测：用轨迹拟合抛体运动，预测与目标高度平面的交点
        'impact_topic': '/lidar/impact_point',
        'impact_z_target_m': 0.0,     # 目标平面高度（world z；雷达启动高度为 0）
        'impact_fit_points': 12,      # 参与拟合的最近轨迹点数
        'impact_min_points': 4,       # 最少点数才预测
        'impact_max_residual_m': 1.0,  # 残差超过则不发布（0=不过滤）
        'gravity': 9.81,
    }

    def __init__(self):
        super().__init__('dart_lidar_targets')

        for name, default in self.PARAMS.items():
            self.declare_parameter(name, default)
        self.p = {name: self.get_parameter(name).value for name in self.PARAMS}
        self.add_on_set_parameters_callback(self._on_param)

        self.fixed_pub = self.create_publisher(Float32MultiArray, self.p['fixed_topic'], 10)
        self.air_pub = self.create_publisher(Float32MultiArray, self.p['air_topic'], 10)
        self.path_pub = self.create_publisher(Path, self.p['path_topic'], 10)
        self.impact_pub = self.create_publisher(Float32MultiArray, self.p['impact_topic'], 10)

        self.sub = self.create_subscription(
            PointCloud2, self.p['cloud_topic'], self.callback, qos_profile_sensor_data)
        self.world_sub = self.create_subscription(
            PointCloud2, self.p['world_cloud_topic'], self.callback_world, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(
            Odometry, self.p['odom_topic'], self.callback_odom, qos_profile_sensor_data)

        # ---- 状态 ----
        self.latest_odom = None
        self.latest_odom_t = 0.0
        self.odom_R = np.eye(3)
        self.odom_t = np.zeros(3)

        self.learn_start = None            # L-02：首次同时拿到 odom + 世界系点云的时刻
        self._learn_buf = []               # 学习期累积的体素 code，学习结束一次性合并
        self.bg_codes = np.zeros(0, dtype=np.int64)   # 有序唯一的静态背景体素 code
        self.dyn_hits = {}                 # 动态候选体素 code -> 连续命中帧数
        self.dyn_last = {}                 # 动态候选体素 code -> 最后出现时间

        self.prev_air = None               # (x, y, z, t) world 系
        self.air_vel = np.zeros(3)         # world 系
        self.track_age = 0.0
        self.track = deque(maxlen=int(self.p['air_path_len']))   # [(x, y, z, t)] world 系

        self.get_logger().info(
            f"雷达目标检测: 订阅 {self.p['cloud_topic']} / {self.p['world_cloud_topic']}, "
            f"扇区中心 {self.p['az_center_deg']}°, 背景扣除 "
            f"{'开' if self.p['use_background'] else '关'}")

    # ---------------- 参数（L-04） ----------------
    def _on_param(self, params):
        result = SetParametersResult(successful=True)
        for prm in params:
            name = prm.name
            if name not in self.p:
                continue                      # use_sim_time 等框架参数，不归本节点管
            if name.endswith('_topic'):
                result.successful = False
                result.reason = f'{name} 只在启动时生效，运行期不可修改'
                break
        if not result.successful:
            return result
        for prm in params:
            if prm.name in self.p:
                old = self.p[prm.name]
                self.p[prm.name] = prm.value
                if prm.name == 'air_path_len':
                    self.track = deque(self.track, maxlen=max(int(prm.value), 1))
                elif prm.name == 'use_background' and old != prm.value:
                    self._reset_background()
                self.get_logger().info(f'参数 {prm.name}: {old} -> {prm.value}')
        return result

    def _reset_background(self):
        self.learn_start = None
        self._learn_buf = []
        self.bg_codes = np.zeros(0, dtype=np.int64)
        self.dyn_hits.clear()
        self.dyn_last.clear()

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------- 点云读取 ----------------
    @staticmethod
    def read_xyz(msg):
        try:
            pts = point_cloud2.read_points_numpy(
                msg, field_names=('x', 'y', 'z'), skip_nans=True)
        except Exception as e:
            return None, e
        if pts is None or len(pts) == 0:
            return np.zeros((0, 3)), None
        return pts[:, :3].astype(np.float64), None

    # ---------------- 雷达系点云：固定目标 / （无背景时）空中目标 ----------------
    def callback(self, msg):
        xyz, err = self.read_xyz(msg)
        if err is not None:
            self.get_logger().warn(f'点云解析失败: {err}', throttle_duration_sec=5.0)
            return
        if len(xyz) == 0:
            self.publish_empty(msg.header)
            return

        x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        r = np.sqrt(x * x + y * y + z * z)
        az = np.degrees(np.arctan2(y, x))
        el = np.degrees(np.arctan2(z, np.hypot(x, y)))
        sector = self._sector_mask(az, el)

        self.detect_fixed(xyz, r, sector)
        # 开背景扣除时，空中目标由世界系回调负责（排除静态结构）
        if not self.p['use_background']:
            self.detect_air_body(xyz, r, sector, msg.header)

    def _sector_mask(self, az_deg, el_deg):
        d_az = np.abs(wrap_deg(az_deg - float(self.p['az_center_deg'])))
        return ((d_az <= float(self.p['az_half_width_deg']))
                & (el_deg >= float(self.p['el_min_deg']))
                & (el_deg <= float(self.p['el_max_deg'])))

    # ---------------- 里程计 ----------------
    def callback_odom(self, msg):
        self.latest_odom = msg
        self.latest_odom_t = self._now()
        self.odom_R = quat_to_rot(msg.pose.pose.orientation)
        p = msg.pose.pose.position
        self.odom_t = np.array([p.x, p.y, p.z])

    def world_to_body(self, pts_world):
        """世界系点 -> body 系：R^T (p - t)。"""
        return (np.asarray(pts_world, dtype=np.float64) - self.odom_t) @ self.odom_R

    def body_to_world(self, pts_body):
        return np.asarray(pts_body, dtype=np.float64) @ self.odom_R.T + self.odom_t

    # ---------------- 背景扣除（世界系，L-01/L-02） ----------------
    def callback_world(self, msg):
        if not self.p['use_background']:
            return
        now = self._now()
        if self.latest_odom is None or now - self.latest_odom_t > float(self.p['odom_timeout_s']):
            self.get_logger().warn(
                '尚未收到 /Odometry 或已超时，跳过世界系处理', throttle_duration_sec=5.0)
            return
        xyz, _ = self.read_xyz(msg)
        if xyz is None or len(xyz) == 0:
            return

        if self.learn_start is None:
            self.learn_start = now                  # L-02：从这里开始学
            self.get_logger().info(
                f"背景学习开始，{float(self.p['bg_learn_s']):.1f}s 后开始检测动态目标")
        learn_s = float(self.p['bg_learn_s'])
        if learn_s > 0.0 and now - self.learn_start < learn_s:
            # 学习期：把当前场景全部记为静态背景，同时照常发空消息（心跳）
            codes = np.unique(self._voxel_codes(xyz))
            if len(codes):
                self._learn_buf.append(codes)
            self._publish_air_empty(msg.header)
            return
        if self._learn_buf:
            self._finish_learning()

        self._update_background(xyz, now)
        dyn_mask = self._dynamic_mask(xyz)
        if not np.any(dyn_mask):
            self._decay_air(now)
            self._publish_air_empty(msg.header)
            return

        # 动态点 -> body 系做扇区/距离筛选；world z 做高度筛选（L-05）
        pts_w = xyz[dyn_mask]
        pts_b = self.world_to_body(pts_w)
        bx, by, bz = pts_b[:, 0], pts_b[:, 1], pts_b[:, 2]
        r = np.sqrt(bx * bx + by * by + bz * bz)
        az = np.degrees(np.arctan2(by, bx))
        el = np.degrees(np.arctan2(bz, np.hypot(bx, by)))
        mask = (self._sector_mask(az, el)
                & (pts_w[:, 2] >= float(self.p['air_min_height_m']))
                & (r <= float(self.p['air_max_range_m'])))
        if not np.any(mask):
            self._decay_air(now)
            self._publish_air_empty(msg.header)
            return

        found = self._cluster_world(pts_w[mask], float(self.p['air_voxel_m']),
                                    int(self.p['air_min_points']))
        if found is None:
            self._decay_air(now)
            self._publish_air_empty(msg.header)
            return
        centroid_w, info = found
        self._update_air_track(centroid_w, now, msg.header, info['points'])

    def _finish_learning(self):
        merged = np.unique(np.concatenate(self._learn_buf)) if self._learn_buf else np.zeros(0, np.int64)
        self._learn_buf = []
        max_vox = int(self.p['bg_max_voxels'])
        if len(merged) > max_vox:
            self.get_logger().warn(
                f'背景体素 {len(merged)} 超过上限 {max_vox}，截断；请增大 bg_voxel_m 或 bg_max_voxels')
            merged = merged[:max_vox]
        self.bg_codes = merged
        self.get_logger().info(f'背景学习完成：{len(self.bg_codes)} 个体素')

    def _update_background(self, xyz, now):
        """逐体素维护命中计数（每体素每帧最多 +1），吸收长期驻留的体素进背景。"""
        codes = self._voxel_codes(xyz)
        cand = np.unique(codes[~codes_in_sorted(codes, self.bg_codes)])
        ttl = float(self.p['dynamic_ttl_s'])

        # 过期动态候选清理
        for c in [c for c, t in self.dyn_last.items() if now - t > ttl]:
            self.dyn_last.pop(c, None)
            self.dyn_hits.pop(c, None)

        seen = set()
        for c in cand.tolist():
            seen.add(c)
            self.dyn_hits[c] = self.dyn_hits.get(c, 0) + 1
            self.dyn_last[c] = now

        # 本帧未出现的候选逐帧衰减，避免一次噪声就长期有效
        for c in [c for c in self.dyn_hits if c not in seen]:
            self.dyn_hits[c] -= 1
            if self.dyn_hits[c] <= 0:
                self.dyn_hits.pop(c, None)
                self.dyn_last.pop(c, None)

        # 缓慢并入背景：连续出现足够久的体素视为静态（L-01：按帧计数，不再被点数撑爆）
        update_hits = int(self.p['bg_update_hits'])
        if update_hits > 0:
            absorb = [c for c in seen if self.dyn_hits[c] >= update_hits]
            if absorb:
                max_vox = int(self.p['bg_max_voxels'])
                if len(self.bg_codes) + len(absorb) <= max_vox:
                    self.bg_codes = insert_sorted(self.bg_codes, np.array(absorb, dtype=np.int64))
                    for c in absorb:
                        self.dyn_hits.pop(c, None)
                        self.dyn_last.pop(c, None)

    def _voxel_codes(self, xyz):
        """每个点所在背景体素的 int64 code（长度 == 点数，可直接做布尔索引）。"""
        return voxelize(xyz, float(self.p['bg_voxel_m']))[1]

    def _dynamic_mask(self, xyz):
        """返回 bool (N,)：该点所在体素是否已被确认为动态（命中 >= dynamic_hits）。"""
        codes = self._voxel_codes(xyz)
        hits_req = int(self.p['dynamic_hits'])
        dyn = np.array([c for c, h in self.dyn_hits.items() if h >= hits_req], dtype=np.int64)
        if len(dyn) == 0:
            return np.zeros(len(xyz), dtype=bool)
        return codes_in_sorted(codes, np.sort(dyn))

    # ---------------- 聚类（L-03） ----------------
    @staticmethod
    def _cluster_world(pts, voxel, min_pts):
        """26 邻域连通簇，取点数最多的分量。返回 (质心, info) 或 None。"""
        if len(pts) == 0:
            return None
        codes, counts, _ = unique_voxels(pts, voxel)
        found = largest_component(unpack_codes(codes), counts, min_points=min_pts, voxel=voxel)
        if found is None:
            return None
        _, info = found
        return info['centroid'], info

    @staticmethod
    def _cluster_body(pts, voxel, min_pts):
        """body 系连通簇：返回 (质心, 最近点距离, info) 或 None。"""
        if len(pts) == 0:
            return None
        codes, counts, inverse = unique_voxels(pts, voxel)
        found = largest_component(unpack_codes(codes), counts, min_points=min_pts, voxel=voxel)
        if found is None:
            return None
        member, info = found
        sel = member[inverse]
        dist = float(np.linalg.norm(pts[sel], axis=1).min())
        return info['centroid'], dist, info

    # ---------------- 固定目标 ----------------
    def detect_fixed(self, xyz, r, sector):
        mask = (sector
                & (r >= float(self.p['fixed_range_min_m']))
                & (r <= float(self.p['fixed_range_max_m'])))
        if not np.any(mask):
            self.fixed_pub.publish(Float32MultiArray())
            return
        found = self._cluster_body(xyz[mask], float(self.p['fixed_voxel_m']),
                                   int(self.p['fixed_min_points']))
        if found is None:
            self.fixed_pub.publish(Float32MultiArray())
            return
        c, dist, info = found
        azimuth = float(math.degrees(math.atan2(c[1], c[0])))
        elevation = float(math.degrees(math.atan2(c[2], math.hypot(c[0], c[1]))))
        self.fixed_pub.publish(Float32MultiArray(data=[
            dist, azimuth, elevation, float(c[0]), float(c[1]), float(c[2]),
            float(info['points']), float(info['bbox_diag']),
        ]))

    # ---------------- 空中目标（无背景模式，body 系直接检测） ----------------
    def detect_air_body(self, xyz, r, sector, header):
        now = self._now()
        mask = (sector
                & (xyz[:, 2] >= float(self.p['air_min_height_m']))
                & (r <= float(self.p['air_max_range_m'])))
        if not np.any(mask):
            self._decay_air(now)
            self._publish_air_empty(header)
            return
        found = self._cluster_body(xyz[mask], float(self.p['air_voxel_m']),
                                   int(self.p['air_min_points']))
        if found is None:
            self._decay_air(now)
            self._publish_air_empty(header)
            return
        c, _, info = found
        # 无 odom 时把 body 系直接当作 world 系（雷达/发射器视为静止）
        self._update_air_track(self.body_to_world(c), now, header, info['points'])

    # ---------------- 跟踪 / 轨迹 / 落点（world 系，L-05） ----------------
    def _update_air_track(self, pos_w, now, header, points):
        """帧间关联 + 速度估计 + 轨迹发布（输入 world 系质心）。"""
        pos_w = np.asarray(pos_w, dtype=np.float64)
        gate = float(self.p['air_assoc_gate_m'])

        if self.prev_air is not None:
            px, py, pz, pt = self.prev_air
            dt = max(now - pt, 1e-3)
            if np.linalg.norm(pos_w - np.array([px, py, pz])) <= gate:
                v = (pos_w - np.array([px, py, pz])) / dt
                # 一阶低通，抑制点云抖动
                self.air_vel = 0.6 * self.air_vel + 0.4 * v
                self.track_age += dt
            else:
                # 关联失败：视为新目标
                self.air_vel = np.zeros(3)
                self.track_age = 0.0
                self.track.clear()
        else:
            self.track_age = 0.0

        self.prev_air = (float(pos_w[0]), float(pos_w[1]), float(pos_w[2]), now)
        self.track.append(self.prev_air)

        # 发布时转回 body 系（R^T），发射器直接可用
        pos_b = self.world_to_body(pos_w)
        vel_b = self.odom_R.T @ self.air_vel
        self.air_pub.publish(Float32MultiArray(data=[
            float(pos_b[0]), float(pos_b[1]), float(pos_b[2]),
            float(vel_b[0]), float(vel_b[1]), float(vel_b[2]),
            float(points), float(self.track_age),
        ]))
        self._publish_path(header)
        self._predict_impact(now, header)

    def _decay_air(self, now):
        if self.prev_air is not None and now - self.prev_air[3] > float(self.p['air_max_age_s']):
            self.prev_air = None
            self.air_vel = np.zeros(3)
            self.track_age = 0.0
            self.track.clear()

    def _publish_air_empty(self, header):
        """空中目标缺失时也发空消息（心跳语义，L-02 学习期同样发送）。"""
        self.air_pub.publish(Float32MultiArray())
        self.impact_pub.publish(Float32MultiArray())
        self._publish_path(header)

    def _publish_path(self, header):
        path = Path()
        path.header = header
        for (px, py, pz, _) in self.track:
            ps = PoseStamped()
            ps.header = header
            ps.pose.position.x = px
            ps.pose.position.y = py
            ps.pose.position.z = pz
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)

    # ---------------- 落点预测 ----------------
    def _predict_impact(self, now, header):
        """用最近轨迹点（world 系）拟合抛体运动，预测与 z=impact_z_target_m 平面的交点。
        落点转回 body 系发布：[x, y, z, 距落点剩余时间 s, 拟合残差 m, 参与点数]。"""
        n_fit = int(self.p['impact_fit_points'])
        n_min = int(self.p['impact_min_points'])
        pts = list(self.track)[-max(n_fit, n_min):]
        if len(pts) < max(n_min, 3):
            self.impact_pub.publish(Float32MultiArray())
            return

        t0 = pts[0][3]
        ts = np.array([p[3] - t0 for p in pts])
        xs = np.array([p[0] for p in pts])
        ys = np.array([p[1] for p in pts])
        zs = np.array([p[2] for p in pts])
        if ts[-1] - ts[0] < 1e-3:
            return

        g = float(self.p['gravity'])

        # 水平：匀速直线 x = x0 + vx*t
        A = np.vstack([np.ones_like(ts), ts]).T
        (x0, vx), *_ = np.linalg.lstsq(A, xs, rcond=None)
        (y0, vy), *_ = np.linalg.lstsq(A, ys, rcond=None)

        # 垂直：z = z0 + vz*t - 0.5*g*t^2（g 已知，world 系 z 与重力对齐）
        (z0, vz), *_ = np.linalg.lstsq(A, zs + 0.5 * g * ts * ts, rcond=None)

        z_target = float(self.p['impact_z_target_m'])
        disc = vz * vz + 2.0 * g * (z0 - z_target)
        if disc < 0.0:
            self.impact_pub.publish(Float32MultiArray())
            return
        t_impact = (vz + math.sqrt(disc)) / g
        imp_w = np.array([x0 + vx * t_impact, y0 + vy * t_impact, z_target])

        # 拟合残差（水平 + 垂直的 RMS）
        pred_x = x0 + vx * ts
        pred_y = y0 + vy * ts
        pred_z = z0 + vz * ts - 0.5 * g * ts * ts
        resid = float(np.sqrt(np.mean(
            (xs - pred_x) ** 2 + (ys - pred_y) ** 2 + (zs - pred_z) ** 2)))

        # 拟合质量太差时不发布落点，避免噪声触发误报
        max_resid = float(self.p['impact_max_residual_m'])
        if max_resid > 0.0 and resid > max_resid:
            self.impact_pub.publish(Float32MultiArray())
            return

        # 剩余时间：从当前时刻到落点（ts 以 t0 为零点）
        remaining = max(0.0, t_impact - (now - t0))
        imp_b = self.world_to_body(imp_w)
        self.impact_pub.publish(Float32MultiArray(data=[
            float(imp_b[0]), float(imp_b[1]), float(imp_b[2]),
            float(remaining), resid, float(len(pts)),
        ]))

    # ---------------- 工具 ----------------
    def publish_empty(self, header):
        """body 系点云为空时的处理。背景模式下空中目标归世界系回调管，这里不碰它，
        避免把几毫秒前刚发出去的有效目标用空消息盖掉。"""
        self.fixed_pub.publish(Float32MultiArray())
        if not self.p['use_background']:
            self._publish_air_empty(header)


def main(args=None):
    rclpy.init(args=args)
    node = DartLidarTargets()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
