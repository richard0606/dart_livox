"""dart_lidar_targets / sector_range_node 的算法层测试（用 _ros_stubs 替代 rclpy，不需要 ROS 2）。

覆盖修复计划里的 L-01/L-02/L-03/L-04/L-05：
  L-01 命中按"体素×帧"计；L-02 学习期从首次 odom+点云起算并照常发空消息；
  L-03 连通簇；L-04 参数缓存与运行期回调；L-05 body 扇区 / world 跟踪与落点。

运行：cd src/lidar_sector_tools && python3 -m pytest test/test_nodes_with_ros_stubs.py -q
"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import _ros_stubs  # noqa: F401,E402  (必须先于节点模块导入：注入假 rclpy)
from _ros_stubs import Odometry, Param, PointCloud2, T  # noqa: E402
from lidar_sector_tools import dart_lidar_targets as m  # noqa: E402
from lidar_sector_tools import sector_range_node as s  # noqa: E402

RNG = np.random.default_rng(1)
STATIC = np.vstack([
    np.c_[np.full(300, 20.0), RNG.uniform(-10, 10, 300), RNG.uniform(-2, 2, 300)],   # x=20 的墙
    np.c_[RNG.uniform(0, 40, 300), RNG.uniform(-10, 10, 300), np.full(300, -1.5)],   # 地面
])
OBJ = np.c_[np.full(60, 10.0), RNG.normal(0, 0.1, 60), RNG.normal(6, 0.1, 60)]       # 6m 高的飞行物

ODOM = {}   # node id -> odom，像真实 10 Hz 的 /Odometry 一样每帧重发


def set_odom(node, msg):
    ODOM[id(node)] = msg
    node.callback_odom(msg)


def spin_world(node, pts, dt=0.1):
    T.value += dt
    if id(node) in ODOM:
        node.callback_odom(ODOM[id(node)])
    node.callback_world(PointCloud2(pts, 'camera_init'))


def spin_body(node, pts, dt=0.1):
    T.value += dt
    if id(node) in ODOM:
        node.callback_odom(ODOM[id(node)])
    node.callback(PointCloud2(pts, 'livox_frame'))


def learn_background(node, frames=3, pts=STATIC):
    """快速学一遍静态背景：学习期 = frames 帧，结束后 bg_codes 非空。"""
    node.p['bg_learn_s'] = 0.1 * frames
    for _ in range(frames + 1):
        spin_world(node, pts)
    assert len(node.bg_codes) > 0


@pytest.fixture
def fresh():
    """每个用例独立的仿真时钟起点，避免用例之间 TTL 互相干扰。"""
    T.value += 1000.0
    yield


def test_learning_starts_at_first_odom_and_cloud(fresh):
    node = m.DartLidarTargets()
    assert node.learn_start is None
    spin_world(node, STATIC)                       # 还没有 odom：跳过，不开始计时
    assert node.learn_start is None
    set_odom(node, Odometry())
    spin_world(node, STATIC)
    assert node.learn_start == pytest.approx(T.value)
    n0 = len(node.air_pub.msgs)
    for _ in range(52):                            # 5.2s > bg_learn_s(5.0)
        spin_world(node, STATIC)
    learned = node.air_pub.msgs[n0:]
    assert len(learned) >= 50 and all(len(x.data) == 0 for x in learned), '学习期也要发空心跳'
    assert len(node.bg_codes) > 0


def test_hits_counted_per_voxel_per_frame(fresh):
    node = m.DartLidarTargets()
    set_odom(node, Odometry())
    learn_background(node)
    spin_world(node, np.vstack([STATIC, OBJ]))
    assert len(node.air_pub.msgs[-1].data) == 0, '第 1 帧 hits=1 < dynamic_hits=2'
    assert max(node.dyn_hits.values()) == 1, '60 个点落在同一体素也只算 1 次命中'
    spin_world(node, np.vstack([STATIC, OBJ]))
    air = node.air_pub.msgs[-1].data
    assert len(air) == 8 and abs(air[0] - 10.0) < 0.3 and abs(air[2] - 6.0) < 0.3 and air[6] >= 50
    spin_world(node, STATIC)
    spin_world(node, STATIC)
    assert len(node.air_pub.msgs[-1].data) == 0, '目标消失后逐帧衰减'


def test_body_sector_world_tracking_rotated_odom(fresh):
    node = m.DartLidarTargets()
    # 雷达在 (1,0,0)，yaw +90°：world (10,0,6) -> body = Rz(-90)·(9,0,6) = (0,-9,6)，方位 -90°
    set_odom(node, Odometry(pos=(1, 0, 0), quat=(0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4))))
    learn_background(node)
    for _ in range(3):
        spin_world(node, np.vstack([STATIC, OBJ]))
    assert len(node.air_pub.msgs[-1].data) == 0, 'body 方位 -90° 不在 ±30° 扇区内'
    r = node.set_parameters([Param('az_center_deg', -90.0)])
    assert r.successful and node.p['az_center_deg'] == -90.0
    spin_world(node, np.vstack([STATIC, OBJ]))
    air = node.air_pub.msgs[-1].data
    assert len(air) == 8 and abs(air[0]) < 0.3 and abs(air[1] + 9.0) < 0.3 and abs(air[2] - 6.0) < 0.3


def test_param_callback_rules(fresh):
    node = m.DartLidarTargets()
    assert not node.set_parameters([Param('cloud_topic', '/x')]).successful, '话题运行期不可改'
    assert node.set_parameters([Param('use_sim_time', False)]).successful, '框架参数要放行'
    set_odom(node, Odometry())
    learn_background(node)
    assert len(node.bg_codes) > 0
    r = node.set_parameters([Param('use_background', False)])
    assert r.successful and node.learn_start is None and len(node.bg_codes) == 0, '切换背景模式要重置状态'
    r = node.set_parameters([Param('air_path_len', 5)])
    assert r.successful and node.track.maxlen == 5


def test_impact_fit_world_frame(fresh):
    node = m.DartLidarTargets()
    set_odom(node, Odometry())
    learn_background(node)
    g, z0, vz, vx, x0 = 9.81, 8.0, 2.0, 1.0, 10.0
    t = 0.0
    for _ in range(8):
        t += 0.1
        blob = RNG.normal([x0 + vx * t, 0.0, z0 + vz * t - 0.5 * g * t * t], 0.25, size=(300, 3))
        spin_world(node, np.vstack([STATIC, blob]))
    imp = node.impact_pub.msgs[-1].data
    assert len(imp) == 6
    disc = vz * vz + 2 * g * z0
    t_imp = (vz + math.sqrt(disc)) / g
    assert abs(imp[0] - (x0 + vx * t_imp)) < 0.15, '0.3m 体素质心量化下落点 x 误差 < 15cm'
    assert abs(imp[3] - (t_imp - t)) < 0.1
    assert imp[4] < 0.1
    path = node.path_pub.msgs[-1]
    assert 6 <= len(path.poses) <= 8 and path.header.frame_id == 'camera_init'


def test_fixed_target_connected_cluster(fresh):
    node = m.DartLidarTargets()
    set_odom(node, Odometry())
    fixed = np.c_[RNG.normal(25, 0.5, 400), RNG.normal(0, 0.5, 400), RNG.normal(-1.5, 0.3, 400)]
    spin_body(node, np.vstack([fixed, STATIC]))
    fx = node.fixed_pub.msgs[-1].data
    assert len(fx) == 8 and abs(fx[0] - 24.0) < 1.0 and abs(fx[1]) < 2.0 and fx[6] >= 100 and fx[7] > 1.0
    spin_body(node, np.zeros((0, 3)))
    assert len(node.fixed_pub.msgs[-1].data) == 0


def test_no_background_mode_body_air(fresh):
    node = m.DartLidarTargets()
    node.p['use_background'] = False
    set_odom(node, Odometry())
    body_obj = np.c_[np.full(60, 10.0), RNG.normal(0, 0.1, 60), RNG.normal(6, 0.1, 60)]
    spin_body(node, np.vstack([body_obj, STATIC]))
    air = node.air_pub.msgs[-1].data
    assert len(air) == 8 and abs(air[0] - 10.0) < 0.3 and abs(air[2] - 6.0) < 0.3


def test_sector_range_densest_nearest_and_params(fresh):
    node = s.SectorRangeNode()
    big = RNG.normal([20, 0, 0], 0.15, size=(1500, 3))
    small = RNG.normal([8, 0, 1], 0.1, size=(120, 3))
    ground = np.c_[RNG.uniform(2, 40, 600), RNG.uniform(-10, 10, 600), np.full(600, -3.5)]  # 低于 min_height
    cloud = np.vstack([big, small, ground])
    node.callback(PointCloud2(cloud, 'livox_frame'))
    d = node.pub.last().data
    assert len(d) == 8 and abs(d[0] - 20.0) < 1.0 and d[6] >= 1000 and d[7] > 1.0
    assert len(node.scan_pub.last().data) == 12
    assert node.set_parameters([Param('select', 'nearest')]).successful
    node.callback(PointCloud2(cloud, 'livox_frame'))
    d2 = node.pub.last().data
    assert abs(d2[0] - 8.0) < 1.0 and d2[6] < 400
    assert not node.set_parameters([Param('cloud_topic', '/x')]).successful
    node.callback(PointCloud2(np.zeros((0, 3)), 'livox_frame'))
    assert len(node.pub.last().data) == 0
