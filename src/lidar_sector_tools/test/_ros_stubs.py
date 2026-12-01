"""极简 rclpy / ROS 消息桩：让 dart_lidar_targets / sector_range_node 的算法逻辑能在没有 ROS 2 的
机器（开发机、CI）上被 pytest 直接跑起来。只实现节点用到的最小接口，不模拟 ROS 行为。

用法：在测试文件里**先** `import _ros_stubs`（它会把假模块塞进 sys.modules），再 import 节点模块。
仿真时钟通过 `_ros_stubs.T.value`（秒）手动推进，模拟 10 Hz 的回调节奏。
"""
import sys
import types

import numpy as np

T = types.SimpleNamespace(value=1000.0)      # 仿真墙钟（秒），测试里手动推进


class Obj:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class Logger:
    def _p(self, lvl, msg, **kw):
        pass

    def info(self, m, **kw):
        self._p('INFO', m)

    def warn(self, m, **kw):
        self._p('WARN', m)

    def error(self, m, **kw):
        self._p('ERROR', m)


class Pub:
    def __init__(self, topic):
        self.topic = topic
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)

    def last(self):
        return self.msgs[-1] if self.msgs else None


class Param:
    def __init__(self, name, value):
        self.name, self.value = name, value


def _mk(name, **fields):
    m = types.ModuleType(name)
    for k, v in fields.items():
        setattr(m, k, v)
    sys.modules[name] = m
    return m


# ---- geometry_msgs ----
class Point(Obj):
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class Quaternion(Obj):
    def __init__(self, x=0.0, y=0.0, z=0.0, w=1.0):
        self.x, self.y, self.z, self.w = x, y, z, w


class Header(Obj):
    def __init__(self, frame_id='camera_init'):
        self.frame_id = frame_id
        self.stamp = Obj(sec=0, nanosec=0)


class Pose(Obj):
    def __init__(self):
        self.position = Point()
        self.orientation = Quaternion()


class PoseStamped(Obj):
    def __init__(self):
        self.header = Header()
        self.pose = Pose()


_mk('geometry_msgs')
_mk('geometry_msgs.msg', Point=Point, Quaternion=Quaternion, Pose=Pose, PoseStamped=PoseStamped)

# ---- nav_msgs ----
class Odometry(Obj):
    def __init__(self, pos=(0, 0, 0), quat=(0, 0, 0, 1)):
        self.header = Header('odom')
        self.pose = Obj(pose=Pose())
        self.pose.pose.position = Point(*pos)
        self.pose.pose.orientation = Quaternion(*quat)


class Path(Obj):
    def __init__(self):
        self.header = Header()
        self.poses = []


_mk('nav_msgs')
_mk('nav_msgs.msg', Odometry=Odometry, Path=Path)

# ---- std_msgs / rcl_interfaces ----
class Float32MultiArray(Obj):
    def __init__(self, data=None):
        self.data = list(data) if data is not None else []


class SetParametersResult(Obj):
    def __init__(self, successful=False, reason=''):
        self.successful, self.reason = successful, reason


_mk('std_msgs')
_mk('std_msgs.msg', Float32MultiArray=Float32MultiArray)
_mk('rcl_interfaces')
_mk('rcl_interfaces.msg', SetParametersResult=SetParametersResult)

# ---- sensor_msgs ----
class PointCloud2(Obj):
    """header + pts (N,3) 数组，代替真实的序列化点云。"""

    def __init__(self, pts, frame_id='camera_init'):
        self.header = Header(frame_id)
        self.pts = np.asarray(pts, dtype=np.float64).reshape(-1, 3)


def read_points_numpy(msg, field_names=None, skip_nans=False):
    return msg.pts


_mk('sensor_msgs')
_mk('sensor_msgs.msg', PointCloud2=PointCloud2)
_mk('sensor_msgs_py')
_mk('sensor_msgs_py.point_cloud2', read_points_numpy=read_points_numpy)


# ---- rclpy ----
class Clock:
    def now(self):
        return Obj(nanoseconds=int(T.value * 1e9))


class Node:
    def __init__(self, name):
        self.name = name
        self._params = {}
        self._param_cb = None
        self.pubs = {}
        self.subs = {}

    def declare_parameter(self, n, d):
        self._params[n] = d

    def get_parameter(self, n):
        return Obj(value=self._params[n])

    def add_on_set_parameters_callback(self, cb):
        self._param_cb = cb

    def set_parameters(self, plist):
        r = self._param_cb(plist) if self._param_cb else SetParametersResult(successful=True)
        if r.successful:
            for p in plist:
                self._params[p.name] = p.value
        return r

    def create_publisher(self, typ, topic, qos):
        pub = Pub(topic)
        self.pubs[topic] = pub
        return pub

    def create_subscription(self, typ, topic, cb, qos):
        self.subs[topic] = cb

    def get_clock(self):
        return Clock()

    def get_logger(self):
        return Logger()

    def destroy_node(self):
        pass


_mk('rclpy', init=lambda args=None: None, spin=lambda n: None,
    try_shutdown=lambda: None, ok=lambda: True)
_mk('rclpy.node', Node=Node)
_mk('rclpy.qos', qos_profile_sensor_data=None)
