# ws_livox — DART 激光雷达建图与目标检测

Livox MID-360 + FAST-LIO 的建图/测距/空中目标检测工作区。本仓库只包含自研部分：
`lidar_sector_tools` 包、启动脚本、systemd 服务与调试工具；第三方驱动与 FAST-LIO 需按下文单独获取。

## 功能

| 节点 | 说明 |
|---|---|
| `sector_range_node` | 扇区测距：全向 12 扇区最近距离 + 指定扇区目标详情 |
| `dart_lidar_targets` | 面向飞镖场景：固定目标（18–32m）、空中目标（背景扣除 + 连通簇跟踪）、抛体落点预测 |

两个节点的"目标"都是**稠密体素的 26 邻域连通簇**（`lidar_sector_tools/voxel_cluster.py`，纯 numpy，
不依赖 scipy），而不是以前的"单个最稠密体素"——0.3m 的格子切出来的质心/距离在目标稍大时完全是碎片。

## 坐标约定与假设

- **body 系**：x 前、y 左、z 上，原点在雷达，与 `/cloud_registered_body` 一致。
- **world 系**：FAST-LIO 里程计系（`/cloud_registered`、`/Odometry` 的 parent），原点为 FAST-LIO 启动时雷达位姿，
  z 与重力对齐。
- **雷达固定在发射器上**是本工程的基本假设：扇区方位/仰角门限在 body 系做，`az_center_deg` 就是发射方向；
  发射器如果相对雷达转动，必须改 `az_center_deg`。高度门限 `air_min_height_m` 用 world z，所以发射器俯仰
  不影响"高于雷达多少米"的判断；跟踪、速度估计、抛体拟合全部在 world 系做（发射器微动不会污染轨迹），
  发布时再把位置/速度/落点转回 body 系，发射器直接可用。

### 话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/lidar/sector_scan` | `Float32MultiArray` | 12 个方位扇区的最近距离（-1=无目标） |
| `/lidar/sector_target` | `Float32MultiArray` | `[距离, 方位, 仰角, x, y, z, 点数, 簇包围盒对角线]`，body 系 |
| `/lidar/fixed_target` | `Float32MultiArray` | `[距离, 方位, 仰角, x, y, z, 点数, 簇包围盒对角线]`，body 系 |
| `/lidar/air_target` | `Float32MultiArray` | `[x, y, z, vx, vy, vz, 点数, 跟踪时长]`，body 系（位置/速度已从 world 转回） |
| `/lidar/air_path` | `nav_msgs/Path` | 空中目标最近 60 帧轨迹，**world 系**（frame_id = `/cloud_registered` 的 frame） |
| `/lidar/impact_point` | `Float32MultiArray` | `[落点 x, y, z, 剩余时间, 拟合残差, 点数]`，body 系 |

`/lidar/air_target` 与 `/lidar/impact_point` **每个点云帧都发布**（背景学习期、无目标时发空数组），
下游可以把它当心跳；`run_lidar_stack.sh` 的看门狗就是靠它判断节点是否还在干活。

### 背景扣除与动态判定

1. 启动后从**第一次同时收到 `/Odometry` 和 `/cloud_registered`** 开始学 `bg_learn_s` 秒静态背景（以前从节点
   构造时刻计时，FAST-LIO 晚起来 8s 的话学习期早就过去了）。
2. 命中数按 **"体素×帧"** 计：一个体素一帧最多 +1，`dynamic_hits: 2` 即"连续两帧看到"。以前按点累加，
   一个 20 点的体素一帧就顶满阈值，噪声体素也会被单点反复触发。
3. 背景/候选体素用打包成 int64 的有序数组 + 二分查找（`codes_in_sorted`），不再对几百万元素的背景集合做
   `np.isin`/tuple 哈希。
4. 长期驻留（`bg_update_hits` 帧）的候选会被吸收进背景，雷达小幅移动后自适应。

## 依赖

- ROS 2 Humble、PCL、Eigen、python3-numpy
- [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2)（编译安装到 `/usr/local`）
- [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2)（放到 `src/livox_ros_driver2`）
- [FAST_LIO_ROS2](https://github.com/Ericsii/FAST_LIO_ROS2)（FAST-LIO 的 ROS 2 移植版，放到 `src/FAST_LIO_ROS2`，
  记得 `--recursive` 拉取 ikd-Tree 子模块）

```bash
# Livox-SDK2
cd external/Livox-SDK2 && mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release && make -j && sudo make install && sudo ldconfig

# 驱动与 FAST-LIO
cd src
git clone https://github.com/Livox-SDK/livox_ros_driver2.git
git clone --recursive https://github.com/Ericsii/FAST_LIO_ROS2.git
```

**编译注意**：`livox_ros_driver2` 需要显式传 `DISTRO_ROS`，否则 CMake 走错分支报
`LIVOX_INTERFACES_INCLUDE_DIRECTORIES NOTFOUND`：

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DDISTRO_ROS=humble
```

## 运行

```bash
# 一键启动：驱动 + FAST-LIO(rviz=false) + 目标检测（带看门狗）
./run_lidar_stack.sh

# 或单独启动（params_file 可换成自己的参数文件）
ros2 launch livox_ros_driver2 msg_MID360_launch.py
ros2 launch fast_lio mapping.launch.py rviz:=false
ros2 launch lidar_sector_tools dart_lidar_targets.launch.py
ros2 launch lidar_sector_tools dart_lidar_targets.launch.py params_file:=/path/to/my_params.yaml
```

运行期调参（不需要重启）：

```bash
ros2 param set /dart_lidar_targets az_center_deg 180.0
ros2 param set /dart_lidar_targets dynamic_hits 3
ros2 param get  /dart_lidar_targets bg_voxel_m
```

`*_topic` 参数只在启动时生效，运行期 `param set` 会被拒绝并提示原因。

### 开机自启（systemd）

```bash
# 推荐：按当前用户与仓库路径自动生成 /etc/systemd/system/dart_lidar.service 并启用
sudo tools/register_service.sh
# 日志：journalctl -u dart_lidar.service -f  或  ~/ws_livox/lidar_logs/（每次重启归档为 *.log.1）
```

仓库根目录的 `dart_lidar.service` 只是示例（写死了 `nuc`/`/home/nuc/ws_livox`），手动安装时必须改
`User=`、`Environment=HOME=`、`ExecStart=` 三处。

### 看门狗（`run_lidar_stack.sh`）

- 节点存活：`timeout 5 ros2 node list --no-daemon` 一次取全表比对，缺失的再用 `pgrep -x` 兜底——不依赖
  `ros2 daemon`，daemon 挂掉时 ros2 CLI 不再卡死脚本。
- 心跳：`/lidar/air_target` 3 秒内必须有帧（空数组也算）。
- 任一项**连续 2 次**失败才重启整套；启动后 20 秒为宽限期。
- 每个 `ros2 launch` 用 `setsid` 自成进程组，停止时整组 SIGINT → 最多 8s → SIGKILL → 确认全部退出再重启，
  避免上一轮节点没退干净导致下一轮相机/雷达端口被占。

## 网络

雷达默认 IP `192.168.1.112`，主机 `192.168.1.50`（配置见
`src/livox_ros_driver2/config/MID360_config.json`）。`net_mid360.sh` 用于配置主机网口与探测雷达 IP。

## 关键参数

`src/lidar_sector_tools/config/dart_lidar_params.yaml`：

| 参数 | 默认 | 说明 |
|---|---|---|
| `az_center_deg` | 0 | 扇区中心，0=正装 / 180=反装（body 系，假设雷达固定在发射器上） |
| `az_half_width_deg` | 30 | 扇区半宽 |
| `fixed_range_min_m/max_m` | 18/32 | 固定目标距离窗口 |
| `air_min_height_m` | 4 | 空中目标最低高度（world z，即高于雷达启动高度） |
| `bg_learn_s` | 5 | 首次收到 odom+点云后静态背景学习时长 |
| `bg_update_hits` | 30 | 体素连续出现多少帧后并入背景（雷达移动后自适应；0=关闭） |
| `dynamic_hits` | 2 | 体素连续出现多少帧确认动态（按体素×帧计） |
| `dynamic_ttl_s` | 2.0 | 动态候选记忆时长 |
| `odom_timeout_s` | 1.0 | odom 超时多久就跳过世界系处理 |
| `air_min_points` | 2 | 每体素至少多少点参与连通簇 |
| `impact_z_target_m` | 0 | 落点预测的目标平面高度（world z） |
| `impact_max_residual_m` | 1.0 | 落点拟合残差超过此值不发布（0=不过滤） |

## 工具

| 脚本 | 说明 |
|---|---|
| `tools/record.sh` / `check_bag.sh` | 录制 / 检查 rosbag |
| `tools/replay.sh` | 离线回放并跑 FAST-LIO |
| `tools/eval_closure.sh` | 回放 + 记录里程计 + 闭合误差（停止进程先 SIGINT 再 SIGKILL） |
| `tools/traj_recorder.py` | 记录 `/Odometry` 为 CSV（逐行 flush，被杀也不丢数据） |
| `tools/register_service.sh` | 生成并启用 systemd 服务 |
