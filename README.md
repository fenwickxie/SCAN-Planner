<div align="center">
  <h1>SCAN-Planner ROS 2</h1>
  <h2>面向路线引导四足长程导航的空间碰撞感知局部规划器</h2>
  <a href="https://arxiv.org/abs/2606.19555"><img alt="论文" src="https://img.shields.io/badge/论文-arXiv-b31b1b?logo=arxiv&logoColor=white"/></a>
  <a href="https://www.bilibili.com/video/BV15a7P6UEXb/"><img alt="视频" src="https://img.shields.io/badge/视频-Bilibili-FB7299?logo=bilibili&logoColor=white"/></a>
  <a href="https://wuyi2121.github.io/SCAN-Planner/"><img alt="项目主页" src="https://img.shields.io/badge/项目主页-Website-4A90E2?logo=googlechrome&logoColor=white"/></a>
</div>

<p align="center">
  <img src="assets/images/abstract_real.jpg" width="100%"/>
</p>

SCAN-Planner 是一款面向四足机器人导航的空间碰撞感知局部规划器。本分支是原生 ROS 2 自移植版本，适配 Ubuntu 22.04、ROS 2 Humble、C++17 和 `colcon` 构建系统。

本仓库是 [wuyi2121/SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner) 的衍生 ROS 2 移植版。核心算法、项目设计与原始研究工作归功于 Han Zheng、Zhe Chen、Yiwen Fu、Ming Yang 和 Tong Qin；ROS 2 适配由本仓库维护者完成，不代表原作者的官方发布或认可。

## 构建

安装 ROS 2 Humble 及包依赖后，在工作空间根目录下执行构建：

```bash
sudo apt update
rosdep update
rosdep install --from-paths src --ignore-src -r -y
sudo apt install libarmadillo-dev libglew-dev libglfw3-dev libgl1-mesa-dev libglu1-mesa-dev

colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

默认构建 CPU 端本地感知后端，如需构建 OpenGL 后端可执行：

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_GPU=ON
```
仓库不再链接自带的 x86_64 架构 GLFW 动态库，GPU 构建依赖系统安装的 GLFW、GLEW 和 OpenGL 相关包。

### 可选：硬约束局部轨迹后端

默认 `optimization.backend: lbfgs`，保留原反弹、精修和复查流程。新增 `socp` 后端独立于 `BsplineOptimizer`：只共用前端状态、A*、均匀三次样条及发布接口，不复用反弹锚点、L-BFGS 状态或软优化精修。实现入口：

- [独立优化器 API](src/planner/bspline_opt/include/bspline_opt/hard_constraint_optimizer.h)：只依赖 Eigen；接收参考点、固定时间间隔、端点状态和逐段盒状走廊。
- [稀疏锥模型及独立验收](src/planner/bspline_opt/src/hard_constraint_optimizer.cpp)：二次平滑／贴合目标，端点等式、走廊面、三维速度／加速度二阶锥。
- [管理器接入](src/planner/plan_manage/src/planner_manager.cpp)：参数选后端、搜索引导、构廊、固定时间重试及发布前全段验收。
- [体素认证](src/planner/plan_env/src/grid_map.cpp)：`certifyBodyBox` 核查整个机身包络触及的原始已知自由体素。

#### 构建依赖

采用 MIT 许可的 **SCS 3.2.9 原生 C 求解器**，无需 Python 服务、Rust 或商业求解器。SCS 用算子分裂法求二次锥问题，并不是教程中用来讲解的原始—对偶内点法；模型相同，数值迭代方法不同。代码仅接受 `SCS_SOLVED`，不接受 inaccurate 结果，并独立复核返回控制点。默认 `SCAN_ENABLE_SOCP=OFF` 时无需安装 SCS；选择不可用的 `socp` 会明确启动失败，不降级。

在独立依赖目录构建，下面命令无需 root：

```bash
mkdir -p "$HOME/.local/src/scan-scs"
cd "$HOME/.local/src/scan-scs"
curl -fL https://codeload.github.com/cvxgrp/scs/tar.gz/refs/tags/3.2.9 -o scs-3.2.9.tar.gz
echo 'f3d9095fb01fd634d12ccbe6f79ed2acbb7101ad57b723157d44a49cbe187669  scs-3.2.9.tar.gz' | sha256sum -c -
tar -xzf scs-3.2.9.tar.gz
cmake -S scs-3.2.9 -B build -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$HOME/.local/opt/scan-scs-3.2.9" \
  -DBUILD_SHARED_LIBS=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
  -DBUILD_TESTING=OFF -DUSE_LAPACK=OFF -DSFLOAT=OFF -DDLONG=OFF
cmake --build build -j2
cmake --install build
```

如分发静态链接后的二进制，还需随分发保留 SCS 的 MIT、其内置 AMD 的 BSD-3-Clause 与 QDLDL 的 Apache-2.0 许可／声明，位于该版本源码的 `LICENSE.txt`、`linsys/external/amd/LICENSE.txt`、`linsys/external/qdldl/LICENSE`；本工程不重新授权这些第三方组件。

回到本工作空间根目录，在已加载 ROS 2 的终端构建：

```bash
colcon build --symlink-install --packages-up-to scan_planner --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DSCAN_ENABLE_SOCP=ON \
  -Dscs_DIR="$HOME/.local/opt/scan-scs-3.2.9/lib/cmake/scs"
source install/setup.bash
ros2 launch scan_planner run.launch.py optimizer_backend:=socp
```

`optimizer_backend:=lbfgs` 可明确选择原后端。不传此启动参数则读取 [planner.yaml](src/planner/plan_manage/config/planner.yaml) 的 `optimization.backend`，默认仍为 `lbfgs`。后端选择和 `hard.*` 为启动时配置，在声明时设为只读；调整后重启节点，不支持在轨迹执行中热切换。关闭构建功能时用 `-DSCAN_ENABLE_SOCP=OFF` 重新构建，不需要删除原求解器代码。

#### 参数与失败处理

全部参数默认值在 [planner.yaml](src/planner/plan_manage/config/planner.yaml)。硬模式的物理上限统一读取 `manager.max_vel`、`manager.max_acc`，**不使用**原软罚权重或 `optimization.vel_tolerance`／`acc_tolerance` 来放宽上限。

| 参数 | 默认值与含义 |
|---|---|
| `hard.smooth_weight`、`hard.reference_weight` | 各 1.0；三阶差分平方、偏离参考点平方的权重，必须为正。 |
| `hard.fix_height` | `true`；固定内部控制点的参考 Z，首尾三点由给定边界状态与本轮时间确定。即使固定 Z，也约束三维模长。 |
| `hard.clearance` | 0.20 m；机身模型与障碍／未知／越界之间额外的三维裕量，不是单纯中心距。包括地面方向，必须结合实际机身参考高度核实。 |
| `hard.geometry_margin` | 0.002 m；求解时向内收紧走廊面；独立验收按未收紧的认证盒检查，不接受正的越界量。 |
| `hard.velocity_margin`、`hard.acceleration_margin` | 0.005 m/s、0.005 m/s²；求解上限比物理上限低的量；独立验收仍按原物理界。 |
| `hard.position_tolerance`、`hard.velocity_tolerance`、`hard.acceleration_tolerance` | 各 `1e-5`，单位分别为 m、m/s、m/s²；端点等式残差；位置容差也用于内部固定 Z 的复核。不是允许穿出走廊的误差。 |
| `hard.solver_tolerance`、`hard.max_iterations` | `1e-7`、10000；SCS 收敛设置，与独立物理验收分开。 |
| `hard.max_control_points` | 200，允许配置 6–2000；超出直接拒绝。首尾各三点，至少六点；少于六点不使用重叠边界特例。 |
| `hard.time_budget` | 0.50 s；从硬后端引导搜索开始至最终认证的总接收预算，不含前面的多项式采样／拟合；超时结果不发布。不是实时线程的抢占式上限。 |
| `hard.time_retries`、`hard.time_scale` | 6、1.3；初次外最多六次增大节点间隔，每次重新组装边界与运动锥。仅对模型报告不可行重试；几何冲突也可能不可行，增时不保证解决。 |
| `hard.search_resolution` | 0.10 m；A* 步长不小于体素分辨率。仅提供绕行参考，不作为认证。 |
| `hard.corridor_expansion_xy`、`hard.corridor_expansion_z` | 0.8 m、0.2 m；每段种子向两侧扩张的最大距离，按体素分辨率试扩。 |

硬模式完整处理链为：整个局部段 A* 引导 → 按弧长重采样参考点 → 为每个三次段建立盒状走廊 → 固定 `h` 求解 → 不可行时有界增时重解 → 独立检查端点、所有相关差分、每段四点 → 按最新空间复认证 → 更新本次局部轨迹。起点取输入位置／速度／加速度，终点取局部目标位置／速度和零加速度；它们不再只是拟合的软边界。硬模式通过可选查询回调让 A* 使用相同的已知自由机身认证，并额外留一个搜索步长及几何余量以帮助插值；搜索节点本身不替代最终走廊认证。原软模式不传回调，保留原双圆柱查询行为。

认证使用**原始体素**，将盒子扩成保守机身包络：XY 各扩大“圆柱半径 + 前后轴心偏移 + 净距”，下方扩大 `obstacles_inflation_z_up + 净距`，上方扩大 `obstacles_inflation_z_down + 净距`。逐体素核查全部体积及触及边界，不仅检查角点；因此不再叠加已膨胀层的半径。未知、越界、占据或超时均失败。相邻三次段共享的三个控制点同时约束在相关盒子中，不能只约束各段中点。**这是保守的全航向外包盒**：窄道和急弯可能确实可走但本方案无解，不能把无解解释为环境无路。

无解、超时、数值失败、空间版本失效和独立校核失败均不更新轨迹 ID、不回退发布软轨迹；继续使用现有 FSM 的重规划／紧急处置逻辑，旧轨迹不因此获得新的安全证书。现有 `EmergencyStop` 行为未改写，也不是本后端认证轨迹。空间版本检查依赖当前节点的 `SingleThreadedExecutor`；现有 `GridMap` 没有并发快照锁，不能直接改为多线程并发更新。若后续改变节点线程模型，必须先补充快照／同步。

验收命令：

```bash
colcon test --packages-select bspline_opt scan_planner --ctest-args --output-on-failure
colcon test-result --verbose
```

测试覆盖柜边解析解、相邻走廊冲突、三维而非逐轴限速、增时后的端点保持、未知／内部障碍／全机身包络、超时拒绝、完整硬模式规划与失败不更新，以及默认 L-BFGS 的正常规划。以上是离线和合成空间验证，不代表已完成真实机器人、动态障碍或窄弯场景认证。

## 快速启动

启动自定义确定性仿真器与规划器：

```bash
source install/setup.bash
ros2 launch scan_planner run.launch.py \
  is_real_world:=false navi_mode:=1 sensor_type:=lidar \
  controller_mode:=closed_loop use_gpu:=false
```


```bash
source install/setup.bash
ros2 launch scan_planner run.launch.py \
  is_real_world:=false navi_mode:=1 sensor_type:=lidar \
  controller_mode:=closed_loop use_gpu:=false \
  use_pcd_map:=true pcd_map_file:=/home/xiaoqi_wen/Desktop/scan/SCAN-Planner/map.pcd
```



在另一个终端启动 RViz2：

```bash
source install/setup.bash
ros2 launch scan_planner rviz.launch.py
```

RViz2 配置已适配 ROS 2 Humble：Go2 的 RobotModel 使用现有的 `meshes/base.dae`，Sliding Map Bounds 订阅 `/grid_map/sliding_map_bbox`，Goal 订阅 `/goal_point`。



导航模式说明：
- `navi_mode:=1`：使用 RViz2 的 2D 目标点工具选择导航目标
- `navi_mode:=2`：按照 ROS 2 参数文件中预设的 `fsm.waypoints` 路径点序列导航
- `navi_mode:=3`：订阅 `initial_path` 话题获取全局路径，并在局部范围内进行避障

控制器模式分为 `open_loop`（开环）和 `closed_loop`（闭环）两种。本次移植保留的核心启动参数包括：`is_real_world`、`navi_mode`、`sensor_type`、`controller_mode`、`use_gpu`、`use_pcd_map` 和 `pcd_map_file`。

当 `use_pcd_map:=true` 时，必须提供已有的 PCD 点云地图文件：

```bash
ros2 launch scan_planner run.launch.py \
  use_pcd_map:=true pcd_map_file:=/absolute/path/to/map.pcd
```

实际硬件部署时，激光惯导里程计（LIO）、相机和宇树（Unitree）驱动均为外部依赖，默认启动会将规划器输入映射到 `/LIO/odom_vehicle`、`/LIO/odom_imu`、`/LIO/clouds_lidar` 话题以及 RealSense 对齐深度图话题，可根据实际安装的驱动栈修改话题重映射配置。

## 配置与接口

规划器、控制器和仿真器的参数分别位于：
- `src/planner/plan_manage/config/planner.yaml`
- `src/planner/plan_manage/config/controllers.yaml`
- `src/planner/plan_manage/config/simulator.yaml`

ROS 2 参数名称使用点号分隔，例如 `grid_map.resolution`。预设路径点是由 xyz 三元组组成的浮点数组：

```yaml
scan_planner_node:
  ros__parameters:
    fsm.navi_mode: 2
    fsm.waypoints: [0.0, 0.0, 0.3, 5.0, 1.0, 0.3]
```

自定义消息类型为 `scan_planner_msgs/msg/Bspline` 和 `scan_planner_msgs/msg/DataDisp`。规划器相关话题均为相对话题，支持重映射，核心输出话题包括 `planning/bspline`、`planning/data_display` 和 `planning/go2_execution_frozen`。

关键点记录器现在是原生的 `rclpy` 可执行程序：

```bash
ros2 run scan_planner keypoint_recorder.py --output keypoints.yaml
```

## Gazebo Fortress / Go2 仿真

Go2 四足机器人物理模型基于 Gazebo Fortress、`ros_gz_sim` 和 `gz_ros2_control` 构建，对外提供 12 关节的 `joint_trajectory_controller`、`/joint_states` 话题、IMU 数据、四个足端接触力话题以及 `/clock` 时钟话题：

```bash
ros2 launch go2_description go2_sim.launch.py
```

如需在不启动物理仿真时查看模型，可运行：

```bash
ros2 launch go2_description go2_rviz.launch.py
```
旧版 Gazebo Classic 的轨迹/力可视化插件、外力插件以及宇树 ROS 1 专用插件已不在本 ROS 2 仿真版本中提供。


## 致谢

首先感谢原项目 [SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner) 的作者 Han Zheng、Zhe Chen、Yiwen Fu、Ming Yang 和 Tong Qin 开源其研究成果与实现。本仓库在保留原项目 Apache-2.0 许可证的前提下完成 ROS 2 移植，完整署名见 [NOTICE](NOTICE)。

SCAN-Planner 的实现借鉴了 EGO-Planner、ROG-Map、MARSIM、Mockamap 和 Leg-KILO 的算法思路与开源代码，真实机器人定位方案基于 Elevator-LIO / FAST-LIO2 实现。

## 许可证

本仓库遵循 [Apache License 2.0](LICENSE)。分发或派生本项目时，请保留 [NOTICE](NOTICE) 中的原项目署名与许可证信息。
