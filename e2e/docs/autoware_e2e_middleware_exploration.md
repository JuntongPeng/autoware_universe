# `autoware_universe` 探索报告：面向 End-to-End Driving Middleware

> 基线提交：`0ecf0e0`（`feat(control_command_gate): remove vehicle cmd gate dependency (#13754)`）  
> 仓库路径：[autoware_universe](file:///home/antigravity/JuntongPeng/autoware_universe)  
> 结论摘要：通过 **bypass 传统 `perception` / `planning` / 大部分 `map` 模块**，保留并封装 `vehicle/` 标定层、极简 `control/` 命令闸门（可选保留轨迹跟踪器）、无地图/无感知安全护栏与 `system/` 看门狗/MRM 框架，是现有 Autoware 实车迁移到 E2E 中间件成本最低、风险最可控的路线。

---

## 1. 仓库全景与生态边界（`autoware_universe` vs 外部仓库）

根据 [README.md](file:///home/antigravity/JuntongPeng/autoware_universe/README.md#L5-L6)、[build_depends_stable.repos](file:///home/antigravity/JuntongPeng/autoware_universe/build_depends_stable.repos#L1-L53)、[build_depends_nightly.repos](file:///home/antigravity/JuntongPeng/autoware_universe/build_depends_nightly.repos#L1-L23) 和 [packages_above.repos](file:///home/antigravity/JuntongPeng/autoware_universe/packages_above.repos#L1-L45)，当前仓库**不是完整的 Autoware 系统**，而是叠在 Autoware Core 之上的扩展包层：

| 层级 | 所在位置 | 关键包与职责 |
|---|---|---|
| 核心运行时与接口契约 | 外部 `autoware_core`（预装在 CI 镜像或 nightly 覆盖） | `autoware_msgs`、`autoware_component_interface_specs`、核心定位（`autoware_ekf_localizer`、`autoware_ndt_scan_matcher`、`twist2accel`、`gyro_odometer`、`stop_filter`）均**不在**本仓库 |
| 上层启动、驱动与工具 | 外部 `packages_above.repos` | `autoware_launch`（TF 静态外参/`robot_state_publisher` 所在）、LiDAR 驱动 `nebula` v0.3.2、去拷贝版 `transport_drivers`、GNSS 栈（`eagleye`、`rtklib_ros_bridge`、`llh_converter`）、`autoware_rviz_plugins` |
| GPU / 零拷贝中间件依赖 | 外部 `build_depends_stable.repos` | `core/cuda/autoware_cuda` v1.0.0、`core/cuda/cuda_blackboard` v0.5.0、`core/cuda/negotiated`、`middleware/external/agnocast` v2.4.1、`universe/external/managed_transform_buffer` v0.3.0 |
| 扩展算法与系统胶水 | 本仓库 `autoware_universe` | `common/`（如重导出接口规范的 [autoware_component_interface_specs_universe](file:///home/antigravity/JuntongPeng/autoware_universe/common/autoware_component_interface_specs_universe)）、`e2e/`、`sensing/`、`localization/`、`map/`、`perception/`、`planning/`、`control/`、`vehicle/`、`system/`、`api/`、`simulator/`、`evaluator/`、`visualization/` |

### 零拷贝 / GPU IPC 现状（重要现实差距）
- **`agnocast`**（通过 `autoware_agnocast_wrapper` + `LD_PRELOAD`）：已渗透到 `sensing/`（`cuda_pointcloud_preprocessor` 输入、`pointcloud_preprocessor`、`imu_corrector`、`radar_objects_adapter`）、`planning/`（`trajectory_gate`、`trajectory_selector`、`planning_validator`、`in_lane_mrm_planner`、`minimum_rule_based_planner`）、`localization/` 监控、`map_tf_generator`、`evaluator/` 及 `default_adapi_universe`。
- **`cuda_blackboard` + `negotiated`**：**仅**在 [autoware_cuda_pointcloud_preprocessor](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_cuda_pointcloud_preprocessor) 全部 5 个节点以及 `perception/` 的 7 个节点（`bevfusion`、`ground_segmentation_cuda`、`image_projection_based_fusion`、`lidar_centerpoint`、`lidar_frnet`、`lidar_transfusion`、`ptv3`）实例化；**`e2e/` 和 `planning/` 中完全没有采用**。
- **`managed_transform_buffer`**：主要用于 `sensing/autoware_pointcloud_preprocessor` 和 `cuda_concatenate_and_time_sync_node` 的共享基类。
- **`common/` 基础库**：[localization.hpp](file:///home/antigravity/JuntongPeng/autoware_universe/common/autoware_component_interface_specs_universe/include/autoware/component_interface_specs_universe/localization.hpp#L18-L30)、[control.hpp](file:///home/antigravity/JuntongPeng/autoware_universe/common/autoware_component_interface_specs_universe/include/autoware/component_interface_specs_universe/control.hpp#L18-L91)、[vehicle.hpp](file:///home/antigravity/JuntongPeng/autoware_universe/common/autoware_component_interface_specs_universe/include/autoware/component_interface_specs_universe/vehicle.hpp#L18-L71) 统一重导出 Core 契约并保留 TIER IV 扩展（如 `/control/command/actuation_cmd`）。`autoware_universe_utils` 提供 `TimeKeeper`/`ScopedTimeTrack`（见 [package.xml](file:///home/antigravity/JuntongPeng/autoware_universe/common/autoware_universe_utils/package.xml#L23)）；`tier4_api_utils` 已弃用。

---

## 2. 仓库内已有的 E2E / 大模型先例

### 2.1 端到端模型：[autoware_tensorrt_vad](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad)（`VadNode`）
仓库内唯一真正的传感器→轨迹端到端包。配置与启动见 [vad_carla_tiny.launch.xml](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/launch/vad_carla_tiny.launch.xml#L15-L109) 与 [vad_carla_tiny.param.yaml](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/config/vad_carla_tiny.param.yaml#L35-L165)（6 路环视相机 1600×900，顺序 `FRONT, BACK, FRONT_LEFT, BACK_LEFT, FRONT_RIGHT, BACK_RIGHT`，`backbone` FP16 / `head` & `head_no_prev` FP32，`sync_tolerance_ms: 500.0`）。

- **输入契约**（[vad_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/src/vad_node.cpp#L131-L157)）：
  - `~/input/image{0..5}`（`image_transport`，仅接受 `bgr8`/`bgra8`，见 [image_converter.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/lib/input_converter/image_converter.cpp#L43-L56)）
  - `~/input/camera_info{0..5}`（`sensor_msgs/msg/CameraInfo`）
  - `~/input/kinematic_state`（`nav_msgs/msg/Odometry`，QoS 1 Reliable）
  - `~/input/acceleration`（`geometry_msgs/msg/AccelWithCovarianceStamped`，QoS 1 BestEffort）
  - `/tf_static`（直接写入 `tf_buffer_.setTransform`，见 [vad_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/src/vad_node.cpp#L224-L232)）
- **输出契约**（[vad_node.hpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/src/vad_node.hpp#L155-L160)、[vad_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/src/vad_node.cpp#L116-L128)）：
  - `/planning/trajectory`（`autoware_planning_msgs/msg/Trajectory`）
  - `/planning/vad/candidate_trajectories`（`autoware_internal_planning_msgs/msg/CandidateTrajectories`）
  - `/perception/object_recognition/objects`（`autoware_perception_msgs/msg/PredictedObjects`）
  - `/perception/vad/map_points`（`visualization_msgs/msg/MarkerArray`，注：[vad_carla_tiny.launch.xml](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/launch/vad_carla_tiny.launch.xml#L66) 注释误写为 `PointCloud2`）
- **值得借鉴的 GPU 设计**（[vad_model.hpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/src/vad_model.hpp#L130-L152)）：
  - 3 个 `TrtCommon` engine 加载 `libautoware_tensorrt_plugins.so`，`backbone[out.0]` 零拷贝绑定到 `head[mlvl_feats.0]`（`load_head()` 在第 0 帧后绑定）。
  - 时序特征 `prev_bev` ↔ `out.bev_embed` 采用指针 ping-pong 交换（`setTensorAddress`），消除每帧 D2D 拷贝。
- **不适合直接当实车中间件的缺陷（已源码核实）**：
  1. **多相机同步极弱**：[synchronization_strategy.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/lib/synchronization_strategy.cpp#L40-L130) 由前视相机到达触发，**只校验** `front_cam` 与 `kinematic_state`/`acceleration` 的时间差，**完全不校验相机间同步**；丢帧相机用全黑图填充。
  2. **外参永久缓存**：[vad_interface.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/lib/vad_interface.cpp#L58-L75) 在矩阵任一元素 > `1e-6f` 后永久缓存 `scale * cam2img * base2cam`。
  3. **CPU→GPU 拷贝瓶颈**：[image_converter.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/lib/input_converter/image_converter.cpp#L103) 先在 CPU `clone()`，[multi_camera_preprocess.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/lib/networks/preprocess/multi_camera_preprocess.cpp#L128) 从分页主机内存 `cudaMemcpyAsync` H2D；[tensor.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/lib/networks/tensor.cpp#L90) 对 `out.ego_fut_preds` 做同步 D2H 拷贝；[net.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/lib/networks/net.cpp#L101) 硬编码 `kFLOAT`。
  4. **实车安全 Bug**：[trajectory_converter.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/lib/output_converter/trajectory_converter.cpp#L57) 硬编码 `t=0` 点速度为 `2.5` m/s；同文件 L135 与 L144 给 `candidate_trajectory.generator_id` 和 `generator_info.generator_id` 分别生成了**不同的随机 UUID**，会导致下游 `trajectory_validator` `.at()` 崩溃。

### 2.2 模块化 ML 规划器：[autoware_diffusion_planner](file:///home/antigravity/JuntongPeng/autoware_universe/planning/autoware_diffusion_planner)
**并非**传感器端到端模型，而是依赖 HD Map 的 ML 规划器。据 [diffusion_planner_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/planning/autoware_diffusion_planner/src/diffusion_planner_node.cpp#L157-L159) 与 [diffusion_planner_core.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/planning/autoware_diffusion_planner/src/diffusion_planner_core.cpp#L273-L283)：
- 硬依赖：`odometry`、`acceleration`、`tracked_objects`、`traffic_signals`、`turn_indicators`、`route`（`LaneletRoute`）和 `vector_map`（`LaneletMapBin`）。
- 亮点：同时支持 `tensorrt`（含可选 `CudaGraphExecutor`，见 [diffusion_planner.param.yaml](file:///home/antigravity/JuntongPeng/autoware_universe/planning/autoware_diffusion_planner/config/diffusion_planner.param.yaml#L1-L58)）和 `onnxruntime`（CPU/CUDA/TensorRT）。

### 2.3 多相机 TensorRT BEV 感知与自定义算子库
- [autoware_tensorrt_plugins](file:///home/antigravity/JuntongPeng/autoware_universe/perception/autoware_tensorrt_plugins/src/plugin_registration.cpp#L68-L99) 集中注册 11 个自定义 TRT 算子（含 `MultiScaleDeformableAttention`、`QuickCumsumCuda`、`ImplicitGemm`、`Rotate` 等），可直接被实验室自定义 E2E TRT 引擎复用。
- 多相机同步模式对比：
  - [autoware_tensorrt_bevformer](file:///home/antigravity/JuntongPeng/autoware_universe/perception/autoware_tensorrt_bevformer/src/bevformer_node.cpp#L158-L163) & [autoware_tensorrt_bevdet](file:///home/antigravity/JuntongPeng/autoware_universe/perception/autoware_tensorrt_bevdet/src/bevdet_node.cpp#L91-L93)：`message_filters::ApproximateTime(10)`（硬锁 6 路）。
  - [autoware_bevfusion](file:///home/antigravity/JuntongPeng/autoware_universe/perception/autoware_bevfusion/src/bevfusion_node.cpp#L236-L243)：`cuda_blackboard` `CudaPointCloud2` + **LiDAR 到达锚点**触发，超窗相机做 mask。
  - [autoware_camera_streampetr](file:///home/antigravity/JuntongPeng/autoware_universe/perception/autoware_camera_streampetr/src/node.cpp#L245-L266)：5 路 `image_transport` + 显式时间差阈值 `max_camera_time_diff: 0.15s`。

---

## 3. E2E Middleware 架构切分全景图与模块取舍矩阵

```mermaid
flowchart LR
  subgraph HW["实车硬件与外部驱动"]
    CAM["Cameras / LiDAR (nebula) / IMU / GNSS"]
    DBW["Vehicle CAN / DBW Driver"]
  end

  subgraph UP["保留: 最小上游层"]
    SENS["sensing 精简: imu_corrector / 可选 cuda_pointcloud_preprocessor"]
    LOC["localization (autoware_core EKF + geo_pose_projector / eagleye) + 外部静态 TF"]
  end

  subgraph E2E["新建: E2E Driving Middleware"]
    SYNC["Zero-Copy 帧环形缓存与严格时间同步"]
    RUN["可插拔推理引擎 (TRT / PyTorch / VLA)"]
    SHIM["ADAPI / Diag 适配垫片 + Shadow Log"]
  end

  subgraph DOWN["保留: 下游控制与标定层"]
    TGATE["Option A: trajectory_gate (无图无感知)"]
    FOLL["trajectory_follower_node (MPC+PID)"]
    CGATE["control_command_gate (ID 11/12/13/14/21)"]
    CONV["vehicle: raw_vehicle_cmd_converter (油门刹车表+VGR)"]
  end

  subgraph SAFE["保留/适配: 独立安全与健康层"]
    AEB["AEB (点云+IMU, check_autoware_state=false)"]
    WDG["topic_state_monitor / pipeline_latency_monitor"]
    DIAG["diagnostic_graph_aggregator (自定义 YAML)"]
    DMM["driving_mode_manager + mrm_emergency_stop"]
  end

  CAM --> SENS --> SYNC
  CAM --> LOC
  LOC -->|"/localization/kinematic_state + acceleration + TF"| SYNC
  SYNC --> RUN
  RUN -->|"Option A: Trajectory"| TGATE --> FOLL --> CGATE
  RUN -->|"Option B: Control"| CGATE
  CGATE -->|"/control/command/control_cmd"| CONV -->|"/control/command/actuation_cmd"| DBW
  CAM --> AEB
  LOC --> AEB
  RUN --> WDG --> DIAG --> DMM
  DMM -->|"source/change"| TGATE
  DMM -->|"source/change"| CGATE
  SHIM --> DIAG
```

| 顶层目录 | 建议决策 | 说明 |
|---|---|---|
| `perception/` | **Bypass** | 仅复用 [autoware_tensorrt_plugins](file:///home/antigravity/JuntongPeng/autoware_universe/perception/autoware_tensorrt_plugins/src/plugin_registration.cpp#L68-L99) 算子库 |
| `planning/` | **大部分 Bypass** | 仅可保留无图无感知的 [autoware_trajectory_gate](file:///home/antigravity/JuntongPeng/autoware_universe/planning/autoware_trajectory_gate/src/trajectory_gate.cpp#L28-L99)（及纯动力学插件 `VehicleConstraintFilter`）；避开 `trajectory_selector` 和未改动的 `planning_validator` |
| `map/` | **Bypass** | [autoware_map_tf_generator](file:///home/antigravity/JuntongPeng/autoware_universe/map/autoware_map_tf_generator/src/pcd_map_tf_generator_node.cpp#L79-L93) 只发 RViz 用的 `map -> viewer`，不提供定位 TF |
| `sensing/` | **精简保留 / 直连** | 尽量绕过 CPU JPEG 解压；保留 `imu_corrector`，可选保留 `cuda_pointcloud_preprocessor`（注意仍含 CPU H2D 拷贝） |
| `localization/` | **最小保留** | 保持 `/localization/kinematic_state`、`acceleration` 和 TF；可脱离 HD-Map NDT 改用 GNSS+IMU+轮速（`eagleye` / `geo_pose_projector`）+ 外部 `ekf_localizer` |
| `control/` | **核心保留** | Option A 保留 `trajectory_follower_node` + `control_command_gate`；Option B 仅保留 `control_command_gate` + 独立安全盾（`AEB`） |
| `vehicle/` | **必须保留** | `raw_vehicle_cmd_converter`（油门/刹车查表 + VGR/转向标定）与在线标定工具，避免 E2E 策略耦合实车执行器非线性 |
| `system/` | **精简重构** | 用自定义 YAML 配置 `diagnostic_graph_aggregator`；保留 `driving_mode_manager`、`mrm_emergency_stop_operator`、`topic_state_monitor`、`pipeline_latency_monitor`、`topic_relay_controller` |
| `api/` | **适配保留** | `default_adapi_universe` 可用 `node_keys_file` 裁剪 `perception`/`planning`/`routing` |
| `visualization/` | **按需保留** | `OperationModeDebugPanel`、`AutowareStatePanel`、`ControlModeDisplay`、`tier4_vehicle_rviz_plugin` 适合实车安全员接管与状态监控 |
| `simulator/` / `evaluator/` | **直接复用** | CARLA 自带 `use_e2e_planning:=true` 旁路模式（注意 lag，见 6.4）；`kinematic_evaluator` 无图无感知，control/planning evaluator 缺图时自动跳过地图指标 |

---

## 4. 上游切入点（传感器、零拷贝传输与最小自车状态）

### 4.1 传感器预处理瓶颈（`sensing/`）
- **图像**：[image_transport_decompressor.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_image_transport_decompressor/src/image_transport_decompressor.cpp#L75-L163) 是纯 CPU `cv::imdecode` + `cv::cvtColor` + 消息拷贝，且无 `agnocast` / `cuda_blackboard`。E2E 中间件应尽量直读相机 raw 驱动或 GPU/NVJPEG 解码缓冲。
- **点云**：[cuda_pointcloud_preprocessor_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_cuda_pointcloud_preprocessor/src/cuda_pointcloud_preprocessor/cuda_pointcloud_preprocessor_node.cpp#L209-L245) 与 [cuda_pointcloud_preprocessor.cu](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_cuda_pointcloud_preprocessor/src/cuda_pointcloud_preprocessor/cuda_pointcloud_preprocessor.cu#L289-L291) 存在**文档与代码不一致**：文档宣称全 GPU 零拷贝，但实际输入订阅的是 CPU `PointCloud2`（`PointXYZIRCAEDT`）并做 H2D 拷贝，每帧还执行 **2 次** `cudaStreamSynchronize`（L451、L472），**仅输出**发布为 `cuda_blackboard::CudaPointCloud2`。后续的 [cuda_concatenate_and_time_sync_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_cuda_pointcloud_preprocessor/src/cuda_concatenate_data/cuda_concatenate_and_time_sync_node.cpp#L35-L59) 及体素/离群点滤镜才是真 GPU-resident。
- **CPU 点云滤镜**：[filter.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_pointcloud_preprocessor/src/filter.cpp#L316-L327) 旧回调存在栈对象深拷贝；`lanelet2_map_filter_node` 依赖 HD Map，应丢弃。
- **IMU**：[imu_corrector_core.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_imu_corrector/src/imu_corrector_core.cpp#L57-L179) 支持纯静态 bias 校正并转到 `base_link`（可保留）；但 [gyro_bias_estimator.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_imu_corrector/src/gyro_bias_estimator.cpp#L84-L88) 硬依赖 `~/input/pose_ndt`，去掉 NDT 后应 bypass 或重映射该 pose。
- **Radar 与标定检查**：[radar_static_pointcloud_filter_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_radar_static_pointcloud_filter/src/radar_static_pointcloud_filter_node.cpp#L53-L62) 存在源码 Bug（`getTransformedVelocity` 变换后仍返回未变换的 `velocity_stamped.vector`）。若使用 [calibration_status_classifier.param.yaml](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_calibration_status_classifier/config/calibration_status_classifier.param.yaml#L30-L34)，必须把 `prerequisite.objects_check.enabled` 设为 `false`，否则绕过感知后标定检查会被跳过。

### 4.2 最小自车状态与 TF 契约
上游需要向 E2E/控制/系统层保证的**唯一核心自车契约**（见 [test_localization.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/common/autoware_component_interface_specs_universe/test/test_localization.cpp#L35-L59)）：
- `/localization/kinematic_state`（`nav_msgs/msg/Odometry`，depth 1，RELIABLE，VOLATILE）
- `/localization/acceleration`（`geometry_msgs/msg/AccelWithCovarianceStamped`，depth 1，RELIABLE，VOLATILE）
- `/localization/initialization_state`（`LocalizationInitializationState`，depth 1，RELIABLE，TRANSIENT_LOCAL）
- TF 树：`map -> odom -> base_link -> <sensor_frames>`（**`autoware_universe` 不发布这些 TF**；外参 TF 由外部 `autoware_launch` / `robot_state_publisher` 提供，动态 `map/odom -> base_link` 由 `autoware_core` 的 `ekf_localizer` 提供）。

**是否可以去掉重型 HD-Map LiDAR NDT？可以。** 可用外部 `packages_above.repos` 中的 `eagleye` + `rtklib_ros_bridge` + `llh_converter`，配合仓库内无图无 PCD 依赖的 [geo_pose_projector.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/localization/autoware_geo_pose_projector/src/geo_pose_projector.cpp#L32-L103)（仅需 `/map/map_projector_info`，注意其 ENU 协方差互换假设）及 `autoware_core` EKF，并保留无图监控 [localization_error_monitor.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/localization/autoware_localization_error_monitor/src/localization_error_monitor.cpp#L46-L91) 与 [pose_instability_detector.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/localization/autoware_pose_instability_detector/src/pose_instability_detector.cpp#L63-L151)。应弃用 `yabloc`、`autoware_landmark_based_localizer`（均强依赖 Lanelet2）。

---

## 5. 下游切入点对比（Trajectory 级 vs Control 级）

### 方案 A：Trajectory-level（推荐作为默认起步方案）
**链路**：`E2E` →（可选 [autoware_trajectory_gate](file:///home/antigravity/JuntongPeng/autoware_universe/planning/autoware_trajectory_gate/src/trajectory_gate.cpp#L28-L99)）→ [controller_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_trajectory_follower_node/src/controller_node.cpp#L88-L105)（MPC/PurePursuit + PID）→ [control_command_gate.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_control_command_gate/src/control_command_gate.cpp#L120-L132) → [node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/vehicle/autoware_raw_vehicle_cmd_converter/src/node.cpp#L45-L210)（`raw_vehicle_cmd_converter`）→ 实车 DBW。

- `trajectory_gate`（无图无感知，ID `101` = `main`）：启动时为 `invalid_source_id`，**必须调用 `~/source/change` 服务**才会转发；超时阈值 `0.3s` warn / `0.5s` error（[trajectory_gate.param.yaml](file:///home/antigravity/JuntongPeng/autoware_universe/planning/autoware_trajectory_gate/config/trajectory_gate.param.yaml#L1-L10)）。
- `autoware_trajectory_follower_node`：**5 个轮询输入全部必齐**才工作（`reference_trajectory`、`current_odometry`、`current_steering`、`current_accel`、`current_operation_mode`），周期 `0.03s`（[trajectory_follower_node.param.yaml](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_trajectory_follower_node/param/trajectory_follower_node.param.yaml#L6-L9)），支持 `spatial`/`temporal` 参考模式。若需要更轻量跟踪器，仓库另有仅需 `Odometry + Trajectory` 的 [simple_trajectory_follower_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_trajectory_follower_node/src/simple_trajectory_follower_node.cpp#L41-L88)。
- **优点**：E2E 输出频率（5–10 Hz）与底盘控制频率（33 Hz）解耦；直接复用实车已调参的 MPC/PID 与在线转向零偏补偿 `steering_offset_update`；安全边界更直观（可叠 `control_validator`）。

### 方案 B：Control-level（适合高频/低延迟 Direct-Control E2E）
**链路**：`E2E` 直接发 `autoware_control_msgs/msg/Control` → [control_command_gate.launch.xml](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_control_command_gate/launch/control_command_gate.launch.xml#L3-L33) 的 `~/inputs/main/control`（默认映射 `/control/trajectory_follower/control_cmd`）→ `/control/command/control_cmd` → `raw_vehicle_cmd_converter` → `/control/command/actuation_cmd` → 实车 DBW。

- 注意：`autoware_external_cmd_selector`（[external_cmd_selector_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_external_cmd_selector/src/autoware_external_cmd_selector/external_cmd_selector_node.cpp#L37-L115)）输出的是踏板/方向盘角（`PedalsCommand` + `SteeringCommand`），需经 [autoware_external_cmd_converter](file:///home/antigravity/JuntongPeng/autoware_universe/vehicle/autoware_external_cmd_converter/src/node.cpp#L31-L35) 正向查表才转回 `Control`。对于直接输出 `(acceleration, steering_tire_angle)` 的 E2E 模型，**跳过它们直连 `control_command_gate`** 更干净。
- **代价**：E2E 模型必须承担 30+ Hz 闭环稳定性，且需自行消费 `/vehicle/steer_offset_estimator` 的 `steering_offset_update`（[node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/vehicle/autoware_steer_offset_estimator/src/node.cpp#L59-L95)）。

### 为什么几乎必须保留 `vehicle/` 标定层？
E2E 模型与 MPC 输出的是车型无关的物理量（期望加速度 `m/s²`、前轮转角 `rad`），而非实车油门/刹车踏板开度与方向盘转角：
- [autoware_raw_vehicle_cmd_converter](file:///home/antigravity/JuntongPeng/autoware_universe/vehicle/autoware_raw_vehicle_cmd_converter/config/raw_vehicle_cmd_converter.param.yaml#L3-L33)：通过二维查表 `accel_map.csv` / `brake_map.csv` 吸收滚阻、风阻与蠕行非线性，并用 `vgr` 多项式或 `steer_map.csv`+PID 完成前轮转角↔方向盘角转换。（注：`VehicleAdaptor` 当前仍是空壳 stub。）
- [autoware_accel_brake_map_calibrator](file:///home/antigravity/JuntongPeng/autoware_universe/vehicle/autoware_accel_brake_map_calibrator/src/accel_brake_map_calibrator_node.cpp#L54-L92)：利用实车日志在线修正动力/刹车衰减，**避免车辆磨损后重训 E2E 模型**。

---

## 6. 实车 Bypass 必踩的“隐式耦合坑”

### 6.1 杀掉 `perception` / `planning` 会导致无法 Engage 或立即触发 MRM
当前仓库的 **Engage 链路已经重构**（不少旧文档/SVG 已过时，源码内已无 `/system/operation_mode/availability` 发布者）：
1. [aggregator.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_diagnostic_graph_aggregator/src/node/aggregator.cpp#L55-L57) 与 [driving_mode_mapping.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_diagnostic_graph_aggregator/src/node/driving_mode_mapping.cpp#L53-L70) **只发布** `/system/driving_mode/available` 和 `/system/driving_mode/continuable`（`tier4_system_msgs/msg/DrivingModeFlag`），模式 `1002` 映射到 `/autoware/modes/autonomous{/available}`（[default.param.yaml](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_diagnostic_graph_aggregator/config/default.param.yaml#L20-L36)）。
2. 任何叶子诊断节点消失后，`TimeoutLevel` 在 **`1.0s`** 内变为 `STALE`（[levels.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_diagnostic_graph_aggregator/src/common/graph/levels.cpp#L109-L125)），通过 `AndLogic` 将 `1002` 拉为 `false`。
3. **接管前**：[driving_mode_manager](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_driving_mode_manager/src/core/main.cpp#L290-L292) 拒绝切入 `AUTONOMOUS`；[operation_mode.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/api/autoware_default_adapi_universe/src/operation_mode.cpp#L145-L151) 对 ADAPI 返回 `ERROR_NOT_AVAILABLE`。
4. **行驶中**：`DefaultPlugin::decide()`（[default.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_driving_mode_manager/src/plugin/default.cpp#L64-L75)）立即切入 `ComfortableStop(2002)` 或无条件退回 `EmergencyStop(2001)`。
5. **隐藏旧状态阻塞**：[autoware_state.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/api/autoware_default_adapi_universe/src/compatibility/autoware_state.cpp#L27-L38) 会让 `/autoware/state` 卡死在 `INITIALIZING`，除非 8 个 `/system/component_state_monitor/component/launch/*`（含 `perception`、`planning`、`map`）全报 `available: true` 且 `localization_state == INITIALIZED`、`routing_state != UNKNOWN/UNSET`（而 `shift_decider` 和默认 `AEB` 都读 `/autoware/state`！）。
6. **跨模块隐式发布者**：`driving_mode_manager` 订阅的 `/system/driving_mode/stable` 实际由 [autonomous_mode_transition_flag_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_operation_mode_transition_manager/src/autonomous_mode_transition_flag_node.cpp#L36-L122) 发布，它必须收到含 `"autonomous"` 的 `/system/driving_mode/info` 才会输出，且默认订阅未 remap 的 `trajectory_follower_control_cmd`。

**解法**：用自定义诊断图 YAML 将被 bypass 的感知/规划叶子替换为 `type: ok` 常量节点（[const.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_diagnostic_graph_aggregator/src/common/logics/const.cpp#L50-L53)）或替换为 E2E 心跳节点；裁剪 [topics.yaml](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_component_state_monitor/config/topics.yaml#L1-L183) 中已旁路的话题（空模块列表评估为 `true`）；使用 `node_keys_file` 裁剪 [default_adapi.launch.py](file:///home/antigravity/JuntongPeng/autoware_universe/api/autoware_default_adapi_universe/launch/default_adapi.launch.py#L38-L78)。

### 6.2 `control_command_gate`（新）vs `vehicle_cmd_gate`（旧）
- 最新提交 `0ecf0e0` 已让 `autoware_control_command_gate` 和 `autoware_stop_mode_operator` 彻底移除对 `autoware_vehicle_cmd_gate` 的包依赖，本地生成 `IsFilterActivated.msg`。
- **新闸门坑点**：默认启动源为 `builtin`（`-2.4 m/s²` 急刹+双闪，[builtin.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_control_command_gate/src/command/builtin.cpp#L33-L64)）；且 [timeout_diagnostics.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_control_command_gate/src/common/timeout_diagnostics.cpp#L26-L39) 初始化为 `STALE` 并以 **`0.5s` 定时器刷新**——这意味着即使 E2E 开始发消息，也必须等过一次 `0.5s` tick 后 `~/source/change` 才会接受切换。另：NaN/Inf 消息会被 [subscription.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_control_command_gate/src/command/subscription.cpp#L22-L30) 直接丢弃并最终触发 `2.0s` 超时退回 `builtin`。
- **旧版迁移割裂**：[operation_mode_transition_manager.launch.xml](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_operation_mode_transition_manager/launch/operation_mode_transition_manager.launch.xml#L12-L22) 和 [autoware_carla_interface.launch.xml](file:///home/antigravity/JuntongPeng/autoware_universe/simulator/autoware_carla_interface/launch/autoware_carla_interface.launch.xml#L256-L303) 的 `use_e2e_planning:=true` 仍指向旧 `vehicle_cmd_gate`（且 remap 了旧话题名 `/trajectory_follower/control_cmd`）。
- **未接线的 MRM 算子**：[mrm_steering_hold_stop_operator.launch.xml](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_mrm_steering_hold_stop_operator/launch/mrm_steering_hold_stop_operator.launch.xml#L11) 发布到 `.../inputs/in_lane_stop/control`，但 [default.param.yaml](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_control_command_gate/config/default.param.yaml#L3-L9) 和 `driving_mode_manager` `DefaultPlugin` 都未定义 `in_lane_stop` 源 ID，若启用必须补配置或重映射到 `emergency_stop`。

### 6.3 安全兜底与校验节点：哪些真能“无图无感知”复用？

| 节点 | 依赖 HD Map? | 依赖 3D 对象? | 复用建议与源码陷阱 |
|---|---|---|---|
| [autoware_autonomous_emergency_braking](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_autonomous_emergency_braking/src/node.cpp#L354-L425) | **否** | 可选（默认 `false`） | **最佳原始传感器安全盾**（点云 + IMU 预测轨迹）。需设 `check_autoware_state: false`（[param](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_autonomous_emergency_braking/config/autonomous_emergency_braking.param.yaml#L4-L11)），否则硬读 `/autoware/state == DRIVING` |
| [autoware_control_validator](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_control_validator/src/control_validator.cpp#L394-L412) | **否** | **否** | 适合方案 A。陷阱：未收到 `/api/operation_mode/state` 且处于 `AUTONOMOUS + control_enabled` 时会静默将所有检查重置为 valid |
| [autoware_trajectory_validator](file:///home/antigravity/JuntongPeng/autoware_universe/planning/autoware_trajectory_validator/src/detail/trajectory_validator.cpp#L34-L136) | 3/4 插件需要 | 1/4 插件需要 | 仅 `VehicleConstraintFilter` 无图无感知；`uuid_to_name.at()` 在 `VAD` UUID 不匹配时直接抛异常崩溃 |
| [autoware_planning_validator](file:///home/antigravity/JuntongPeng/autoware_universe/planning/planning_validator/autoware_planning_validator/include/autoware/planning_validator/types.hpp#L106-L129) | **是** | **是** | `is_ready()` 硬卡 `obstacle_pointcloud` 与 `route_handler`，未修改前无法在无图无感知栈输出任何内容 |
| [autoware_trajectory_selector](file:///home/antigravity/JuntongPeng/autoware_universe/planning/autoware_trajectory_selector/src/trajectory_selector_node.cpp#L185-L197) | **是** | **是** | 硬编码允许前缀 `DiffusionPlanner_` / `MinimumRuleBasedPlanner_`，静默丢弃其他 E2E 轨迹 |
| [autoware_collision_detector](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_collision_detector/src/node.cpp#L391) | **否** | **是（含崩溃 Bug）** | 即使 `use_dynamic_object: false`，L391 仍无条件解引用 `*object_ptr_` 导致空指针崩溃 |
| [autoware_spheric_collision_detector](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_spheric_collision_detector/src/spheric_collision_detector_node/spheric_collision_detector_node.cpp#L50-L74) | 否（launch 多余参数） | **是（`DetectedObjects`）** | 依赖 3D 检测框 + `map` TF |
| [autoware_lane_departure_checker](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_lane_departure_checker/src/lane_departure_checker_node/lane_departure_checker_node.cpp#L174-L214) | **是** | **否** | `isDataReady()` 强依赖 `LaneletMapBin` + `LaneletRoute` |
| [autoware_predicted_path_checker](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_predicted_path_checker/src/predicted_path_checker_node/predicted_path_checker_node.cpp#L71-L101) | **否** | **是（`PredictedObjects`）** | 强依赖 3D 预测对象及 gate `SetStop` 服务 |

### 6.4 闭环仿真与 MRM 细节
- CARLA 自带 `use_e2e_planning:=true` 模式及伪造 `OperationModeState` 的 [carla_operation_mode_publisher.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/simulator/autoware_carla_interface/src/carla_operation_mode_publisher.cpp#L35-L84)，但仍挂着旧 `vehicle_cmd_gate`，若要和实车新闸门对齐需同步调整 launch。
- `mrm_comfortable_stop_operator` 只往 `/planning/scenario_planning/max_velocity_candidates` 发限速（[mrm_comfortable_stop_operator_core.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_mrm_comfortable_stop_operator/src/mrm_comfortable_stop_operator_core.cpp#L35-L44)），bypass 规划后失效；应优先复用无图无感知的 [mrm_emergency_stop_operator_core.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_mrm_emergency_stop_operator/src/mrm_emergency_stop_operator_core.cpp#L34-L62) 与（接线后的）[mrm_steering_hold_stop_operator_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_mrm_steering_hold_stop_operator/src/mrm_steering_hold_stop_operator_node.cpp#L61-L81)。
- `pipeline_latency_monitor`（[pipeline_latency_monitor_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_pipeline_latency_monitor/src/pipeline_latency_monitor_node.cpp#L92-L115)）未初始化时默认报 `OK`，必须搭配 [topic_state_monitor.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_topic_state_monitor/src/topic_state_monitor.cpp#L43-L106) 共同作为 E2E 模型心跳/时延看门狗。
- `mrm_reset_manager`（[mrm_reset_manager.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_mrm_reset_manager/src/mrm_reset_manager/mrm_reset_manager.cpp#L117-L118)）无 route 时会卡在抑制态，需配置 `enable_autoware_ready_actions:=false`（单 ECU 设 `is_redundant:=false`）。

---

## 7. 面向 End-to-End Driving 时代的 Middleware 核心设计建议

1. **零拷贝多模态帧环形缓存与严格时间同步层**  
   弥补 `autoware_tensorrt_vad` 只校验前视相机与自车时间差、且反复 CPU `clone` + H2D 拷贝的短板。在中间件内部用共享内存 / CUDA IPC（可评估直接对接 `cuda_blackboard`、`agnocast` 或独立 shm/GPU ring buffer）维护带硬件时间戳的多相机、点云与自车运动学帧，支持可配置的“主传感器锚点 + 跨相机最大偏移容忍 + 显式缺帧策略”。
2. **模型运行时解耦（可插拔 Backend）**  
   将 ROS 2 / Autoware 协议适配从推理引擎剥离，向上提供统一张量/结构化观测接口，使同一套实车中间件能无缝切换 C++ TensorRT（复用 `autoware_tensorrt_plugins` 与 `prev_bev` ping-pong 零拷贝）、PyTorch/ONNX 研究原型，以及异步/多频率的 VLA（如 vLLM/远程推理服务）模型。
3. **无图无感知 Safety Shield & Fallback MRM 通道**  
   把 `autoware_autonomous_emergency_braking`（`check_autoware_state: false`）、动力学约束校验（轨迹速度/加速度/曲率/NaN 拦截）与 `mrm_steering_hold_stop_operator` / `mrm_emergency_stop_operator` 组合为独立于 E2E 模型的最后防线；配合 `topic_state_monitor` + `pipeline_latency_monitor` 对 E2E 推理超时/卡死做毫秒级闸门切换。
4. **ADAPI / 诊断图适配垫片（Engage & Takeover Shim）**  
   提供精简版诊断图 YAML 与 `component_state_monitor` 配置，接管 `1002 (autonomous)` 可用性聚合与 `/system/driving_mode/stable` 心跳，同时屏蔽未启用的 `perception`/`planning`/`routing` 依赖；让测试车仍可直接使用现有的安全员接管按钮和 RViz 面板（`OperationModeDebugPanel`、`ControlModeDisplay`）。
5. **Shadow Mode 与闭环数据回流**  
   利用 [trajectory_gate](file:///home/antigravity/JuntongPeng/autoware_universe/planning/autoware_trajectory_gate/src/trajectory_gate.cpp#L28-L99) / [control_command_gate](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_control_command_gate/src/control_command_gate.cpp#L120-L132) 的多源结构天然支持“安全员或规则栈控车 + E2E 模型后台静默输出”的 Shadow Mode 对比，结合 `kinematic_evaluator` 与带严格时间戳对齐的触发式数据落盘（MCAP/rosbag2），形成实车→数据→评估闭环。
