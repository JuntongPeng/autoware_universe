# E2E Driving Middleware & Web Cockpit 技术设计文档（Design Doc）

> **版本**：v1.0（Draft for Review）  
> **基线仓库**：[autoware_universe](file:///home/antigravity/JuntongPeng/autoware_universe)（commit `0ecf0e0`）  
> **目标场景**：实验室现有 Autoware 实车（多目相机 + LiDAR + Radar + 可选 GNSS/IMU），E2E 模型输出 **轨迹（Trajectory）**，支持**本机或网线连接的局域网推理设备**与**高流畅度前台 Web Cockpit**。

---

## 1. 设计目标、核心原则与重构边界

### 1.1 四大核心架构原则
1. **Autoware-as-DBW-Library（反向做加法）**：不启动 `autoware_launch` 全家桶，彻底砍掉 `perception/`、`planning/`、`map/`、`api/`、`diagnostic_graph_*`、`driving_mode_manager`、`operation_mode_transition_manager`、`shift_decider`。仅保留 **底盘线控标定 + 轨迹跟踪 + 命令闸门 + 原始传感器 AEB/MRM + 局部连续里程计**（约占仓库 5% 代码）。
2. **控制环与数据/UI/局域网彻底隔离**：
   - Host ECU（车载工控机）强制锁死本地回环 DDS：`ROS_LOCALHOST_ONLY=1`（Humble）/ `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`（Jazzy+）及 CycloneDDS `127.0.0.1` + `AllowMulticast=false`。
   - **Browser 零 ROS/DDS**；局域网推理网卡（如 `eth_infer` `10.42.0.0/24`，可选 MTU 9000）**严禁跑 DDS**，仅走自定义二进制帧流与轻量控制面 RPC。
   - **无控制面单点故障（No Orchestrator SPOF）**：杀掉浏览器或 `e2e_orchestrator` **绝不影响** 33 Hz 跟踪控制、`e2e_safety_supervisor` 与 100 ms 局域网租约安全熔断（租约心跳由 `e2e_runtime_bridge` 直接向 supervisor 汇报）。
3. **Host 单调时钟为唯一真值（Clock-Skew Immune）**：所有传感器帧与外置推理回传的 `capture_timestamp_ns` 均以 Host ECU `CLOCK_MONOTONIC` 为锚点原样回显，**永远不比较远端推理机的系统墙钟**。
4. **物理防线可验证、不依赖 HD-Map**：E2E 模型与常规控制均运行在连续平滑的局部 `odom` 系下；保留 `vehicle/` 油门/刹车查表与转向 `vgr` 标定层，使模型与实车执行器非线性解耦。

---

## 2. 系统总体拓扑与模块划分

```mermaid
flowchart TB
  subgraph UI["操作终端 (车内触控屏 / 平板 / 笔记本)"]
    WEB["e2e_cockpit_ui (React 18 + WebGL2 BEV, 60 FPS)"]
  end

  subgraph HOST["Host ECU (车载工控机 | ROS_LOCALHOST_ONLY=1)"]
    ORCH["e2e_orchestrator (uWebSockets + cgroup v2 DAG 编排器)"]
    SENS["Tier-0 传感器驱动 (Cam / LiDAR / Radar / IMU / 可选 GNSS)"]
    ODOM["Tier-1 local_odom (imu_corrector + gyro_odometer + odom 积分 + twist2accel + TF)"]
    HUB["Tier-2 e2e_sensor_hub (多模态软同步 + /dev/shm CUDA IPC + NVJPEG/LZ4 打包)"]
    REC["e2e_recorder (C++ MCAP 直写 + 30s 环形缓存事件落盘)"]
    BRIDGE["e2e_runtime_bridge (本地 IPC / 局域网 TCP 客户端 + 100ms 租约 + Shadow ADE/FDE)"]
    SUP["e2e_safety_supervisor (100Hz 状态机 + 轨迹护栏 + AEB/Radar TTC + 档位)"]
    FOLL["autoware_trajectory_follower_node (MPC+PID, 33.3Hz)"]
    GATE["autoware_control_command_gate (IDs: 11 stop / 12 main / 22 in_lane_stop)"]
    MRM["autoware_mrm_steering_hold_stop_operator (33.3Hz)"]
    AEB["autoware_autonomous_emergency_braking (点云+IMU, 无图无感知)"]
    CONV["autoware_raw_vehicle_cmd_converter (油门刹车表 + VGR)"]
    RELAY["autoware_topic_relay_controller (硬件隔离前最后一道软件哑音门)"]
    DBW["实车 CAN / DBW Driver"]
  end

  subgraph LAN["外接推理机 (独立网线 eth_infer | 无 DDS)"]
    AGENT["e2e-agentd (mDNS + gRPC 控制面 + 100ms Lease + 二进制数据面)"]
    MODEL["Model Worker (tensorrt_cpp / python_uv / docker / vla_async)"]
  end

  WEB <-->|"REST + telemetry.bin 20Hz + bev 10Hz + MJPEG/WebRTC"| ORCH
  SENS --> HUB
  SENS --> ODOM
  SENS --> AEB
  SENS --> REC
  ODOM --> HUB
  ODOM --> FOLL
  ODOM --> SUP
  HUB -->|"Local: /dev/shm + cudaIpc"| BRIDGE
  HUB -->|"Pre-encoded NVJPEG"| REC
  BRIDGE <-->|"TCP_NODELAY LanFramePacket / TrajectoryResponse"| AGENT
  ORCH <-->|"gRPC Control + StreamLogs WS (无 DDS)"| AGENT
  AGENT <-->|"UDS / CUDA IPC"| MODEL
  BRIDGE -->|"/e2e/raw_trajectory (odom)"| SUP
  BRIDGE -->|"/e2e/bridge/metrics + /e2e/shadow/metrics"| REC
  AEB -->|"/diagnostics: aeb_emergency_stop"| SUP
  SENS -->|"Raw RadarTracks/Scan"| SUP
  SUP -->|"/e2e/validated_trajectory (odom)"| FOLL
  SUP -->|"/e2e/operation_mode_state"| FOLL
  SUP -->|"Trigger + Gear/Lights + ~/source/change"| GATE
  SUP -->|"InLaneStopTrigger.trigger"| MRM
  FOLL -->|"/control/trajectory_follower/control_cmd"| GATE
  MRM -->|"inputs/in_lane_stop/control"| GATE
  GATE -->|"/control/command/control_cmd"| CONV
  CONV -->|"/control/command/actuation_cmd"| RELAY
  RELAY -->|"/vehicle/dbw/actuation_cmd"| DBW
  DBW -.->|"/vehicle/status/*"| ODOM
  DBW -.->|"/vehicle/status/*"| SUP
```

| 组件 | 进程归属 | 职责边界 | 实时/隔离属性 |
|---|---|---|---|
| `e2e_msgs` / `proto` | 共享契约 | 定义 `ObservationFrame`、`LanFramePacket`、`model.yaml` schema、`telemetry.bin`、`e2e-agentd` gRPC | 静态生成 C++ / Python / TS 绑定 |
| `e2e_sensor_hub` | Host ECU | 动态按 UI 掩码订阅/软同步多模态帧；维护 `T_odom_baselink` 200 Hz 插值环；生成本地零拷贝 shm 或 LAN 压缩包及缩略图流 | 独立 C++，禁止在控制核运行 |
| `e2e_runtime_bridge` | Host ECU | 适配本地 shm / 远端 `e2e-agentd`；管理 **100 ms 数据租约**；`base_link(t_capture) -> odom` 轨迹变换与延迟补偿；实时 Shadow ADE/FDE 计算 | 独立 C++，直连 supervisor |
| `e2e_safety_supervisor` | Host ECU | 唯一控制权裁决者（100 Hz）；取代 Autoware 状态机、诊断图、`shift_decider`；轨迹合法性护栏 + AEB/Radar TTC + 人工接管瞬断 | 绑定 RT 核，无 UI/LAN 阻塞依赖 |
| `e2e_recorder` | Host ECU | 基于 `rosbag2_storage_mcap` + raw CDR `GenericSubscription` 直写 MCAP；维护 30 s 环形缓存执行事件切片落盘 | `nice +5`，脱离 RT 核 |
| `e2e_orchestrator` | Host ECU | C++20 `uWebSockets` + cgroup v2 进程 DAG 管理器；静态托管前端；代理 `e2e-agentd` 控制面 RPC 与日志 | 非安全关键（崩溃不停车） |
| `e2e_cockpit_ui` | 浏览器 | React 18 + TypeScript + Vite + WebGL2 BEV（offline 静态包，零 CDN，零 ROS） | 60 FPS 渲染，4 Hz 节流控件刷新 |
| `e2e-agentd` | 推理机（本地/LAN） | 设备发现、硬件遥测、模型 `Preflight` / `SpinUp` / `WarmUp` / `Stop`、日志流、**失联 300 ms 自动杀孤儿进程释放显存** | 支持裸机 systemd 运行 |

---

## 3. 流畅前台 UI（E2E Web Cockpit）与进程编排器设计

### 3.1 为什么抛弃 RViz2 / rosbridge，如何实现 60 FPS 流畅度？
现有仓库 [web_server.py](file:///home/antigravity/JuntongPeng/autoware_universe/api/autoware_default_adapi_universe/script/web_server.py#L1-L64) 只是一个阻塞式 Flask 版本查询接口；而 RViz2 把单线程 Qt/Ogre 渲染绑死在 CPU 全量点云/大图 DDS 反序列化上，rosbridge JSON/base64 则会引发 3–10× 膨胀和 JS GC 卡顿。本设计采用 **四通道解耦**：
- **数据热路径零 React 重渲染**：`/ws/telemetry` (`telemetry.bin`, 20 Hz, 2–6 KB/帧) 以 `arraybuffer` 直接写入 Zustand 内的可变 `Float32Array`/`DataView`；WebGL2/deck.gl BEV 画布在 `requestAnimationFrame` 中直读 TypedArray 实现 60 FPS；React 文字/徽章仅通过 **4 Hz 节流 selector** 更新。
- **二进制帧头（24 B 小端）**：`magic:u16=0xE2E1`, `version:u16=1`, `msg_type:u16`, `flags:u16`, `seq:u64`, `capture_timestamp_ns:u64`（后接 `payload_len:u32` + payload）。
  - `/ws/telemetry`（20 Hz）：`0x01` 自车/DBW/Supervisor/TTC、`0x02` 传感器 FPS/丢帧/同步偏移与 `modality_valid_mask`、`0x03` 轨迹（`odom` & `base_link`）+ ADE/FDE、`0x04` 全链路分阶段耗时、`0x05` 录制/磁盘/GPU/PTP 状态。
  - `/ws/bev`（10 Hz 独立连接，防队头阻塞）：`0x10` 体素降采样 LiDAR（15 cm 步长，≤30k 点，`int16` xyz + `uint8` 强度 = 7 B/pt ≤ 210 KB）、`0x11` Radar Doppler 矢量。
  - `/ws/events`（JSON ≤4 Hz）：DAG 状态跳变、互锁报错、Shadow 切片触发通知。
  - `/ws/logs/{unit_or_session}`（纯文本流）：连接时推送最近 500 行（后端环形缓存 2000 行）并实时追加。
- **硬件降采样相机缩略图**：`e2e_sensor_hub` 旁路输出 `480×270` @ 10–15 Hz JPEG Q70（~25–40 KB/帧，6 路合计 1.5–3.6 MB/s）→ 车内有线触控屏走 `GET /api/v1/streams/cam/{id}.mjpg`，平板 Wi-Fi 可选 NVENC H.264 WebRTC WHEP `POST /api/v1/streams/cam/{id}/whep`（折叠视频栏自动暂停编码）。

### 3.2 单屏高对比度 UI 布局原型（暗色模式，触控热区 ≥48px）

```text
┌────────────────────────────────────────────────────────────────────────────────────────┐
│ [2. DBW & 互锁栏]  [DISCONNECTED | STANDBY | ENGAGED]  [Pre-Arm 9/9 ✓]  [SHADOW|AUTO]  │
│                    ⚠ OVERRIDE 状态横幅 (闪烁橙)              [   E-STOP (Esc/Space*) ] │
├──────────────────┬──────────────────────────────────────────────────┬──────────────────┤
│ [1. Sensor 矩阵] │                                                  │ [4. 设备与模型]  │
│ Preset: MultiMod │      WebGL2 BEV Cockpit (60 FPS)                 │ ● Local RTX4090  │
│ ☑ cam_f  30Hz 4ms│      - 稀疏 LiDAR + Radar Doppler 矢量           │ ● Orin-Box (LAN) │
│ ☑ cam_b  30Hz 5ms│      - E2E 预测轨迹(按 vx 着色)                  │   2.5GbE RTT 1ms │
│ ☑ cam_fl 30Hz 6ms│      - Shadow 真值偏差走廊 & AEB TTC 弧          │   PTP 12us 18/24G│
│ ☑ lidar  10Hz 0ms│                                                  │ Model: VAD-v0.1  │
│ ☑ radar  20Hz 8ms│  [可折叠 2×3 相机缩略图栏: Full/Split/Cam Wall]   │ Profile: q90_full│
│ ☐ gnss   OFF     │                                                  │ [Preflight][Spin]│
│  [REQ][OPT] 徽章 │                                                  │ Warmup ●●●● Ready│
├──────────────────┴──────────────────────────────────────────────────┴──────────────────┤
│ [3. Recorder & Shadow 工作台]  [Manual | Shadow 连续 | Shadow 30s 环形缓存] [●REC/STOP]│
│ Profile: minimal_shadow | Disk: 18 MB/s · 412 GB free | Ring: 100% | [Bookmark (B)]    │
│ ADE 0.34m · FDE@1s 0.18m · FDE@2s 0.51m · FDE@3s 0.92m | 耗时: sync|enc|lan|inf|dec|br │
└────────────────────────────────────────────────────────────────────────────────────────┘
*注：焦点位于文本框（如输入 IP / Bookmark 标签 / Tag）时强制禁用 Space 快捷急停，防止误触。
```

### 3.3 四大功能区交互逻辑与 REST / WebSocket API 清单

| 功能区 | 关键交互与安全互锁规则 | 核心 REST 接口 |
|---|---|---|
| **① Sensor Stream 矩阵** | 支持 Preset 一键切换（`Full Multi-Modal` / `6-Cam Vision` / `Front-Only` / `LiDAR+IMU`）；每路可独立控制 `driver_running`（物理拉起/关停驱动进程）与 `hub_enabled`（热静音掩码，不重启 hub）；同步偏移胶囊：绿 `≤20ms` / 琥珀 `≤50ms` / 红 `>50ms`。自动比对当前 `model.yaml` 的 `required`/`optional` 模态：`AUTO` 态下禁止停用必选传感器（返回 `409`）。 | `GET /api/v1/sensors`<br>`PATCH /api/v1/sensors/{id}`<br>`POST /api/v1/sensors/preset/{pid}`<br>`POST /api/v1/units/{uid}/restart`<br>`GET /api/v1/dag` |
| **② 线控（DBW）三级隔离与接管栏** | `DISCONNECTED`（断 CAN TX + 停 converter + 哑音 relay）↔ `STANDBY`（只读车辆状态 + 影子推理 + relay 哑音）↔ `ENGAGED`（需 Pre-Arm 全绿 + **1.0s 长按或滑动确认**）。升档严格互锁，降档与 `E-STOP` 永远一键瞬切零确认弹窗。局域网旁观电脑默认只读，需单写者锁 + 短配对 PIN 才能调用 `/api/v1/dbw/*`（车内 loopback `estop` 永远豁免）。 | `GET /api/v1/dbw/status`<br>`POST /api/v1/dbw/stage`<br>`POST /api/v1/dbw/mode`<br>`POST /api/v1/dbw/estop`<br>`POST /api/v1/dbw/mrm/reset` |
| **③ 录制与 Shadow Mode 工作台** | 三模式：`MANUAL`（常规连续 MCAP）、`SHADOW_CONTINUOUS`（全量含 E2E 轨迹与 Shadow 指标）、`SHADOW_RING`（30s RAM/NVMe 环形缓存，在人工接管、AEB/TTC 报警、ADE/FDE 超阈或点按 `Bookmark(B)` 时切片落盘 `[t_event-15s, t_event+10s]`）。统一 3 档录制配置：`minimal_shadow` / `training_full` / `debug_raw`；磁盘护栏：**`<50 GB` 告警、`<20 GB` 自动降级为事件切片、`<15 GB` 强制停录**。 | `GET /api/v1/recorder/status`<br>`POST /api/v1/recorder/start`<br>`POST /api/v1/recorder/stop`<br>`POST /api/v1/recorder/bookmark`<br>`PATCH /api/v1/recorder/triggers`<br>`GET /api/v1/recorder/clips` |
| **④ 计算设备与模型 Spin-Up 抽屉** | 自动展示 Local GPU 与 mDNS 发现的 LAN `e2e-agentd` 卡片（含 `+ Add Static IP` 入口），显示链路速率、RTT、PTP 偏移、显存/温度/租赁健康；按选定设备返回其 `model.yaml` 列表与推荐传输档位（估算 `Mbps > 80% link_mbps` 时标红警告）。点击 `Spin Up` 依次走 `Preflight → SpinUp → WarmUp → HEALTHY`，就绪前锁死 `AUTO`；`AUTO` 态下禁止热删模型（`409`，除非 `?force=true` 先入 `MRM_STOP`）。 | `GET /api/v1/devices`<br>`POST /api/v1/devices/static`<br>`POST /api/v1/sessions/preflight`<br>`POST /api/v1/sessions`<br>`GET/DELETE /api/v1/sessions/{id}`<br>`WS /ws/logs/session:{id}` |

### 3.4 `e2e_orchestrator` 进程 DAG 管理器
每个单元运行在独立 Linux `cgroup v2`（`pidfd` 跟踪 + `MemoryMax` + `CPUQuota` + `CPUAffinity`），状态机：`STOPPED → STARTING → WARMING → HEALTHY → DEGRADED → STOPPING → FAILED`（另有 `SOFT_MUTED`）：
- **Tier 0（热插拔传感器）**：`cam_{front,back,fl,bl,fr,br}`、`lidar_main`、`radar_front`、`imu_raw`、`gnss_rx`
- **Tier 1（自车状态）**：`local_odom`（`requires: [imu_raw]`, `wants: [dbw_feedback, gnss_rx]`）
- **Tier 2（数据面）**：`e2e_sensor_hub`（`requires: [local_odom]`）
- **Tier 3（线控与安全组 `dbw_bridge`）**：`dbw_can_driver`、`actuation_relay`、`dbw_control_stack`（随三级隔离切换启停）
- **Tier 4（推理与录制）**：`model_session:{id}`、`e2e_runtime_bridge`、`e2e_recorder`（优雅停机宽限 `5.0s` 刷新 MCAP trailer；其他单元 `2.0s`）

*爆炸半径保证*：`e2e_recorder`、`e2e_cockpit_ui` 或非必选传感器崩溃，**绝不影响** `local_odom`、`dbw_bridge` 与 `e2e_safety_supervisor`。

---

## 4. 局域网外接推理设备发现、远程 Spin-Up 与高速数据通路

### 4.1 发现、隔离与三通道分离
- **专用直连网口**：Host ECU 与推理机通过独立网线/VLAN（如 `10.42.0.0/24`）互联，不跑任何 ROS DDS。
- **自动发现**：`e2e-agentd` 广播 mDNS `_e2e-compute._tcp.local.`（TXT 含 `agent_ver`, `gpu`, `vram_gb`, `proto`, `port`, `ptp`），同时在 `orchestrator.yaml` 支持 **Static IP 回退**（适配无多播路由的直连网线）。
- **三通道物理防阻塞**：
  1. **控制面**（gRPC/HTTP2，mTLS 或 PSK）：Lifecycle RPC、1 Hz `AgentTelemetry` 遥测（`link_speed_mbps`, `rtt_ms`, `ptp_offset_ns`, GPU/VRAM/温度, 本地模型列表）。
  2. **数据与租约面**（独立 `TCP_NODELAY` 二进制 socket，单在途帧/drop-oldest 队列，**由 `e2e_runtime_bridge` 直连**）：`LanFramePacket` ⇄ `TrajectoryResponse` + **100 ms `LeasePing` 心跳**。
  3. **日志面**（独立 WS `StreamLogs`）：2000 行环形缓冲，拥塞时 drop-oldest。

### 4.2 远程 Spin-Up 与拔网线熔断时序图

```mermaid
sequenceDiagram
  autonumber
  participant UI as e2e_cockpit_ui
  participant ORCH as e2e_orchestrator
  participant BR as e2e_runtime_bridge
  participant SUP as e2e_safety_supervisor
  participant AG as e2e-agentd (LAN GPU)
  participant W as Model Worker

  UI->>ORCH: POST /api/v1/sessions/preflight
  ORCH->>AG: gRPC Preflight(model_id, transport_profile)
  AG-->>ORCH: {ok, checks[], est_vram_mb, sm_ok, nvjpeg_ok}
  UI->>ORCH: POST /api/v1/sessions (Spin Up)
  ORCH->>AG: gRPC SpinUp(session_id, model_id, runtime, lease_ttl_ms=300)
  AG->>W: 隔离拉起 (setsid/cgroup / docker --network none)
  ORCH->>BR: 绑定 data/lease socket 到 session_id
  ORCH->>AG: gRPC WarmUp(dummy_frame, num_iters=3)
  AG->>W: 跑通解码→预处理→TRT/PyTorch→后处理 (CUDA graph/ping-pong 预热)
  W-->>AG: WarmUp OK (p50_ms, p99_ms, vram_after_mb)
  AG-->>ORCH: READY
  loop 正常推理 & 100ms 租约心跳 (不经过 orchestrator!)
    BR->>AG: LeasePing(seq, host_monotonic_ns) [每 100ms]
    BR->>AG: LanFramePacket(capture_timestamp_ns, ...)
    AG->>W: UDS / CUDA IPC
    W-->>AG: waypoints[base_link], backbone_age_ms
    AG-->>BR: TrajectoryResponse(echo capture_timestamp_ns)
    BR->>SUP: /e2e/raw_trajectory (odom) + lease_ok
  end
  Note over BR,AG: 异常: 网线拔出 / Agent 挂死
  AG--xW: 3×100ms 未收 Ping (300ms) -> SIGTERM/SIGKILL 回收显存
  BR->>SUP: 3×100ms 未收 ACK (300ms) -> agent_lease_lost=true
  SUP->>SUP: <10ms 切换 AUTO -> MRM_STOP (总响应 ~310-340ms < 500ms 闸门超时)
```

- **支持的 4 种 Worker 运行时适配器**：
  - `tensorrt_cpp`：原生 C++ runner，加载 `.engine` 与 [autoware_tensorrt_plugins](file:///home/antigravity/JuntongPeng/autoware_universe/perception/autoware_tensorrt_plugins/src/plugin_registration.cpp#L68-L99)（复用 11 个自定义算子）。
  - `python_uv`：`uv run --offline --no-sync` 锁定虚拟环境，经二进制 UDS 与 `e2e-agentd` 通讯（无 JSON/ROS 开销）。
  - `docker`：`docker run --rm --init --gpus all --network none --ipc=private -v /run/e2e-agent/<sid>:/ipc <image>@sha256:...`。
  - `vla_async`：双速率异步架构（慢速 VLM 2–5 Hz 更新隐状态，快速动作头 10–20 Hz 输出；回传动作帧 `capture_timestamp_ns` 与 `backbone_age_ms` 供安全监督评估场景陈旧度）。

### 4.3 标准化 `model.yaml` 清单示例（`schema_version: 1`）

```yaml
schema_version: 1
id: vad_carla_tiny_v1
name: "VAD CARLA Tiny"
version: "0.1.0"
runtime: tensorrt_cpp          # tensorrt_cpp | python_uv | docker | vla_async
artifact_entry: "models/vad/v0.1/vad-carla-tiny_backbone.engine"
plugins_path: "/opt/autoware/lib/libautoware_tensorrt_plugins.so"
min_sm_arch: "8.6"
estimated_vram_mb: 6144

execution:
  target_hz: 10.0
  max_inference_ms: 80.0
  warmup_iters: 3
  frame_reset_on_gap_ms: 1000  # 断帧超阈值自动重置时序状态 (如 VAD prev_bev ping-pong)
  runtime_args: { precision: fp16, use_cuda_graph: false, vla_backbone_hz: null }

modalities:                    # 驱动 UI Sensor 矩阵必选/可选依赖校验
  required:
    cameras: { count: 6, order: [FRONT, BACK, FRONT_LEFT, BACK_LEFT, FRONT_RIGHT, BACK_RIGHT],
               width: 1600, height: 900, encoding: bgr8, intrinsics_required: true,
               extrinsics_frame: base_link, rectify: false }
    ego_state: { needs_accel: true, history_s: 0.0 }
  optional:
    lidar: { logical_id: lidar_top, format: xyzi, min_points: 1000, roi_m: [-30,-16,-2,30,16,4] }
    radar: { max_objects: 64, frame: base_link }
    gnss_goal: { frame: odom }
    nav_command: { enum: [UNKNOWN, LEFT, RIGHT, STRAIGHT, CHANGE_LEFT, CHANGE_RIGHT], default: STRAIGHT }

outputs:
  trajectory: { frame: base_link_t_capture, fields: [x, y, yaw, vx], horizon_s: 3.0, dt_s: 0.5, num_points: 6, includes_t0: false }
  aux_outputs: [objects_3d, map_polylines]

transport:                     # 统一枚举 (与 UI / LanFramePacket 共享)
  preferred_local: local_cuda_ipc  # local_shm_ipc | local_cuda_ipc
  preferred_lan: lan_nvjpeg_q90    # lan_nvjpeg_q90 | lan_nvjpeg_q95 | lan_nvjpeg_q80_half | lan_raw_resized
  max_wire_mbps: 450
  max_frame_age_ms: 400            # TRT: 350 warn / 400 reject / 500 MRM; VLA: 600 reject / 750 MRM
  lease_ttl_ms: 300
  allow_drop_optional: true
```

### 4.4 本地零拷贝 vs 局域网 `LanFramePacket` 与带宽/延迟预算
- **统一枚举**：`transport_profile` ∈ `{local_shm_ipc, local_cuda_ipc, lan_nvjpeg_q90, lan_nvjpeg_q95, lan_nvjpeg_q80_half, lan_raw_resized}`；`nav_command` ∈ `{0=UNKNOWN, 1=LEFT, 2=RIGHT, 3=STRAIGHT/LANE_FOLLOW, 4=CHANGE_LEFT, 5=CHANGE_RIGHT}`（兼容 VAD `default_command: 3`）。
- **本地零拷贝 (`ObservationFrame`, `/dev/shm/e2e_obs_ring`, 8 槽 SPMC)**：初始化时仅调用一次 `cudaIpcGetMemHandle()`；因仓库 [cuda_pointcloud_preprocessor.cu](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_cuda_pointcloud_preprocessor/src/cuda_pointcloud_preprocessor/cuda_pointcloud_preprocessor.cu#L289-L291) 实际上仍做 CPU H2D 拷贝和 2× `cudaStreamSynchronize`，改为由 `e2e_sensor_hub` 统一做**单次 pinned-memory (`cudaHostAlloc`) H2D staging**。跨容器需 `--ipc=host`。
- **局域网 `LanFramePacket`（64 B 小端帧头 + TLV + XXH32）**：
  - `magic="E2EF"`, `version=1`, `frame_id`, `capture_timestamp_ns`（Host `CLOCK_MONOTONIC`）, `calib_epoch`, `stream_enabled_mask`, `modality_valid_mask`, `nav_command`。
  - TLV 负载：`0x01 EGO_STATE`（`T_odom_baselink[16]`、twist、accel、可选 `gnss_goal`、IMU 窗，~1.5 KB）；`0x02 CALIB_TABLE`（`calib_epoch` 变更时才发，~4 KB）；`0x10..0x17 CAM_i`（NVJPEG/resized）；`0x20..0x23 LIDAR_i`（GPU ROI 裁剪 `x∈[-50,80], y∈[-40,40], z∈[-3,5]` + `LZ4`）；`0x30..0x35 RADAR_i`（`N×24 B`: x,y,z,vr,rcs,flags）。
- **典型带宽与传输延迟估算**（6×1600×900 相机 + 128 线 ROI 点云 ~80k pts `PointXYZIRC` 16 B + 5×Radar + Ego/IMU）：
  - 未压缩基线（禁走 1GbE）：相机 6×4.32 MB@10 Hz = 2.07 Gbps；原始 `PointXYZIRCAEDT` 150k pts = 384 Mbps（[cuda_pointcloud_preprocessor.param.yaml](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_cuda_pointcloud_preprocessor/config/cuda_pointcloud_preprocessor.param.yaml#L12) 上限 691k pts = 1.77 Gbps）。
  - 压缩负载（`lan_nvjpeg_q90` ~220 KB/cam + `LZ4` ROI LiDAR ~0.75 MB + Radar 36 KB ≈ **2.11 MB/帧**）：**10 Hz ≈ 21 MB/s (169 Mbps)**（雨夜/多雷达峰值 ~280 Mbps）；**20 Hz 相机 + 10 Hz LiDAR ≈ 280 Mbps**；**30 Hz 相机 + 10 Hz LiDAR ≈ 384 Mbps**（`lan_nvjpeg_q80_half` 800×450 约 96 Mbps @ 10 Hz）。

| 物理链路 | 可用带宽 | 2.11 MB 传输耗时 | 端到端编解码+传输 (Enc+Wire+Dec) | 工程结论 |
|---|---|---|---|---|
| **1 GbE** | ~940 Mbps | ~18 ms | **23–28 ms** | 10 Hz 可用（建议配降采样/Q80）；≥20 Hz 抖动大 |
| **2.5 GbE** | ~2.35 Gbps | ~7.2 ms | **11–15 ms** | **推荐甜点**（稳跑 10–30 Hz NVJPEG Q90 + ROI LiDAR） |
| **10 GbE** | ~9.4 Gbps | ~1.8 ms | **4.5–8 ms** | 无瓶颈，可支持 10–20 Hz 未压缩 BGR8 或双回波全量点云 |

---

## 5. 多模态软同步、局部连续 `odom` 与轨迹延迟补偿

### 5.1 无 HD-Map、无强制 GNSS 的最小 `local_odom` 栈
注：`ekf_localizer`、`gyro_odometer`、`twist2accel`、`vehicle_velocity_converter` 均位于外部 `autoware_core`；仓库内 [autoware_map_tf_generator](file:///home/antigravity/JuntongPeng/autoware_universe/map/autoware_map_tf_generator/README.md#L5-L7) 仅发布 RViz 用的 `map → viewer`，直接弃用。
- **静态外参**：`robot_state_publisher` → `/tf_static`（`base_link → {imu_link, lidar_*, camera_*, radar_*, gnss_link}`）。
- **轮速与 IMU**：`vehicle_velocity_converter`（`R/V/10`，见 [test_sensing.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/common/autoware_component_interface_specs_universe/test/test_sensing.cpp#L35-L41)）+ [imu_corrector_core.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_imu_corrector/src/imu_corrector_core.cpp#L57-L179)（**关闭动态偏置**，`correct_for_static_bias: true`，`correct_for_dynamic_bias: false`，**禁用**强依赖 `pose_ndt` 的 [gyro_bias_estimator.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_imu_corrector/src/gyro_bias_estimator.cpp#L84-L88)）。
- **局部里程计（推荐 `local_odom_integrator`）**：`gyro_odometer` 输出 `base_link` 线/角速度 → **有界纯 SE(2)/SE(3) 轮速-IMU 航位推算积分器**（避免无 NDT 更新时 twist-only `ekf_localizer` 协方差无界发散）发布：
  - `/localization/kinematic_state`（`nav_msgs/Odometry`, `odom → base_link`, `R/V/1`, 50–100 Hz，见 [test_localization.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/common/autoware_component_interface_specs_universe/test/test_localization.cpp#L44-L49)）及动态 `/tf` `odom → base_link`。
  - `twist2accel` → `/localization/acceleration`（`AccelWithCovarianceStamped`, `R/V/1`）。
- **可选 GNSS 目标参考**：需要导航目标点时启用 [geo_pose_projector.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/localization/autoware_geo_pose_projector/src/geo_pose_projector.cpp#L32-L103)（需静态原点 `/map/map_projector_info`，`R/TL/1`，见 [test_map.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/common/autoware_component_interface_specs_universe/test/test_map.cpp#L36-L42)），**强制设置 `publish_tf: false`**，避免 RTK 跳变干扰连续 `odom` 跟踪。

### 5.2 Anchor-Based 多模态软同步策略
- `e2e_sensor_hub` 将所有传感器时间戳统一归算至 **Host `CLOCK_MONOTONIC` ns**（禁止直接使用未对齐的外部 PTP 域时间作为 `capture_timestamp_ns`）。
- **锚点优先级**：启用 `primary_lidar`（10 Hz）时以其为锚点 → 关闭 LiDAR 时自动切至 `front_cam` → 两者都关则 `fixed_timer_hz`。最大尾部等待 `max_skew_wait_ms = 15 ms`。
- **容忍窗口**：Camera `±25 ms` (20–30 Hz) / `±50 ms` (10 Hz)；Radar `±40 ms`；IMU 取 `[t_capture - 100 ms, t_capture]` 最多 32 个样本；GNSS `±200 ms`；`T_odom_baselink(t_capture)` 从 200 Hz 环中线性/SLERP 插值。
- **严禁黑图补假帧**（修复 [synchronization_strategy.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/lib/synchronization_strategy.cpp#L84-L95)）：缺失或超时传感器在 `modality_valid_mask` 置 `0` 并将 `age_ms` 设为 `UINT16_MAX`。

### 5.3 `base_link(t_capture)` → `odom` 延迟补偿与 Shadow 指标
`e2e_runtime_bridge` 收到模型回传 `[x_k, y_k, yaw_k, vx_k]` 与原样回显的 `capture_timestamp_ns` 后，从 5 s @ 100 Hz 历史环查出 `T_odom_baselink(t_capture)`：
- 位置与航向角变换：
  $$P_{\text{odom}}[k] = T_{\text{odom\_baselink}}(t_{\text{capture}}) \cdot [x_k, y_k, 0, 1]^\top$$
  $$\text{yaw}_{\text{odom}}[k] = \operatorname{atan2}(d_y, d_x), \quad d = R_{\text{odom\_baselink}}(t_{\text{capture}}) \cdot [\cos(\text{yaw}_k), \sin(\text{yaw}_k), 0]^\top$$
- 设 `header.frame_id = "odom"`、`header.stamp = ros_time(capture_timestamp_ns)`（保留真实采集时刻供年龄检查）、`time_from_start[k] = k * dt_s`，**不丢弃已过去的航点**（`drop_past_points: false`），MPC 会自动将当前自车位姿投影到未来有效段，从而**天然补偿 80–300 ms 推理延迟**。
- **顺便修复 [trajectory_converter.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/e2e/autoware_tensorrt_vad/lib/output_converter/trajectory_converter.cpp#L57) 的 3 个遗留问题**：`t=0` 速度取 `t_capture` 真实车速（非硬编码 `2.5 m/s`）；缺失 `yaw`/`vx` 时做前向弦角（步长 `<0.05m` 保持航向）与弧长差分平滑；统一 `generator_id` UUID。
- **Shadow Mode 实时偏差评估（100 Hz 真值环，统一插值至 0.1 s 网格 `τ_j ∈ (0, h]`）**：
  - 当 `t_now >= t_c + h`（`h ∈ {1.0, 2.0, 3.0} s`）时增量计算：`e(τ) = hypot(x_pred(τ) - x_gt(t_c+τ), y_pred(τ) - y_gt(t_c+τ))`、`FDE@h = e(h)`、`ADE@h = mean(e(τ_j))` 及自车系纵/横向误差 `[lon_err@h, lat_err@h]`。静止态（`v < 0.3 m/s`）打标跳过统计。
  - 默认切片触发：`FDE@2s > 1.5 m` 或 `ADE@3s > 1.0 m` 或 `|lat_err@1s| > 0.5 m`（冷却 `5 s`），推送给 `e2e_recorder` 执行 `[t_event-15s, t_event+10s]` 落盘。

---

## 6. 线控 Bridge、独立安全护栏与保留 Autoware 节点接线规范

### 6.1 `e2e_safety_supervisor` 状态机（100 Hz）

```mermaid
stateDiagram-v2
  [*] --> DISCONNECTED
  DISCONNECTED --> MANUAL: UI 升至 STANDBY (DBW 只读上线, relay=false)
  MANUAL --> DISCONNECTED: UI 降至 DISCONNECTED
  MANUAL --> SHADOW: UI 切 SHADOW (仍静音, 启用轨迹校验/ADE/TTC 试算)
  SHADOW --> MANUAL: UI 退出 SHADOW
  SHADOW --> AUTO: UI 升至 ENGAGED + Pre-Arm 全绿 + 1s 确认
  AUTO --> MANUAL: 人工刹车/转向接管 (零防抖瞬切, override_latched=true)
  AUTO --> SHADOW: UI 主动退出 AUTO
  AUTO --> MRM_STOP: AEB ERROR / Radar TTC<1.2s / 轨迹超时 / 租约断连(300ms) / 闸门异常
  MRM_STOP --> MANUAL: 人工接管 (驾驶员拥有最高权限)
  MRM_STOP --> MANUAL: |v_ego|<0.05 m/s 且故障清除且 UI 点击 Reset MRM
```

- **轨迹动力学护栏**（`/e2e/raw_trajectory` → 校验通过才发 `/e2e/validated_trajectory`）：
  1. 结构合法性：`points.size() >= 2`，所有位置/四元数（范数 `1 ± 1e-2`）/速度/加速度/时间戳有限（非 NaN/Inf）。
  2. 端到端年龄 `t_now - capture_timestamp_ns`：**TRT**（`350ms` 告警 / `400ms` 拒收帧 / `500ms` 入 `MRM_STOP`）；**VLA**（`600ms` 拒收 / `750ms` 入 `MRM_STOP`）。单帧异常最长 hold 上帧 `250ms`。
  3. 动力学包络：曲率 `|κ| <= tan(max_steer)/wheelbase`；速度 `[-3.0, 25.0] m/s`（行驶 `v_ego > 0.3 m/s` 禁切倒车）；`|ax| <= 5.0 m/s²`；`|jerk| <= 8.0 m/s³`。
  4. 连续性跳变：距自车横向偏移 `<= 1.5 m`、航向偏差 `<= 0.5 rad`、1s 处相对上帧横向跳变 `<= 1.5 m`。
- **双源物理兜底（无图无感知）**：
  - **`AEB` 监听**：订阅 `/diagnostics` 中 `hardware_id == "autonomous_emergency_braking"` 且 `name` 含 `"aeb_emergency_stop"`（见 [node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_autonomous_emergency_braking/src/node.cpp#L162-L163)），`ERROR` → 立即 `MRM_STOP(PROFILE_EMERGENCY)`；`AUTO` 下诊断超时 `>0.5s` → `MRM_STOP(PROFILE_MODERATE)`。
  - **轻量 Radar Doppler TTC**：直读原始 `RadarTracks` / `RadarScan`（**避开**有未旋转速度返回 Bug 的 [radar_static_pointcloud_filter_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/sensing/autoware_radar_static_pointcloud_filter/src/radar_static_pointcloud_filter_node.cpp#L53-L62)），同时旋转位置与速度至 `base_link`；过滤走廊 `0 < x < 30 m, |y| < width/2 + 0.4 m` 内靠近目标，连续 2 帧 `TTC < 1.2s (x < 15m)` → `MRM_STOP(PROFILE_EMERGENCY)`；`TTC < 2.2s` → UI 告警。
- **简化档位与人工接管**：`AUTO` 时 `v_cmd > 0.05` → `DRIVE`，`v_cmd < -0.05`（且静止 ≥0.5s）→ `REVERSE`；`MRM_STOP` 行驶中保持 `NONE`（停稳 2s 可选挂 `PARK`）。一旦 `ControlModeReport != AUTONOMOUS` 或底盘刹车/扭矩 override 置位，**同一回调内**下发 `OperationModeState={STOP, false}`（重置 MPC/PID）、`relay_on=false`、`~/source/change(11: stop)` 并锁存 `override_latched=true`。
- **arm/MRM 关键时序约束**：升入 `DBW_ENGAGED` 前必须确认 `11: stop` 已持续输出 hold 减速（`-1.5 m/s²`, `vel=0`）并走过闸门 `0.5s` `TimeoutDiag` 定时器，**然后**才置 `relay_on=true`；进入 `MRM_STOP` 时保持 `relay_on=true` 以便执行刹停（`OperationModeState={STOP, false}` 仅重置 MPC/PID，不影响 DBW 执行）。

### 6.2 保留 Autoware 底层节点精确接线与 **2 个已核实源码坑位修复**

> [!WARNING]
> **源码核实 Bug 1 — `nominal_filter` 会截断 `mrm_steering_hold_stop_operator` 急刹指令**  
> [control_command_filter.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_control_command_gate/src/common/control_command_filter.cpp#L78-L79)（及 L106–109）对称截断至 `±lon_acc_lim_for_lon_vel` 与 `±lon_jerk_lim_for_lon_acc`，默认 [default.param.yaml](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_control_command_gate/config/default.param.yaml#L24-L25)（`[5.0, 5.0, 5.0, 4.0]` / `[80.0, 5.0, 5.0, 4.0]`）会把 `emergency` 曲线的 **`-6.0 m/s²` / `-20.0 m/s³`** 削到 `-4.0..-5.0`。  
> **修复**：将 `nominal_filter` 减速度/加加速度上限调高至 `>6.0 / >20.0`（正常 E2E 轨迹的 `5.0 / 8.0` 仍由 `e2e_safety_supervisor` 护栏卡死），或为源 `22: in_lane_stop` 增加 filter bypass。
>
> **源码核实 Bug 2 — `InLaneStopTrigger` 字段名**  
> [mrm_steering_hold_stop_operator_node.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_mrm_steering_hold_stop_operator/src/mrm_steering_hold_stop_operator_node.cpp#L87) 读取的是 **`msg->trigger` (`bool`)**，而非 `msg->active`。

| 保留节点 | 关键输入映射（类型 / QoS） | 输出映射（类型 / QoS） | 必改参数覆写 |
|---|---|---|---|
| [autoware_trajectory_follower_node](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_trajectory_follower_node/src/controller_node.cpp#L176-L235) | `reference_trajectory` ← `/e2e/validated_trajectory` (`R/V/1`)<br>`current_odometry` ← `/localization/kinematic_state` (`R/V/1`)<br>`current_steering` ← `/vehicle/status/steering_status` (`R/V/1`)<br>`current_accel` ← `/localization/acceleration` (`R/V/1`)<br>`current_operation_mode` ← `/e2e/operation_mode_state` (`R/TL/1`) | `/control/trajectory_follower/control_cmd` (`Control`, `R/TL/1`)<br>`/control/trajectory_follower/predicted_trajectory` (`R/V/1`) | `ctrl_period: 0.03`, `trajectory_reference_mode: "spatial"`, `timeout_thr_sec: 0.5`, `cyclic_message_timeout_thr_sec: 0.9` |
| [autoware_control_command_gate](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_control_command_gate/src/control_command_gate.cpp#L120-L136) | `inputs/stop/*` (`11`) ← `e2e_safety_supervisor`<br>`inputs/main/control` (`12`) ← `trajectory_follower`<br>`inputs/in_lane_stop/control` (`22`) ← `mrm_steering_hold`<br>*(控制 `R/V/5`，档位/灯光 `R/V/1`，须由 supervisor 补齐 `in_lane_stop/{gear,lights}`)* | `/control/command/{control_cmd,gear_cmd,turn_indicators_cmd,hazard_lights_cmd}` (`R/V/5`, `R/V/1`)<br>`~/source/status`, `~/filter/status` (`R/TL/1`) | `inputs: [11, 12, 22]`, `rate: 30.0`, `diag_timeout_warn_duration: 0.2`, `diag_timeout_error_duration: 0.5`, `builtin_emergency_acceleration: -2.4`，并修复上述 `nominal_filter` 上限；须先发有限值等过 [timeout_diagnostics.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_control_command_gate/src/common/timeout_diagnostics.cpp#L26-L39) `0.5s` 刷新后再调 `~/source/change` |
| [autoware_raw_vehicle_cmd_converter](file:///home/antigravity/JuntongPeng/autoware_universe/vehicle/autoware_raw_vehicle_cmd_converter/src/node.cpp#L45-L148) | `control_cmd` ← `/control/command/control_cmd`<br>`odometry` ← `/localization/kinematic_state`<br>`steering` ← `/vehicle/status/steering_status` | `/control/command/actuation_cmd` (`ActuationCommandStamped`, `R/V/1`) | 保留实车 `accel_map.csv`/`brake_map.csv` 与 `vgr`/`steer_map`；**`use_vehicle_adaptor: false`**（[vehicle_adaptor.cpp](file:///home/antigravity/JuntongPeng/autoware_universe/vehicle/autoware_raw_vehicle_cmd_converter/src/vehicle_adaptor/vehicle_adaptor.cpp#L21-L31) 为 stub） |
| [autoware_topic_relay_controller](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_topic_relay_controller/src/topic_relay_controller_node.cpp#L52-L78) | `/control/command/actuation_cmd` | `/vehicle/dbw/actuation_cmd` | 默认启动 `relay_on: false`（硬软件哑音门） |
| [autoware_autonomous_emergency_braking](file:///home/antigravity/JuntongPeng/autoware_universe/control/autoware_autonomous_emergency_braking/config/autonomous_emergency_braking.param.yaml#L4-L11) | `pointcloud` (obstacle), `velocity`, `imu`, `predicted_trajectory` | `/diagnostics` (`aeb_emergency_stop`) | **`check_autoware_state: false`**, **`use_pointcloud_data: true`**, **`use_imu_path: true`**, **`use_predicted_object_data: false`**, `aeb_hz: 20.0` |
| [autoware_mrm_steering_hold_stop_operator](file:///home/antigravity/JuntongPeng/autoware_universe/system/autoware_mrm_steering_hold_stop_operator/config/mrm_steering_hold_stop_operator.param.yaml#L3-L15) | `trigger` (`R/TL/1`), `steering_status`, `kinematic_state`, `acceleration` | `~/output/control` → `inputs/in_lane_stop/control` (`33.3Hz`, `R/V/1`) | `input_freshness_timeout: 0.5`, `moderate: -3.0/-5.0`, `emergency: -6.0/-20.0` |

*(QoS 缩写：`R`=RELIABLE, `V`=VOLATILE, `TL`=TRANSIENT_LOCAL, `/N`=depth。)*

---

## 7. 建议目录骨架与分阶段实施路线图

```text
e2e_middleware/                      # 独立子目录或仓库，依赖保留的 5 个 autoware_universe 包
├── e2e_proto/                       # ObservationFrame / LanFramePacket / model.yaml / gRPC / telemetry.bin
├── e2e_sensor_hub/                  # C++ 多模态软同步 + /dev/shm CUDA IPC + NVJPEG/LZ4 编码 + 缩略图流
├── e2e_runtime_bridge/              # C++ 本地/LAN 客户端 + 100ms 租约 + odom 变换 + Shadow ADE/FDE
├── e2e_safety_supervisor/           # C++ 100Hz 状态机 + 轨迹护栏 + AEB/Radar TTC + 档位/接管
├── e2e_recorder/                    # C++ MCAP 直写 + 30s 环形缓存事件切片落盘
├── e2e_agentd/                      # 运行于本机/LAN 推理机：mDNS + 遥测 + 4 运行时 SpinUp/WarmUp/Kill
├── e2e_orchestrator/                # C++20 uWebSockets + cgroup v2 DAG 编排器 + REST/WS
├── e2e_cockpit_ui/                  # React 18 + TS + Vite + WebGL2 BEV (静态构建内置)
└── e2e_bringup/                     # 极简启动配置、CycloneDDS 回环 XML、默认控制闸门参数覆写 YAML
```

| 里程碑 | 交付内容与验证门槛 |
|---|---|
| **M1：最小闭环与台架安全底座** | `e2e_safety_supervisor` + 精简 `e2e_bringup`（4+1 保留 Autoware 节点 + 修复 `nominal_filter` 截断）+ `local_odom` + Dummy/VAD 模型在 CARLA 与台架完成 `DISCONNECTED / STANDBY / ENGAGED` 三级隔离、`AEB` 急刹、人工接管瞬断验证 |
| **M2：多模态数据面 + 局域网 Spin-Up** | `e2e_sensor_hub`（shm/CUDA IPC + `LanFramePacket` NVJPEG/LZ4）+ `e2e-agentd` + `e2e_runtime_bridge`（`odom` 延迟补偿 + 100 ms 租约）完成外接推理机热拉起、WarmUp 校验与拔网线 `<350 ms` 入 `MRM_STOP` 压测 |
| **M3：60 FPS Web Cockpit + Shadow 闭环** | `e2e_orchestrator` + `e2e_cockpit_ui`（4 大模块全部联通）+ `e2e_recorder`（MCAP 3 档配置 + 30 s 环形缓存事件触发落盘），实车跑通 **Shadow Mode** 数据闭环后再开放封闭场地低速 `AUTO` |
