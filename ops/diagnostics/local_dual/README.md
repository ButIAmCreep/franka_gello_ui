# 双 FR3 + GELLO + 右 Franka Hand

本地部署脚本和配置只在 `fr3_sharpa` 分支使用。改动尚未提交或推送。

## 目前能否上机

脚本、右手 ROS action 桥接、采集契约和 LeRobot v2 转换配置已经接通。操作者已授权右 GELLO 沿用左侧的七关节方向、灵敏度和限幅，并确认电机 1–7 与关节编号对应、自然下垂姿态为初始姿态；当前生成配置已打开右臂软件许可门，首次运行仍应由操作者在现场监督并及时停止。

Franka Hand 本体的 ROS action 与状态已在右侧机器人上实测：两指反馈约 39.9 mm/指，以 0.01 m/s 做了 5 mm 合拢并回开，action 成功且读数回到约 79.8 mm。这个验证没有启动机械臂控制器。GELLO 电机 8 的开合端点和输入方向仍未验证，因此 Hand 输入门仍关闭，完整双臂遥操作启动器会继续拒绝启动，直到该项单独校准完成。

此外，Gemini 305 启动入口已补齐。Thor128 的 ARM64 基础镜像已带有 Orbbec 2.8.6 运行时以及 Gemini 305/435 启动文件；`build.sh --accept-orbbec-eula` 会检查并复用它。仓库内携带的 Orbbec 源码仅支持 x86_64，在 Thor128 上不会参与构建。相机流仍需在设备上验证。

## 首次准备

从仓库任意目录运行：

```bash
./ops/setup/prepare_local_dual.sh
```

此脚本校验左臂基线 SHA256，生成本机忽略文件 `gello-runtime.yaml`、`workcell-dual.yaml` 和 `data_collection/config/cameras.yaml`，并在缺失时复制一份禁用状态的 Franka Hand 配置。生成过程以只读左臂 GELLO 基线为准，不改左臂参数；已有相机配置中的曝光、延迟、日志级别等设置会保留，只更新三台相机的序列号、位置语义和型号。它还会生成权限为 `0600` 的本机遥测密钥，不会打印密钥内容。

本机设备表 `config/local_dual/devices.yaml`、右臂候选映射、Franka Hand 配置和密钥均被 Git 忽略。左臂基线副本位于 `config/local_dual/left-baseline/`，每次启动都会校验其 SHA256。

本机 `docker/.env` 已按 Thor128 的 14 个在线 CPU 配置：左控制器 8–9，右控制器 12–13，共用网卡 IRQ 预留 10–11，housekeeping 使用 0–7。两台 Franka 和头部网口相机当前都经 `enP2p1s0`，不能按两张独立网卡分 IRQ。CPU 集合可覆盖 0–13，但各用途需要分开。

第一次部署还需按 `docs/NEW_COMPUTER_SETUP.md` 构建项目 Docker image 和 ROS workspace。此 Thor128 checkout 的 ARM64 镜像、ROS workspace 和右 Franka Hand 包已在本机成功构建；Orbbec 2.8.6 运行时及 Gemini 305/435 启动文件也已在基础镜像中确认。`docker/.env` 已按 Thor128 核心分配创建；右臂许可门已打开，Franka Hand action/state 已通过小行程验证。当前仍缺 PREEMPT_RT 内核以及 GELLO 电机 8 的重复端点校准，因此完整遥操作尚不能启动。

Thor128 使用 ARM64 时，`ops/setup/build.sh` 会从本机现有的 `teleop-left:arm64` 镜像构建双臂运行层；这条路径不下载 amd64 libfranka 包。你已审阅并接受 Orbbec 许可，本次使用 `--accept-orbbec-eula` 后脚本检查并复用基础镜像中的 ARM64 驱动，跳过仓库内仅支持 x86_64 的源码。本机 `docker/.env` 已填入当前 CPU/FCI 分配；部署到其他主机时需按其实机拓扑重新计算，不能复制 x86 示例。它依赖 Thor128 上已安装的 `teleop-left:arm64` 基础镜像。

Franka 真机预检要求主机 `/sys/kernel/realtime` 内容为 `1`，并要求控制容器、后台任务与 FCI 网卡 IRQ 使用互不冲突的 CPU 集合。Thor128 的 NVIDIA PREEMPT_RT Developer Preview 包已安装，并已将 `/boot/extlinux/extlinux.conf` 默认项切到 `real-time`；当前运行的旧内核需重启后切换，重启前完整遥操作仍不能启动。NVIDIA 提醒 GPU 驱动的功能和性能不作保证。见 [NVIDIA Thor 实时内核说明](https://docs.nvidia.com/jetson/archives/r39.2/DeveloperGuide/SD/Kernel/RealTimeKernel.html) 和 [Franka 实时内核说明](https://frankarobotics.github.io/docs/doc/libfranka/docs/real_time_kernel.html)。

Thor RT 包安装后，运行 `sudo ./ops/setup/deploy_franka_rt_tuning.sh` 安装 Thor CPU/IRQ 亲和服务。它会备份并修改 `/boot/extlinux/extlinux.conf`，将默认项设为 `real-time`，隔离控制与 IRQ 核，并在启动时把共用网卡队列分配到 CPU 10–11。当前设备已完成这一步并待重启；以后若在尚未安装 RT 包的新主机上运行，脚本会拒绝修改系统。

## 上机前需要人工完成

1. 你已在现场确认右侧 GELLO 电机 1–7 分别对应机械轴 1–7；这项编号映射不再要求重复核对。右侧候选方向、灵敏度和限幅沿用左侧基线，左臂参数不作改动。

   右 GELLO 与左 GELLO 为镜像安装且自然下垂姿态相同。你要求先按左侧方向使用，当前候选配置已如此设置；控制器使能时会把当时 GELLO 输入和 Franka 实测关节位置作为相对锚点。右侧七关节许可门已按你的明确要求打开；首次运动仍须现场监督，若任一轴方向不符立即停止并回报。
2. 重复采集右 GELLO 电机 8 的自然全开、全闭读数，确认方向和重复性。当前保存的是单次端点样本，仍未授权 GELLO 控制 Hand。
3. 右 Franka Hand action、实测关节状态名称、最大开口和速度限制已核验，5 mm 低速开合及回开成功；你已确认末端负载配置包含 Hand 与腕相机支架。桥接只用位置 action，不做力控夹持。
4. 重新使用 GELLO 电机 8 控制 Hand 前，仍需重复采集自然全开、全闭端点并验证输入方向。Hand 的独立 action/telemetry 验证不等于 GELLO Hand 输入已校准。
5. 你已审阅并接受 `ros_ws/src/orbbec_camera/SDK/End User License Agreement.txt`。Thor128 复用基础镜像中的 ARM64 Orbbec runtime；之后启用相机时仍需验证实际相机流。

准备好配置以后，先做只读预检：

```bash
python3 ops/diagnostics/local_dual/preflight.py
python3 ops/diagnostics/local_dual/read_gello.py
```

`read_gello.py` 只读取 GELLO 位置，不做运动标定，也不改变已经授权的右臂配置。

## 启动遥操作和采集

推荐用一个入口同时启动采集器、相机和双臂遥操作 UI：

```bash
./ops/run/start_local_dual_collection.sh \
  --supervised \
  --data-root /绝对路径/robot_data
```

只在操作者位于工作站旁、急停可触及时运行。启动器先启动相机和采集器，再启动 Franka Hand 桥、双臂控制和 UI；未验证标定、Hand action/state 缺失、相机不支持、端口冲突或服务异常都会让启动失败。按 `Ctrl-C` 会依次停止遥操作、手桥接、机械臂控制器和采集器。

也可以分开启动：

```bash
./ops/run/start_local_dual_recording.sh --data-root /绝对路径/robot_data
./ops/run/start_local_dual_teleop.sh --supervised
```

采集 UI 显示 `READY` 后点“开始录制”或按 `L`；`Space` 添加中间完成标记；停止后等待数据校验，再选“优等 / 一般 / 报错 / 放弃”。这些选项是质量筛查结果。右侧 Franka Hand 通过 UI 的“Start Franka Hand”启停输入；夹爪动作还必须收到 Franka action 的接受和结束结果才会进入有效训练记录。UI 中旧的“双手打开”和右侧 Wuji Home 按钮在本机模式下隐藏。

录制保存在 `/绝对路径/robot_data/bags/local_dual/`，数据质量分类放在 `/绝对路径/robot_data/数据分类/`。视频流未达到采集契约、机器人状态缺失或 Hand action 未正常完成时，episode 会标为未通过，不能直接转换成训练集。

## 转换为 LeRobot

先在 UI 中完成停止、校验和质量筛查，然后运行：

```bash
./ops/run/convert_local_dual.sh \
  /绝对路径/robot_data/bags/local_dual/episode_XXXX \
  /绝对路径/robot_data/datasets/gelato_dual_v1 \
  --task "挖一个冰淇淋球" \
  --segments all
```

转换器使用 `data_collection/config/convert_local_dual_franka_hand.yaml`，把两臂命令和反馈、右 Franka Hand 动作和宽度、三路彩色图像以及头部深度写入 LeRobot v2.0。默认标签是一条 episode 一个任务文本；`Space` 只打时间标记，需选 `--segments milestones` 才会按标记切段，当前切出的片段仍使用同一个 `--task` 文本。

转换输出必须是新目录，不能覆盖源 rosbag，也不能写进源 rosbag 目录。

## 需要的构建和许可

右 Franka Hand ROS action 依赖本地构建产物 `install/franka-hand/`。构建脚本为：

```bash
./ops/setup/build_franka_hand_arm64.sh
```

该构建不启动夹爪节点。相机 ROS driver 由 `ops/setup/build.sh` 管理：Thor128 复用基础镜像内的 ARM64 runtime，支持 x86_64 的主机可在接受许可后构建仓库内驱动。运行相机时需要许可已审阅接受；采集启动器会传入 `ORBBEC_SDK_LICENSE_ACCEPTED=YES`。不要用未审核的 SDK 许可状态启动三台相机。

Gemini 305 已有启动入口；实际相机流仍需在设备上验证。普通 Gemini 435 LE 入口不会绕过本机相机型号配置。
