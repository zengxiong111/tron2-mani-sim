# TRON2-Mani-Sim

[English](README.md) · **简体中文**

[![适配的 TRON 2 固件](validation/badges/firmware.svg)](runtime/manifest.json)
[![MuJoCo 在 Ubuntu 上的测试状态](validation/badges/mujoco.svg)](validation/upstream.json)
[![Isaac Sim 在 Ubuntu 上的测试状态](validation/badges/isaac.svg)](validation/upstream.json)

[原厂夹爪](#复现原厂四连杆夹爪) · [动力学抓取](#原厂夹爪动力学抓取) · [Isaac 取件放桌](#isaac-sim-柜内取件放桌) · [工作原理](#仿真控制器的工作原理) · [快速复现](#快速复现) · [移动底盘版](#移动底盘版) · [Benchmark API](#benchmark-api) · [每周更新与实测](#每周更新与实测) · [实测结果](validation/README.md)

TRON2-Mani-Sim 让 Benchmark 通过同一套 Python 接口在 MuJoCo 和 Isaac Sim 中控制 TRON 2 双臂。控制器来自逐际动力 [TRON 2 固件版本记录](https://www.limxdynamics.com/zh/documents/920624900388032512) 中 2026-12-14 发布的 **主控软件 V2.8.7**。原版 ARM64 双臂运控插件运行在隔离的 QEMU 虚拟机中，仿真器在宿主机上运行。

**抓取与训练接入**　见 [P0、P1 实测与复现](validation/pickup.zh-CN.md)。准备好 DACH 模型和原厂镜像后，可用 `python -m examples.tron2_pickup --obstruct` 运行接触、停止确认、后撤和提起。加 `--rgbd` 可同时采集三路 RGB-D。[RTX 5080 实测](validation/isaac-robodojo.zh-CN.md)提供 Isaac Lab 双臂测试、RoboDojo 官方剪刀场景的脚本抓取和复现命令。

**跨仓库使用**　本仓库负责控制器与仿真适配。[TRON2 RoboDojo](https://github.com/zengxiong111/tron2-robodojo/blob/tron2/TRON2.zh-CN.md)负责场景、夹爪和任务判分。[TRON2 Fast-RUA](https://github.com/zengxiong111/tron2-fast-rua/blob/main/TRON2.zh-CN.md)通过原生环境接口提交动作并记录奖励。Mani-Sim 与 Fast-RUA 使用 `main` 分支，RoboDojo 使用 `tron2` 分支。

[固定相机与 SAM3 记录](https://github.com/zengxiong111/tron2-robodojo/blob/tron2/VISION.zh-CN.md)提供 RGB-D 原始帧和深度检查。[模型与延迟实测](https://github.com/zengxiong111/tron2-fast-rua/blob/main/VISION.zh-CN.md)展示 Fast-RUA-4B-SFT 如何在预对准的布局中选择闭爪或保持开爪，包含两种指令的原始输出和官方判分。

[两轮抓取实测](https://github.com/zengxiong111/tron2-fast-rua/blob/main/TURNS.zh-CN.md)结合深度和指间几何判断是否闭爪，再用新画面与夹指行程决定是否抬升。另在 [Isaac Lab 共享世界](validation/isaac-lab-shared.zh-CN.md)中验证了指定机器人单独复位、其他环境持续步进和延迟故障恢复。

## Isaac Sim 柜内取件放桌

### Fast-RUA 单句指令实验

装上两套 LimX D405 机身和支架后，[500 克工件复测](validation/artifacts/dam-isaac/single-task-d405.json)的**最大抬升为 0 毫米**。15 组曝光中，双腕均未被相机外壳遮挡。[模型的 14 次决策](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/single-task-d405.json)中有 12 次设置夹爪开度，两次像素选点分别落在柜内导轨和背板上，均被运动检查拦截。模型没有发出底盘指令。

[此前三轮实验](validation/artifacts/dam-isaac/single-task.json)沿用此前的开门柜、500 克工件、桌位与相机标定。**三轮均未夹住工件**，模型没有发出底盘指令，三次最高抬升均为 0 毫米。可对照[单句任务与输入设置](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/single-task.md#中文)和[模型原始回复](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/single-task-run.json)。

[物理评测](validation/isaac-full.zh-CN.md#如何判分)分别记录左右手两指与工件的连续接触时间，任一只手都可以完成取件。桥接程序不把特定工件的接触信息、位姿或评分交给策略。

### 之前有几何引导的搬放实验

在 Isaac Sim 5.1 中，移动双臂 TRON2 用左夹爪从已开门的柜子中取出 **500 克金属工件**，放到生成场景时随机摆放的侧桌。Mani-Sim 运行原厂 V2.8.7 双臂控制器，闭环控制轮组、升降柱和夹指。PhysX 每 1 毫秒推进一次整机和自由工件的运动。

1. 按[实时 RGB-D 指南](validation/isaac-native.zh-CN.md)导出场景并启动物理和 RTX 相机进程。复现实测需指定真机标定包，省略 `--seed` 可重新采样桌位。
2. 在 [Fast-RUA 仓库](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/native-cabinet.md#中文)启动 `native_cabinet`。头部和双腕相机在同一物理步曝光，策略读不到仿真中的工件位姿、桌子坐标和评分。
3. 按[放置判据](validation/isaac-full.zh-CN.md)核对 `trace.jsonl` 的 `score.success`。工件须夹持出柜、脱离双指，并在桌内稳定至少 0.5 秒。

[第四轮实测记录](validation/artifacts/dam-isaac/native-cabinet.json)显示工件最高升起 **36.2 毫米**，落稳后距最近桌边 **66.3 毫米**，结束时已连续稳定 **1.108 秒**。前三轮调试未完成任务。四轮沿用同一随机布局，头部固定，夹指用滑动关节近似。每 40 毫秒采样的左腕光心到柜门构件最小距离为 101.8 毫米，这项检查未覆盖相机外壳或采样间隙。

## 复现原厂四连杆夹爪

[原厂模型](tron2_sim/oem_gripper.py)沿用 [Fast-RUA-TRON2 67b8b5f](https://github.com/bcTiann/Fast-RUA-TRON2/tree/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0) 的碰撞预演几何。加载时检查清单、`robot_grasper.xml` 和全部 40 个 STL 的 SHA-256。网格单独准备。已有完整的 `runtime/build/oem/DACH_TRON2A` 目录时，可跳过下面的仓库克隆、下载与环境变量设置。

请先激活 Python 环境，进入本仓库根目录。如果尚无真机部署仓库，可用下面两条命令在同级目录准备对应版本。

```bash
git clone https://github.com/bcTiann/Fast-RUA-TRON2.git ../Fast-RUA-TRON2
git -C ../Fast-RUA-TRON2 checkout 67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0
```

运行以下命令测量五档开度并执行测试。若要预演双臂动作，接着看 [Fast-RUA 原厂夹爪预演](https://github.com/zengxiong111/tron2-fast-rua/blob/main/README.zh-CN.md#原厂夹爪预演)。

```bash
python -m pip install -e '.[mujoco]'
export REAL="$PWD/../Fast-RUA-TRON2"
python "$REAL/harness/scripts/tron2/fetch_mujoco_assets.py"
export TRON2_OEM_ROOT="$REAL/harness/src/rua_harness/assets/tron2/DACH_TRON2A"
python -m examples.oem_gripper --offset-mm 30
python -m unittest discover -s tests -p 'test_oem_gripper.py' -v
```

[示例](examples/oem_gripper.py)输出双臂在五档开度下的指尖、抓取点和刚性网格间隙。六章提示词使用 30 mm，旧版 v1 用 `--offset-mm 42`。从闭合到全开，刚性间隙约为 7.79 到 78.04 mm，不能直接作为编码器读数或夹持判断。

此入口按关节位置复现联动，不启动虚拟机，不模拟软指或夹持力。可用 `load_oem_model(cameras=True, tabletop=True)` 添加三路相机与固定色块。原有抓取任务继续使用平行滑块夹具。

### 头部与双腕相机

[LimX 原厂夹爪 URDF](https://github.com/limxdynamics/tron2-robot-description/tree/0b68a827353edadec31fcbc06a6c731310654a45/tron2a/DACH_TRON2A) 用 `wrist_roll_L_Link_cam.STL` 和 `wrist_roll_R_Link_cam.STL` 表示含 D405 的手腕。[加载器](tron2_sim/oem_wrist.py)校验文件后只取出机身和支架。支架保留原厂腕系位置，机身按各自实测光学外参安装，颜色和镜片作示意。两腕图像保留原始朝向。机身和支架沿用[部署端碰撞盒](https://github.com/bcTiann/Fast-RUA-TRON2/blob/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0/harness/src/rua_harness/real/tron2/self_collision.py#L121-L145)，尺寸分别为 42 × 42 × 23 毫米和 104.5 × 45 × 14.1 毫米，原厂腕部质量保持不变。

将 `TRON2_DACH_MESHES` 指向原厂 `tron2a/DACH_TRON2A/meshes`，或使用同一份仓库中的 `DAM_XML`。自动查找时两份相机网格都缺失，外观会退回碰撞盒。只找到一侧、校验失败或显式指定的目录无效时会停止构建。

三路 RGB-D 使用[真机标定包格式](https://github.com/bcTiann/Fast-RUA-TRON2/blob/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0/harness/src/rua_harness/real/tron2/calibration.py)。将 `TRON2_CAMERA_BUNDLE` 指向 `calibration_bundle.json`，并保留同目录的原始内外参 JSON。标定文件不随仓库分发。自动查找顺序为显式配置、下方默认路径、`~/.local/share/tron2/active/sp_vision/data/final_calibration_20261209/calibration_bundle.json`。找不到自动路径时使用名义参数。显式指定无效文件会报错。设置 `TRON2_CAMERA_BUNDLE=nominal` 可使用标称 15° 安装角和近似光学参数。

`head`、`left_wrist`、`right_wrist` 对应头部俯仰连杆和两侧腕部滚转连杆。按曝光时的关节反馈及标定补偿计算光学位姿。图像采用去畸变后的彩色相机内参，深度沿相机 Z 轴，单位为米。OpenCV 光学坐标为右、下、前。DAM 仿真沿用 DACH 上半身安装关系，移动时用当前 `base_Link` 变换。此配置不代表另一台机器已做实测标定。

```bash
export TRON2_CAMERA_BUNDLE="$HOME/tron2_camera_calibration/sp_vision/data/final_calibration_20261209/calibration_bundle.json"
python -c 'from tron2_sim.oem_gripper import load_oem_model; from tron2_sim.oem_camera import camera_profile; print(camera_profile(load_oem_model(cameras=True)))'
```

## 原厂夹爪动力学抓取

[动力学场景](tron2_sim/oem_dynamics.py)固定底座和头部，保留四连杆约束，红色方块具有自由关节。[OEMRuntime](tron2_sim/oem_runtime.py) 在 QEMU 中运行原厂 V2.8.7 Arm 插件。物理线程按 1 ms 仿真步施加双臂力矩和夹爪驱动力矩，在感知过程中持续交换反馈。原厂固件控制手臂，夹爪速度、力矩上限和接触参数由仿真器设定。

准备上文网格，并按[快速复现](#快速复现)执行到 `runtime/prepare.py`。虚拟机池自行启动客体。Apple Silicon 上请先执行 `export USE_HVF=1`。

```bash
TRON2_RUN_OEM_VM=1 python -m unittest discover -s tests -p 'test_oem*.py' -v
```

视觉抓取、开爪对照与搬运放置见 [Fast-RUA Harness 说明](https://github.com/zengxiong111/tron2-fast-rua/blob/main/README.zh-CN.md#原厂控制器闭环抓取)。`OEMRuntime.snapshot()` 中的目标位姿和专用接触力仅供评测使用，不传入模型。已有的平行夹爪实验保持独立。

## 与真机对照观测

[只读转换](tron2_sim/deployment.py)采用 [Fast-RUA-TRON2 67b8b5f](https://github.com/bcTiann/Fast-RUA-TRON2/tree/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0) 的约定。下面的输入应来自同一采样时刻。基座位置用米，四元数顺序为 WXYZ。

```python
from tron2_sim.deployment import parallel_grip, pose_matrix, sdk_grasp_point

T_world_base = pose_matrix([*base_xyz, *base_wxyz])
head = observation.camera_in_base("head", T_world_base)
point_base_m = head.to_world((u, v))
grasp_base_m = sdk_grasp_point(left_ee_pose, offset_mm=30)
feedback = parallel_grip(sliders_m, requested_opening=0)
```

- [相机](tron2_sim/observation.py)按 `head / left_wrist / right_wrist` 读取 `d455_depth / d405_left / d405_right`。返回帧的 `to_world` 和 `to_pixel` 使用 `base_Link`。单个外置相机可用 `frame.in_base(T_world_base)`，保留相机身份。原图与内参共享，腕部安装仍是示意值。
- `left_ee_pose` 是控制器在基座系下的左臂 SDK TCP 七元组。抓取点沿其局部 −Z 偏移，六章提示词为 30 mm，默认 v1 为 42 mm。不能把偏移再加到仿真 `grip_tcp` 上。平行夹爪沿局部 X 轴闭合，真机夹爪沿局部 Y 轴闭合，迁移轨迹前需重新规划。
- `parallel_grip` 只读取 80 mm 夹具的两指行程和最后一次显式开度请求。0 表示闭合，1 表示全开。请求全开时 `holding=False`，其余情况为 `None`。它不改变驱动、触觉估计或任务得分，也不模拟真机的速度和力度档位。

## 支持范围

| 组件 | 支持内容 |
| --- | --- |
| 控制器 | 原厂 V2.8.7 ARM64 双臂插件 |
| 仿真器 | MuJoCo 与使用 CPU PhysX 的 Isaac Sim，见[实测版本](validation/upstream.json) |
| 关节顺序 | 左臂 7 轴、右臂 7 轴、头部俯仰、头部偏航 |
| 指令 | MoveJ、MoveP、MoveL（含多路点过渡）、ServoJ、ServoP |
| 臂组 | 0 为左臂，1 为右臂，2 为双臂 |
| 状态 | 关节位置、速度、加速度和力矩，以及控制器正运动学计算的末端位姿 |
| 测试 | Move 与 Servo 联机测试、8 N·m 肘部扰动、多目标连续执行 |

本软件仅用于隔离仿真。虚拟机不挂载宿主磁盘，不连接机器人设备或桥接网络。两个转发端口都绑定到宿主机回环地址。请通过仓库提供的启动脚本运行虚拟机。

## 仿真控制器的工作原理

以“左臂末端沿基座 X 轴前进 2 cm”为例。Benchmark 读取当前末端位姿，将左臂的 `x` 加上 `0.02`，再调用 `move_l`。**官方 Arm 插件负责规划轨迹并生成关节指令，适配层逐步计算电机力矩，物理引擎决定机械臂实际怎么动。** 新的关节状态传回插件，下一轮控制就在这个实测状态上继续。

```mermaid
flowchart TB
    B["Benchmark 策略"] <-->|"目标与观测"| C["ControllerClient"]
    P["MuJoCo 或 Isaac Sim"] <-->|"状态与力矩"| L["MotorBridge 与仿真循环"]
    C <-->|"TCP 28479 · JSON"| S
    L <-->|"TCP 28477 · 二进制帧"| G
    subgraph VM["隔离的 ARM64 QEMU 虚拟机"]
        S["运控服务"] <-->|"Move、Servo 与末端位姿"| A["V2.8.7 Arm 插件"]
        G["电机网关"] <-->|"关节状态与电机指令"| A
    end
```

### 从启动到下发目标

1. **准备控制器和模型。** [prepare.py](runtime/prepare.py) 校验固件包及选用文件的哈希，将 ARM64 控制器和依赖打包成临时虚拟机的启动镜像，同时为宿主机提取 DACH_TRON2A 模型。[启动脚本](runtime/run_vm.sh) 只在宿主机回环地址转发两个端口。虚拟机内的 [MROS 配置](runtime/mini.yaml) 只加载双臂插件。
2. **先让仿真器发送状态。** 终端显示 `Ready. Start the simulation client` 时，网关已开始监听。仿真器连接 28477，反复发送初始姿态，收到第一条电机指令后才开始推进物理时间。[启动流程](runtime/trial.sh) 在网关收到至少 30 帧且 MROS 通信建立后激活插件，收到超过 15 条电机指令后，`ControllerClient.wait_ready()` 才能成功返回。使用 Servo 时再用 `wait_ready(servo=True)` 检查发布通道。
3. **通过独立端口提交动作。** [运控服务](runtime/control_server.py) 在 28479 接收按行分隔的 JSON，检查目标组、数据维度和单位四元数，并按官方 URDF 限位检查关节目标。规划和等待期间必须保持 28477 上的状态交换。可单独运行 `python -m tron2_sim --backend mujoco --serve`，或像[实测程序](examples/motion_suite.py)一样在后台线程提交请求，主线程持续调用 `SimulationLoop.tick()`。

| Benchmark 的动作 | 虚拟机内的处理 | 返回成功的含义 |
| --- | --- | --- |
| MoveJ 指定关节角，MoveP 指定末端目标，MoveL 指定直线路径和可选过渡点 | 调用 `/arm/move/cmd` 服务，由插件规划并执行轨迹 | 控制器已接受请求，仍需检查是否到位 |
| ServoJ 连续给出关节角，ServoP 连续给出末端位姿 | 经 `/arm/servo/cmd` 发布目标，由插件处理跟踪和指令优先级 | 网关已发布这一帧，跟踪效果要从反馈判断 |

Move 优先于 Servo。切换到流式控制前，先等上一段 Move 完成。关节目标为单臂 7 轴或双臂 14 轴，头部两轴保留在电机协议中。笛卡尔目标采用 `base_Link` 坐标系，位置单位为米，顺序为 `[x, y, z, qw, qx, qy, qz]`。目标组 0、1、2 分别表示左臂、右臂、双臂，双臂数据按先左后右拼接。

### 一轮电机闭环

1. [MotorBridge](tron2_sim/client.py) 按 [NAMES](tron2_sim/protocol.py) 排列左臂 7 轴、右臂 7 轴、头部 pitch 和 yaw。每个 `STS1` 帧包含 16 轴的位置、速度、加速度和力矩，单位依次为 rad、rad/s、rad/s²、N·m。
2. [电机网关](runtime/gateway.py) 把反馈发布到 `/hil287/state`，随即用 `CMD2` 返回最近收到的 `/hil287/cmd` 指令和双臂末端位置。插件异步运行，连续两次交换可能拿到相同指令。每条指令给出目标角度 `q_ref`、目标角速度 `dq_ref`、前馈力矩 `tau_ff` 和增益 `kp`、`kd`。
3. [SimulationLoop](tron2_sim/runner.py) 在两次交换之间保留这组参数。每个 1 ms 物理步都用当前角度 `q` 和角速度 `dq` 重新计算各轴力矩，并按模型的电机上下限裁剪。

```text
tau = clip(tau_ff + kp * (q_ref - q) + kd * (dq_ref - dq), tau_min, tau_max)
```

当外力推偏肘关节时，即使目标不变，位置误差和速度误差也会改变下一步的力矩。物理引擎积分后，新的状态又回到第 1 步。自定义场景应按关节名映射并施加这份力矩，避免再叠加一套位置驱动。

| 物理后端 | 力矩施加和反馈 |
| --- | --- |
| [MuJoCo](tron2_sim/backends/mujoco.py) | 加载原始 MJCF，将力矩写入 `ctrl`，调用 `mj_step`，读取 `qacc` 和 `qfrc_actuator`。外部扰动单独写入 `qfrc_applied`。 |
| [Isaac Sim](tron2_sim/backends/isaac.py) | 导入 MJCF 衍生模型，DACH 固定基座，DAM 保留浮动基座并添加地面。去掉目标标记，关闭自碰撞，驱动增益清零。用 `set_joint_efforts` 施加电机力矩与外部扰动之和，由 CPU PhysX 积分。加速度取速度差分，反馈力矩取上一步电机指令，不含外部扰动。 |

### Benchmark 如何判断到位

`get_joint_state()` 读取网关缓存的最新仿真关节状态。`get_ee_pose()` 读取插件根据反馈做正运动学计算后发布到 `/arm/ee_pose_state` 的双臂位姿，返回形状为 `(2, 7)`。两份观测异步更新。对于上面的 2 cm 直线动作，可以在每次收到新位姿时计算终点距离、姿态误差和到目标直线的垂距，再按任务容差和稳定时间判定成功。[实测程序](examples/motion_suite.py) 要求位置误差连续 0.4 秒仿真时间小于 12 mm，并检查最终姿态、关节实际运动和直线偏差。

**区分物理步长、指令频率和实际耗时。** 插件和宿主机的状态交换循环均以 300 Hz 为目标。每次交换最多补算 12 个物理步，负载高时仿真时间可能落后于实际时间。v0.2.0 扰动实验中，宿主机观测到的新电机指令频率分别为 MuJoCo 98.82 Hz、Isaac Sim 37.59 Hz。单独进行的 Servo 测试以约 40 Hz 发布目标。

收到首条电机指令后，如果电机通信往返耗时超过 250 ms，或超过 250 ms 未收到新的电机指令，桥接层会报错。手动启动的虚拟机默认在电机连接断开后退出。[虚拟机池](#仿真时间插值与虚拟机池)可以跨轮次复用客体，每个并行环境仍有独立的虚拟机和端口。

### 用扰动实验验证闭环

[扰动实验](tron2_sim/validation.py) 在仿真时间 0.25 至 0.55 秒只给左肘施加 +8 N·m，保持关节参考角不变。控制器报告的左臂末端偏移峰值在 [MuJoCo](validation/artifacts/v02-mujoco-probe/metrics.json) 为 8.17 mm，在 [Isaac Sim](validation/artifacts/v02-isaac-probe/metrics.json) 为 11.15 mm。撤去外力后，0.80 至 0.97 秒内的偏移中位数分别降至 0.79 和 0.65 mm。可以在[实测记录](validation/README.md)中对照目标角度、实际关节轨迹和末端反馈。

## 快速复现

以下步骤适用于 x86-64 Ubuntu 24.04。请使用获授权的官方固件包。

```bash
sudo apt-get update
sudo apt-get install -y qemu-system-arm cpio curl dpkg python3-venv
git clone https://github.com/zengxiong111/tron2-mani-sim.git
cd tron2-mani-sim
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[mujoco]'
curl -fL --retry 3 -o robot-tron2-r-2.8.7.20261208101919.tar.gz \
  https://oss.limxdynamics.com/uploads/download/2026/12/14/robot-tron2-r-2.8.7.20261208101919.tar.gz
python runtime/prepare.py --firmware robot-tron2-r-2.8.7.20261208101919.tar.gz
```

固件包 SHA-256 为 `79da6d7ef144803e5cb2b62dc765e3eb10d970356d6f719b0ecf357c017f4ae4`。准备脚本会提取 33 个控制器文件和 28 个模型文件，校验 29 个 Debian ARM64 软件包并构建虚拟机。也可以用 `--install` 指定待校验的安装目录，用 `--debs-cache` 指定离线软件包缓存。

在第一个终端启动虚拟机。

```bash
bash runtime/run_vm.sh
```

看到 `Ready. Start the simulation client` 后，在另一个终端运行：

```bash
source .venv/bin/activate
python -m tron2_sim --backend mujoco --probe --out results/mujoco-probe
```

Isaac Sim 5.1 使用其 Python 环境。启动新的客体后执行：

```bash
ISAAC_PYTHON=/path/to/isaac/python
"$ISAAC_PYTHON" -m pip install -e . --no-deps
"$ISAAC_PYTHON" -m tron2_sim --backend isaac --probe --out results/isaac-probe
```

每次独立运行都要重启虚拟机。输出包括 `trace.csv` 和 `metrics.json`，虚拟机日志保存在 `runtime/results/session-*/arm.log`。省略 `--probe` 时只验证 MoveJ。若需持续运行内置仿真并接收外部请求，使用 `--serve`。

带扰动测试的通过标准为 `metrics.json` 中的 `pass_functional` 和 `perturbation_test.passed` 均为 `true`，同时虚拟机日志包含 `LAB-END status=0`。接入自己的场景请参见[自定义物理循环](#自定义物理循环)和[多目标示例](examples/sequence.py)。

从 v0.1.0 升级时，Python 发行包名已改为 `tron2-mani-sim`，导入名仍为 `tron2_sim`。请使用新的虚拟环境或卸载旧发行包，并将原 `runtime/build` 移到其他目录后重新运行固件构建，以获得新的运动网关。

在每次启动新的虚拟机后，可以选择一个后端运行[五种运控接口实测程序](examples/motion_suite.py)。

```bash
python -m examples.motion_suite --backend mujoco --out results/mujoco-motion.json
# 重启独立 QEMU 客体后：
"$ISAAC_PYTHON" -m examples.motion_suite --backend isaac --out results/isaac-motion.json
```

如果控制器和仿真器部署在两台物理机，请按照[双机模式](#双机模式)转发电机端口和运控服务端口。

固定底座 DACH_TRON2A 在 Ubuntu 上实测了双臂 MoveJ、MoveP、MoveL、ServoJ、ServoP 和闭环扰动响应。Isaac 使用 CPU PhysX，完整物理模型一致性和其他控制器子系统仍需进一步验证。运行日志、官方固件和虚拟机镜像保存在本机，适配层源码采用 Apache-2.0。

## Benchmark API

控制器虚拟机在另一终端或计算机上运行时，可将客户端装到已有的基准测试环境。以下示例安装 v0.2.0 客户端。要使用本文的原厂夹爪预演，请从 `main` 分支按上文步骤安装。

```bash
python -m pip install "tron2-mani-sim @ git+https://github.com/zengxiong111/tron2-mani-sim.git@v0.2.0"
```

虚拟机构建与启动脚本在仓库中。先启动虚拟机和带 `--serve` 的仿真进程，再从评测端发送目标。

```python
from tron2_sim import ControllerClient

controller = ControllerClient()
controller.wait_ready(timeout=30)
goal = [0.0] * 14
goal[3], goal[10] = -0.22, -0.19
response = controller.move_j(goal, duration=2.0)
print(response)  # 控制器是否受理请求
```

Move 返回控制器的服务响应。执行期间要保持电机通信，并根据[实测反馈](#benchmark-如何判断到位)判断到位。虚拟机先按原厂 URDF 限位检查关节目标，控制器再施加自身约束。

### 运动接口

| Python 方法 | 参数和用途 |
| --- | --- |
| `move_j(positions, duration, target_group=2)` | 7 或 14 个关节角，单位为弧度 |
| `move_p(poses, duration, target_group=2)` | 笛卡尔终点规划 |
| `move_l(poses, duration, target_group=2)` | 笛卡尔直线路径规划 |
| `move_l_waypoints(waypoints)` | 多个笛卡尔路点及各自的时间参数和过渡半径 |
| `servo_j(positions, target_group=2)` | 连续发送关节空间伺服目标 |
| `servo_p(poses, target_group=2)` | 连续发送笛卡尔空间伺服目标 |
| `get_joint_state()` | 最近一帧 16 路仿真反馈 |
| `get_ee_pose()` | 控制器按实测关节角计算的双臂末端位姿，形状为 `(2, 7)` |

笛卡尔位姿采用 `base_Link` 坐标系，格式为 `[x,y,z,qw,qx,qy,qz]`，位置单位为米，四元数的标量在前。双臂目标按先左后右的顺序展平。单臂传 7 个值，并指定对应臂组。详见 [V2.8.7 SDK 指南](https://www.limxdynamics.com/en/documents/856848486581276672)。

```python
# 从可达且稳定的姿态开始，规划期间保持电机通信。
poses = controller.get_ee_pose()
left = poses[0].copy()
left[0] += 0.02
controller.move_l(left, duration=1.0, target_group=0)
```

多路点 MoveL 使用 `tron2_sim.motion.cartesian_waypoint`。在 `execution_duration`、`execution_speed` 和 `execution_acc` 中选择一个正值，并设置 `blending_radius`。单路点也可用 `move_l(left, target_group=0, speed=0.04)` 或 `move_l(left, target_group=0, acceleration=0.2)`。完整示例见[运动测试](examples/motion_suite.py)。

## 仿真时间插值与虚拟机池

完成上面的模型和镜像准备后，在仓库根目录直接运行以下 Python 代码。池会自动启动 QEMU 并分配回环端口。Apple 芯片可提前设置 `export USE_HVF=1`，ARM64 Linux 可设置 `export USE_KVM=1`。已有旧镜像的用户应先将 `runtime/build/guest` 移到备份目录，再用原固件执行 `python runtime/prepare.py --part arm --firmware <固件包>`。宿主机模型可以保留。

```python
from tron2_sim import VMPool
from tron2_sim.backends import create_plant

plant = create_plant("mujoco", model="dach")
try:
    with VMPool(size=1) as pool, pool.acquire(plant) as env:
        for i in range(3):
            state = env.reset() if i else plant.state()
            start = state.positions[:14].copy()
            goal = start.copy()
            goal[3] -= 0.08
            stats = env.run_servo("servo_j", start, goal, duration=2.0, hold=0.5)
            print(stats, plant.state().positions[3])
finally:
    plant.close()
```

- **动作时间**　`env.run_servo` 在物理线程中持续步进，用已完成的仿真时间计算轨迹进度和保持时长。后台线程按实际时间以约 40 Hz 发布目标，仿真变慢时执行耗时会增加。ServoJ 做关节线性插值，ServoP 做位置线性插值和四元数最短弧球面插值。双臂位姿需展平为 14 个数。可传 `clock="wall"` 或使用 `examples.motion_suite --servo-clock wall` 做对照。已有独立电机连接的程序可直接使用 `loop.run_servo(controller, ...)`。MoveJ、MoveP、MoveL 的内部计时仍由官方插件负责。应按实际反馈判定到位。
- **重置边界**　首次获取自动重置。`env.reset()` 断开旧连接，重新启动客体内的 MROS agent、官方控制器和网关，同时恢复物理状态及 DAM 底盘控制器。激活阶段保持初始姿态，不推进仿真。收到新指令、末端反馈和 Servo 就绪信号并校验初始参考关节角后，返回第 0 步的 `JointState`。每轮重新取 `env.loop` 和 `env.controller`，旧会话的请求会被拒绝。单独调用 `plant.reset()` 只重置宿主机。
- **并行运行**　每个工作线程持有独立的 MuJoCo plant，使用 `with pool.acquire(plant, timeout=60) as env` 独占一个客体。池满后排队。提前结束一轮时可直接退出该上下文。所有任务退出后再关闭池。运行期间需持续调用 `env.loop.tick()`，耗时的 Move 请求放到后台线程。池的空闲客体不需要发送反馈。启动器的 `HIL_VM_TIMEOUT` 限制整台客体的寿命，默认 1800 秒，长任务请相应设置。Isaac Sim 应在自己的仿真线程管理 World。[Ubuntu 短测](validation/parallel_ubuntu.md#recorded-runs)采用每个 worker 独立的 Kit 进程和虚拟机。

运行 `python -m examples.pool_benchmark` 可以复测 [时序和吞吐量](validation/README.md#simulation-time-servo-and-vm-pool)，逐帧轨迹和指标写入 `results/pool-benchmark/`。`VMPool(reuse=False)` 会为每轮独立启动和关闭虚拟机，便于对照。

## Agent 控制与外部场景

在内置场景中用 `pool.acquire()` 自动复位。首帧静止激活，不推进物理。独立模式下也可用
`env.execute_trajectory(trajectory)` 由当前线程推进仿真并返回结果。

```python
import numpy as np
from tron2_sim import JointTrajectory, ResetSpec, VMPool
from tron2_sim.backends import create_plant

plant = create_plant("mujoco")
try:
    q = np.zeros(14)
    q[[3, 10]] = [-0.15, -0.18]
    with VMPool() as pool, pool.acquire(plant, initial=ResetSpec(q, seed=42)) as env:
        rt = env.runtime
        frame = rt.snapshot()
        path = np.tile(frame.q[:14], (3, 1))
        path[:, [3, 10]] -= [[0, 0], [.02, .01], [.08, .06]]
        handle = rt.submit_trajectory(JointTrajectory(path, [0, .35, 1.5]), observed=frame)
        while not handle.done():
            env.loop.tick()
        print(handle.result().to_dict(), rt.health().to_dict())
finally:
    plant.close()
```

- **模型等待期间**由激活会话的物理线程继续调用 `tick()` 或外部步进回调。Agent 线程可以等待
  `handle.result(timeout=...)`，超时只结束调用者的等待。使用 `CompletionPolicy` 设置动作执行预算。
  `hold()` 要求当前空闲，重力、接触和仿真时间继续生效。请求 `pause_physics=True` 会抛出
  `UnsupportedClockMode`。推理失败可调用 `inference_failed(exc)` 暂停接收新动作，确认后调用 `resume()`。
- **会话和观测**使用 `ResetSpec` 指定左 7、右 7 关节初值和可选头部两轴。仅支持零初速，场景随机化由宿主使用
  同一 seed 完成。非法配置在断开旧会话之前拒绝。调用 `env.reset(initial=...)` 后重新获取 runtime、loop 和
  controller。未完成的旧句柄返回 `reset`。提交时传入推理所用的 `observed` 快照，跨回合或超龄时返回
  `STALE_OBSERVATION`。在 acquire 或 attach 设置 `max_observation_age_s` 后必须传入快照。
- **动作执行**使用 `submit_move_j`、`submit_move_p`、`submit_move_l` 或 `submit_trajectory`。双臂共用一个动作槽位，忙时拒绝
  新请求并报告 `BUSY`。同一会话请只用一个命令来源。ServoJ 默认用仿真时间分段线性插值，指定节点速度可用三次
  Hermite。时间戳从 0 开始严格递增，起点误差不得超过 0.02 rad。预检查覆盖段内极值和可用的速度限制。
  通过 `path_validator` 接入腕部联合限位与碰撞检查，设置 `require_path_validator=True` 强制要求该检查。
  调用 `cancel(handle.action_id)` 后要等到 `cancelled` 再从实测位置重规划，原厂 Move 取消返回 `UNSUPPORTED`。
- **到位与故障**按新测量判定。默认要求持续稳定 0.4 秒仿真时间，受控轴速度低于 0.03 rad/s，关节误差低于
  0.03 rad，MoveJ 参考角误差低于 0.002 rad。笛卡尔动作逐臂检查位置 12 mm 和姿态 0.10 rad。
  `get_joint_sample()` 与 `get_ee_sample()` 各自保留计数和宿主接收时刻。宿主确认接触受阻后可用
  `report_blocked(action_id, reason)` 报告。原厂 Move 受阻或超时仍需重置。ServoJ 确认停止后进入
  `retreat_required`，要求获取停止后的新观测，以 `retreat_from=原动作ID` 和有效 `path_validator` 提交同组后撤轨迹。
  后撤到位才可再次规划。无法确认停止时进入 `reset_required`。断流等 `controller_fault` 需释放租约再获取新实例。
  到位结果与 Benchmark 任务成败分别记录。

### 把控制器接入宿主已有的世界

```python
from tron2_sim import MuJoCoAdapter, VMPool

adapter = MuJoCoAdapter(model, data)
with VMPool() as pool, pool.attach(adapter) as session:
    session.begin_episode()              # 从当前静止姿态激活
    while not host.done():
        session.before_step(sim_time_s=data.time)
        host.step_once()                 # 宿主只推进一次 1 ms 物理步
        frame = session.after_step(sim_time_s=data.time)
    session.end_episode()
```

运行 `python -m examples.embedded_mujoco --fixed-head` 或
`"$ISAAC_PYTHON" -m examples.embedded_isaac --fixed-head` 验证固定头部的 DACH。省略选项时保留两路真实头关节，
Arm 插件没有头部姿态保持功能。

宿主负责节拍、夹爪、任务对象、世界复位和关闭。关节通过 `name_map={协议名: 场景名}` 映射，16 路协议末两项是头部。
缺少两个头关节的模型需显式传入 `fixed_head=(pitch, yaw)`。MuJoCo 要求单位增益的直接力矩执行器。
Isaac 使用 `IsaacAdapter(articulation, dt=.001, limits=力矩范围, joint_limits=位置范围)`，要求米制场景、NumPy
接口和受控关节零隐式增益。宿主先写入夹爪指令。Kit 5.1 部分写入力矩会清空其他轴，适配器读取并保留该实例的其他轴指令。
本示例在每个 World 中接入一个固定式 DACH 实例。多实例联机运行与独立复位见 [Isaac Lab 共享世界实测](validation/isaac-lab-shared.zh-CN.md)。

完整示例见 [MuJoCo 外部场景](examples/embedded_mujoco.py)、[Isaac 外部场景](examples/embedded_isaac.py)、
[推理等待](examples/agent_wait.py)、[轨迹和取消](examples/trajectory_servo_j.py)、[交替复位](examples/reset_benchmark.py)
及 [Ubuntu 并行实测](validation/parallel_ubuntu.md)。

将模型推理放在独立线程。每次重新观察后再提交动作，把 `controller_fault` 从训练奖励统计中单独剔除。
用 `MotionResult.reached` 和宿主的物体状态分别判断机械臂到位与任务完成。示例中的等待由计时器模拟，
没有加载 Fast-RUA 或 PyRUA 模型，也没有测量抓取成功率。

在 Ubuntu 上用单个 RTX 5080 做的首轮短测中，MuJoCo 的 4 个 worker 完成 8/8 回合，Isaac 的 2 个
独立进程完成 4/4 回合。样本量不足以推荐并发数。两种后端的复位记录、渲染时的轨迹拒绝和未完成的长测见
[验证报告](validation/parallel_ubuntu.md#recorded-runs)。

### 减少渲染抖动和启动阻塞

MuJoCo 可用 `MuJoCoCamera` 把 RGB 读回移出物理线程。在物理线程创建相机、提交快照和关闭相机，
独立线程持有 GL 上下文和自己的 `MjData`。相机忙时 `try_capture(data)` 返回 `None`，不会积压旧帧。
`process=True` 改用独立进程，启动时复制模型，会增加内存开销。使用进程模式时在
`if __name__ == "__main__":` 下启动，保持模型只读。每次更换回合时丢弃旧的观测和图像。
在本机 Apple Silicon 长等待试验中，独立进程通过 10/10，独立线程通过 9/10。
这两个样本量都不足以确认长期稳定性。

```python
from tron2_sim import MuJoCoCamera, VMPool

with MuJoCoCamera(plant.model) as rgb, VMPool() as pool, pool.acquire(plant) as env:
    observed = env.runtime.snapshot()
    image = rgb.try_capture(plant.data)
    while not image.done():
        env.loop.tick()
    pixels = image.result()
    # 将图像和对应的观测一起送给推理线程，保持物理循环运行。
```

独立模式下，每次反馈最多推进 12 步。长停顿后超出预算的墙钟时间记入
`env.loop.discarded_wall_steps * plant.dt`，后续不追赶这部分时间。动作按实际完成的物理步插值。
外部场景仍由宿主决定步进频率。原有 250 毫秒断流保护和轨迹拒绝条件保持不变。

```bash
# Apple Silicon 使用 USE_HVF=1。Ubuntu 无显示器时为 MuJoCo 设置 MUJOCO_GL=egl
python -m examples.parallel_benchmark --backend mujoco --matrix agent_wait --render --render-process --episodes-per-worker 5

# Ubuntu 单卡四路短测
"$ISAAC_PYTHON" -m examples.parallel_benchmark --backend isaac --matrix scaling --workers 4 \
  --gpu-ids 0 --kit-startup serial --isaac-reset soft --warmup 0 --episodes-per-worker 2 --repeats 1
```

Isaac 并行基准默认在前一个 Kit、场景和相机就绪后再启动下一个，全部就绪后同时开始计时。
固定式 DACH 基准默认保留正在运行的物理世界，重新设置场景对象、关节和控制器会话。
`--kit-startup parallel` 与 `--isaac-reset hard` 可分别复测同时启动和每轮停启 World。
其他程序的 `create_plant()` 保持原有完整复位语义，DAM 仅支持完整复位。
后续四路短测两批共完成 16/16 个控制回合。详见[启动与渲染实测](validation/render_startup.md)。

### 连续发送 Servo 目标

以下外部客户端示例按墙钟时间发送指令。请保持长连接。原厂插件优先执行 Move，因此要先根据实测反馈确认上一次 Move 已完成。

```python
import time

controller.wait_ready(servo=True)
current = list(controller.get_joint_state().positions[:14])
with controller.servo_stream() as servo:
    start = time.monotonic()
    for i in range(80):
        q = current.copy()
        q[3] -= 0.04 * i / 79
        servo.servo_j(q)
        time.sleep(max(0, start + (i + 1) / 40 - time.monotonic()))
```

Servo 的返回值确认指令已发布到 MROS 主题，实际运动以反馈为准。虚拟机只运行 Arm 插件。ServoJ 使用 7 或 14 个手臂通道和固件配置的滤波器，两个头部通道保留在电机反馈中。原厂 SDK 的 16 通道 ServoJ 和头部运动服务需要头部控制器。官方 SDK 建议频率为 300 Hz，本示例按 40 Hz 发布指令，实际时序受宿主机影响。

### 自定义物理循环

自定义场景可以直接使用电机桥。位置、速度、加速度和力矩按 `tron2_sim.NAMES` 排序，单位依次为 rad、rad/s、rad/s² 和 N·m。[力矩计算](#一轮电机闭环)接收 16 对电机限值并返回每个轴的力矩。

```python
from tron2_sim import MotorBridge

def run_scene(plant, should_stop, steps_due):
    # plant.state() 返回 JointState，plant.limits 的形状为 (16, 2)。
    with MotorBridge() as bridge:
        while not should_stop():
            command = bridge.exchange(plant.state()).command
            if command is None:
                continue  # 重复发送初始姿态，等待插件响应。
            for _ in range(steps_due()):
                state = plant.state()
                tau = command.effort(state.positions, state.velocities, plant.limits)
                plant.step(tau, [0.0] * 16)  # 16 路电机力矩，无外部负载
```

评测程序提供 `should_stop()` 和返回本轮物理步数的 `steps_due()`。也可直接用 [SimulationLoop](tron2_sim/runner.py) 管理节拍和追赶步数。更换端口时，在启动 `runtime/run_vm.sh` 时设置 `HIL_STATE_PORT` 和 `HIL_CONTROL_PORT`，并将相应端口传给 `MotorBridge` 和 `ControllerClient`。

[多目标示例](examples/sequence.py)展示了完整的评测循环。

```bash
# 先启动新的虚拟机。
python -m examples.sequence --backend mujoco --out results/mujoco-sequence.json
```

## 双机模式

在获授权的 Ubuntu 控制器主机上启动虚拟机。在仿真机上用 `python runtime/prepare.py --part pc --firmware <archive>` 准备模型，再通过 SSH 转发两个回环端口。

```bash
ssh -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:28478:127.0.0.1:28477 \
  -L 127.0.0.1:28480:127.0.0.1:28479 user@controller-host
```

保持隧道连接，在仿真机的另一终端运行以下检查。

```bash
python -m tron2_sim --backend mujoco --port 28478 --control-port 28480 \
  --probe --out results/split-probe
```

QEMU 与 SSH 转发端口各自绑定在本机回环地址上。SSH 连接也可以通过 ZeroTier 等私有网络建立。

## 移动底盘版

用 `--model dam` 选择带四轮独立转向和升降柱的 [DAM_TRON2A](https://github.com/limxdynamics/tron2-robot-description/tree/6c01fc07eb0d004bc9c79a3466bb0542fbe0daf7/tron2a/DAM_TRON2A)。默认仍为固定底座 `DACH_TRON2A`。两种型号共用 V2.8.7 Arm 虚拟机和原来的 16 通道协议。[宿主机控制器](tron2_sim/mobile.py)根据转角、轮速和升降位置反馈，计算另外 9 个执行器的力矩和推力。底盘控制增益和升降速度由仿真程序设定。页首 Ubuntu 徽章只覆盖 DACH。

### DAM 四连杆夹爪场景

准备上文的原厂夹爪和虚拟机，将[原厂 DAM](https://github.com/limxdynamics/tron2-robot-description/tree/0b68a827353edadec31fcbc06a6c731310654a45/tron2a/DAM_TRON2A) 的 `xml/robot.xml` 传给 `OEMRuntime(dam_xml=path)`，或使用固件版 `runtime/build/DAM_TRON2A/xml/robot.xml`。保留同级网格目录。`mirror=True` 可交换方块位置。场景用 DAM 的自由基座、升降柱和底盘替换 DACH 支架，保留双臂、固定头部、相机与四连杆夹爪。九个底盘和升降电机由 Mani-Sim 控制，14 个手臂关节由原厂插件控制。

`driver.drive(vx, vy, wz, lift, n)` 使用底盘系前向、左向速度（m/s）、偏航角速度（rad/s）和升降关节目标（m，正向降低躯干），保持 n 个 40 ms 周期后制动 0.8 s。移动版的方块坐标与 `hand_world` 在世界系中，左右手常规反馈仍在 `base_Link`。详见 [Fast-RUA 运行步骤](https://github.com/zengxiong111/tron2-fast-rua/blob/main/README.zh-CN.md#dam-移动双臂)。

### 柜体与 Isaac Sim 复核

从配套 Fast-RUA 柜体任务获取 `TRIAL` 目录。设置 `DAM_XML` 和同一相机标定。导出工具另需 `usd-core` 和 SciPy。省略 `--trial` 只生成无机器人柜体。Isaac Sim 5.1 的 Python 进程在导出目录中运行。复核使用原厂夹指凸包、记录的参考位姿和闭爪指令。PhysX 独立模拟夹指与圆件，默认每指附加 17 N 合拢力。它不重跑模型或全身动力学。`JAW_MODE=kinematic` 可单测位置回放。`replay.usdc` 为 Mani-Sim 全身轨迹可视化。

```bash
python -m examples.cabinet_usd --out results/rack --trial "$TRIAL" --dam-xml "$DAM_XML"
python -m examples.cabinet_replay --out results/rack --trial "$TRIAL" --dam-xml "$DAM_XML"
(cd results/rack && CABINET_GPU=0 "$ISAAC_PYTHON" ../../examples/cabinet_isaac.py)
```

### 运行移动示例

安装 MuJoCo 依赖后，已有固件包的用户可以单独提取移动版的 43 个文件，保留原有模型和虚拟机。首次构建时，将下面的 `--part pc --model dam` 换成 `--model both` 即可同时准备两个模型和虚拟机。

```bash
python runtime/prepare.py --part pc --model dam --firmware robot-tron2-r-2.8.7.20261208101919.tar.gz
python -m examples.mobile --offline --viewer
```

无图形界面时去掉 `--viewer`。macOS 打开窗口时请用 `mjpython` 代替 `python`。如果只有逐际模型仓库，可直接给离线示例加上 `--xml /path/to/tron2-robot-description/tron2a/DAM_TRON2A/xml/robot.xml`，保留同级的 `meshes/` 目录。离线模式用本地 PD 和重力补偿控制双臂。

要让官方 Arm 插件执行 MoveJ 并同时移动底盘，每次运行前都要启动一台新虚拟机。Apple 芯片的 Mac 可用 `USE_HVF=1 bash runtime/run_vm.sh` 开启硬件加速。

```bash
# MuJoCo
python -m examples.mobile

# Ubuntu 上的 Isaac Sim 5.1
"$ISAAC_PYTHON" -m examples.mobile --backend isaac
```

[示例](examples/mobile.py)会检查前进、横移、转向、刹停、升降和双臂误差。除了最后一帧的最大轮速，还会记录刹停最后 0.2 秒内采到的四轮角速度绝对值峰值，要求低于 0.1 rad/s。结果写入 `results/mobile.json`，可对照 [MuJoCo 和 Isaac Sim 实测记录](validation/README.md#dam_tron2a-mobile-manipulation)。

### 通过 Benchmark 控制底盘

启动新虚拟机，在仿真机运行 `python -m tron2_sim --backend mujoco --model dam --serve`。底盘服务只监听宿主机回环地址，默认端口为 28481，可用 `--mobile-port` 修改。双臂端口保持不变。在能访问双臂端口的仿真机上执行以下代码。

```python
import time
from tron2_sim import ControllerClient, MobileClient

arm = ControllerClient()
arm.wait_ready()
base = MobileClient()
base.set_lift(0.12)
try:
    base.set_velocity(0.15, 0.0, 0.0)
    time.sleep(1.0)
finally:
    base.set_velocity(0.0, 0.0, 0.0)
state = base.state()
print(state.chassis_pose, state.base_pose, state.lift, state.wheel_speeds)
```

- 速度指令持续生效，三个参数依次是车体前向速度、左向速度（m/s）和逆时针角速度（rad/s）。发送零速后需要留出制动时间，实际移动距离以位姿反馈为准。
- `set_lift` 使用 MJCF 的 `lift_Joint` 坐标，范围为 0 到 0.611 m。车轮着地时，**数值越大，上身越低**。下降前请检查双臂姿态，夹爪自然下垂时可能在到达关节限位前碰到底盘。
- `chassis_pose` 和 `base_pose` 分别是底盘 `chassis_Link` 和上身 `base_Link` 的世界位姿，顺序为 xyz + wxyz。双臂笛卡尔目标和 `get_ee_pose()` 仍以随车移动的 `base_Link` 为参考系。转角和轮速按左前、右前、左后、右后排列。
- 自己管理物理循环时，从 `tron2_sim.backends` 导入 `create_plant`，用 `create_plant("mujoco", model="dam")` 创建仿真器，通过 `plant.mobile` 调用上述底盘方法，并持续执行 `SimulationLoop.tick()`。原有的 `--probe`、`examples.sequence` 和 `examples.motion_suite` 也接受 `--model dam`，默认给底盘零速指令。

## 每周更新与实测

页首徽章显示**最近一次通过 Ubuntu 实测并发布的版本**。点击固件徽章可查看[文件清单和 SHA-256 校验值](runtime/manifest.json)。点击任一仿真器徽章可查看[实测记录](validation/upstream.json)，包括 UTC 时间、上游提交、仿真器版本和各自的稳态最大关节误差。

私有 GitHub Actions 工作流计划在**每周一北京时间 08:23（UTC 00:23）**运行。维护者的电脑无需开机。

1. **检查上游。** GitHub 托管任务将[官网固件版本](https://www.limxdynamics.com/zh/documents/920624900388032512)、安装包元数据、[SDK 指南](https://www.limxdynamics.com/zh/documents/847884267345285120)及逐际的[双臂控制器](https://github.com/limxdynamics/tron2_manipulation_controller)、[DACH_TRON2A 模型](https://github.com/limxdynamics/tron2-robot-description)、[MuJoCo 仿真器](https://github.com/limxdynamics/tron2_mujoco_sim)和[底层 SDK](https://github.com/limxdynamics/limxsdk-lowlevel)与上次发布记录比较。没有变化时流程到此结束。运控插件和模型始终取自官网主控软件包。
2. **在 Ubuntu 上实测。** 专用 Runner 获取待测提交，校验固件文件并运行离线测试。MuJoCo 和 Isaac Sim 各启动两台独立的 QEMU 虚拟机，分别执行 [10 项动作与反馈检查](examples/motion_suite.py)和 [8 N·m 左肘扰动测试](tron2_sim/validation.py)。每项测试都必须生成完整的通过指标。测试机离线时，任务会排队等待。
3. **同步发布。** 两种仿真器全部通过后，GitHub 托管任务将实测记录、三枚徽章和兼容的固件适配变更一起提交。如果测试期间 `main` 已更新、校验失败或测试未通过，公开版本和徽章保持不变。下周检查会重试尚未发布的更新，遇到不兼容的改动则需人工审查。

公开仓库的拉取请求只在 GitHub 托管环境运行[离线 CI](.github/workflows/ci.yml)。维护者也可以手动触发 Ubuntu 复测。上游没有变化时，手动复测会保留原发布记录。

## 复现与限制

[实测记录](validation/README.md)列出了各后端的验证结果。固定基座 DACH 的 Isaac 适配器基于原厂 MJCF，去掉地面和目标标记并关闭自碰撞。MuJoCo 使用原始 MJCF。Isaac 使用 CPU PhysX。后端之间的物理与几何一致性、300 Hz 实时闭环仍需验证。

已验证原厂 Arm 插件的 MoveJ、MoveP、MoveL、ServoJ 和 ServoP。网关调用固件的 Move 服务，前三个接口的协议值依次为 0、3、1，Servo 使用结构化主题。头部、底盘和末端工具标定需要分别接入。控制器在仿真序列号下报告摩擦补偿回退到重力与负载补偿。

仓库提供源代码和校验清单。官方固件、虚拟机镜像、电机二进制文件、网格和 Isaac Sim 需在本地准备。适配层源码采用 Apache-2.0，其他资产与软件遵循各自的许可条款。详见 [LICENSE](LICENSE) 和 [NOTICE](NOTICE)。
