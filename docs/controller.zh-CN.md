# 控制器架构与验证范围

[English](controller.md) · **简体中文** · [返回首页](../README.zh-CN.md)

## 支持范围

| 组件 | 支持内容 |
| --- | --- |
| 控制器 | 原厂 V2.8.7 ARM64 双臂插件 |
| 仿真器 | MuJoCo 与使用 CPU PhysX 的 Isaac Sim，见[实测版本](../validation/upstream.json) |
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

1. **准备控制器和模型。** [prepare.py](../runtime/prepare.py) 校验固件包及选用文件的哈希，将 ARM64 控制器和依赖打包成临时虚拟机的启动镜像，同时为宿主机提取 DACH_TRON2A 模型。[启动脚本](../runtime/run_vm.sh) 只在宿主机回环地址转发两个端口。虚拟机内的 [MROS 配置](../runtime/mini.yaml) 只加载双臂插件。
2. **先让仿真器发送状态。** 终端显示 `Ready. Start the simulation client` 时，网关已开始监听。仿真器连接 28477，反复发送初始姿态，收到第一条电机指令后才开始推进物理时间。[启动流程](../runtime/trial.sh) 在网关收到至少 30 帧且 MROS 通信建立后激活插件，收到超过 15 条电机指令后，`ControllerClient.wait_ready()` 才能成功返回。使用 Servo 时再用 `wait_ready(servo=True)` 检查发布通道。
3. **通过独立端口提交动作。** [运控服务](../runtime/control_server.py) 在 28479 接收按行分隔的 JSON，检查目标组、数据维度和单位四元数，并按官方 URDF 限位检查关节目标。规划和等待期间必须保持 28477 上的状态交换。可单独运行 `python -m tron2_sim --backend mujoco --serve`，或像[实测程序](../examples/motion_suite.py)一样在后台线程提交请求，主线程持续调用 `SimulationLoop.tick()`。

| Benchmark 的动作 | 虚拟机内的处理 | 返回成功的含义 |
| --- | --- | --- |
| MoveJ 指定关节角，MoveP 指定末端目标，MoveL 指定直线路径和可选过渡点 | 调用 `/arm/move/cmd` 服务，由插件规划并执行轨迹 | 控制器已接受请求，仍需检查是否到位 |
| ServoJ 连续给出关节角，ServoP 连续给出末端位姿 | 经 `/arm/servo/cmd` 发布目标，由插件处理跟踪和指令优先级 | 网关已发布这一帧，跟踪效果要从反馈判断 |

Move 优先于 Servo。切换到流式控制前，先等上一段 Move 完成。关节目标为单臂 7 轴或双臂 14 轴，头部两轴保留在电机协议中。笛卡尔目标采用 `base_Link` 坐标系，位置单位为米，顺序为 `[x, y, z, qw, qx, qy, qz]`。目标组 0、1、2 分别表示左臂、右臂、双臂，双臂数据按先左后右拼接。

### 一轮电机闭环

1. [MotorBridge](../tron2_sim/client.py) 按 [NAMES](../tron2_sim/protocol.py) 排列左臂 7 轴、右臂 7 轴、头部 pitch 和 yaw。每个 `STS1` 帧包含 16 轴的位置、速度、加速度和力矩，单位依次为 rad、rad/s、rad/s²、N·m。
2. [电机网关](../runtime/gateway.py) 把反馈发布到 `/hil287/state`，随即用 `CMD2` 返回最近收到的 `/hil287/cmd` 指令和双臂末端位置。插件异步运行，连续两次交换可能拿到相同指令。每条指令给出目标角度 `q_ref`、目标角速度 `dq_ref`、前馈力矩 `tau_ff` 和增益 `kp`、`kd`。
3. [SimulationLoop](../tron2_sim/runner.py) 在两次交换之间保留这组参数。每个 1 ms 物理步都用当前角度 `q` 和角速度 `dq` 重新计算各轴力矩，并按模型的电机上下限裁剪。

```text
tau = clip(tau_ff + kp * (q_ref - q) + kd * (dq_ref - dq), tau_min, tau_max)
```

当外力推偏肘关节时，即使目标不变，位置误差和速度误差也会改变下一步的力矩。物理引擎积分后，新的状态又回到第 1 步。自定义场景应按关节名映射并施加这份力矩，避免再叠加一套位置驱动。

| 物理后端 | 力矩施加和反馈 |
| --- | --- |
| [MuJoCo](../tron2_sim/backends/mujoco.py) | 加载原始 MJCF，将力矩写入 `ctrl`，调用 `mj_step`，读取 `qacc` 和 `qfrc_actuator`。外部扰动单独写入 `qfrc_applied`。 |
| [Isaac Sim](../tron2_sim/backends/isaac.py) | 导入 MJCF 衍生模型，DACH 固定基座，DAM 保留浮动基座并添加地面。去掉目标标记，关闭自碰撞，驱动增益清零。用 `set_joint_efforts` 施加电机力矩与外部扰动之和，由 CPU PhysX 积分。加速度取速度差分，反馈力矩取上一步电机指令，不含外部扰动。 |

### Benchmark 如何判断到位

`get_joint_state()` 读取网关缓存的最新仿真关节状态。`get_ee_pose()` 读取插件根据反馈做正运动学计算后发布到 `/arm/ee_pose_state` 的双臂位姿，返回形状为 `(2, 7)`。两份观测异步更新。对于上面的 2 cm 直线动作，可以在每次收到新位姿时计算终点距离、姿态误差和到目标直线的垂距，再按任务容差和稳定时间判定成功。[实测程序](../examples/motion_suite.py) 要求位置误差连续 0.4 秒仿真时间小于 12 mm，并检查最终姿态、关节实际运动和直线偏差。

**区分物理步长、指令频率和实际耗时。** 插件和宿主机的状态交换循环均以 300 Hz 为目标。每次交换最多补算 12 个物理步，负载高时仿真时间可能落后于实际时间。v0.2.0 扰动实验中，宿主机观测到的新电机指令频率分别为 MuJoCo 98.82 Hz、Isaac Sim 37.59 Hz。单独进行的 Servo 测试以约 40 Hz 发布目标。

收到首条电机指令后，如果电机通信往返耗时超过 250 ms，或超过 250 ms 未收到新的电机指令，桥接层会报错。手动启动的虚拟机默认在电机连接断开后退出。[虚拟机池](benchmark.zh-CN.md#仿真时间插值与虚拟机池)可以跨轮次复用客体，每个并行环境仍有独立的虚拟机和端口。

### 用扰动实验验证闭环

[扰动实验](../tron2_sim/validation.py) 在仿真时间 0.25 至 0.55 秒只给左肘施加 +8 N·m，保持关节参考角不变。控制器报告的左臂末端偏移峰值在 [MuJoCo](../validation/artifacts/v02-mujoco-probe/metrics.json) 为 8.17 mm，在 [Isaac Sim](../validation/artifacts/v02-isaac-probe/metrics.json) 为 11.15 mm。撤去外力后，0.80 至 0.97 秒内的偏移中位数分别降至 0.79 和 0.65 mm。可以在[实测记录](../validation/README.md)中对照目标角度、实际关节轨迹和末端反馈。

## 每周更新与实测

[首页徽章](../README.zh-CN.md)显示**最近一次通过 Ubuntu 实测并发布的版本**。点击固件徽章可查看[文件清单和 SHA-256 校验值](../runtime/manifest.json)。点击任一仿真器徽章可查看[实测记录](../validation/upstream.json)，包括 UTC 时间、上游提交、仿真器版本和各自的稳态最大关节误差。

私有 GitHub Actions 工作流计划在**每周一北京时间 08:23（UTC 00:23）**运行。维护者的电脑无需开机。

1. **检查上游。** GitHub 托管任务将[官网固件版本](https://www.limxdynamics.com/zh/documents/920624900388032512)、安装包元数据、[SDK 指南](https://www.limxdynamics.com/zh/documents/847884267345285120)及逐际的[双臂控制器](https://github.com/limxdynamics/tron2_manipulation_controller)、[DACH_TRON2A 模型](https://github.com/limxdynamics/tron2-robot-description)、[MuJoCo 仿真器](https://github.com/limxdynamics/tron2_mujoco_sim)和[底层 SDK](https://github.com/limxdynamics/limxsdk-lowlevel)与上次发布记录比较。没有变化时流程到此结束。运控插件和模型始终取自官网主控软件包。
2. **在 Ubuntu 上实测。** 专用 Runner 获取待测提交，校验固件文件并运行离线测试。MuJoCo 和 Isaac Sim 各启动两台独立的 QEMU 虚拟机，分别执行 [10 项动作与反馈检查](../examples/motion_suite.py)和 [8 N·m 左肘扰动测试](../tron2_sim/validation.py)。每项测试都必须生成完整的通过指标。测试机离线时，任务会排队等待。
3. **同步发布。** 两种仿真器全部通过后，GitHub 托管任务将实测记录、三枚徽章和兼容的固件适配变更一起提交。如果测试期间 `main` 已更新、校验失败或测试未通过，公开版本和徽章保持不变。下周检查会重试尚未发布的更新，遇到不兼容的改动则需人工审查。

公开仓库的拉取请求只在 GitHub 托管环境运行[离线 CI](../.github/workflows/ci.yml)。维护者也可以手动触发 Ubuntu 复测。上游没有变化时，手动复测会保留原发布记录。

## 复现与限制

[实测记录](../validation/README.md)列出了各后端的验证结果。固定基座 DACH 的 Isaac 适配器基于原厂 MJCF，去掉地面和目标标记并关闭自碰撞。MuJoCo 使用原始 MJCF。Isaac 使用 CPU PhysX。后端之间的物理与几何一致性、300 Hz 实时闭环仍需验证。

已验证原厂 Arm 插件的 MoveJ、MoveP、MoveL、ServoJ 和 ServoP。网关调用固件的 Move 服务，前三个接口的协议值依次为 0、3、1，Servo 使用结构化主题。头部、底盘和末端工具标定需要分别接入。控制器在仿真序列号下报告摩擦补偿回退到重力与负载补偿。

仓库提供源代码和校验清单。官方固件、虚拟机镜像、电机二进制文件、网格和 Isaac Sim 需在本地准备。适配层源码采用 Apache-2.0，其他资产与软件遵循各自的许可条款。详见 [LICENSE](../LICENSE) 和 [NOTICE](../NOTICE)。
