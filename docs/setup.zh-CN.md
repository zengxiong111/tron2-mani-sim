# 控制器安装与移动底盘

[English](setup.md) · **简体中文** · [返回首页](../README.zh-CN.md)

首次构建时，默认命令准备固定底座 DACH。要同时准备移动底盘 DAM，请在下方的 `runtime/prepare.py` 命令中加上 `--model both`。已有虚拟机时见[单独添加 DAM](#运行移动示例)。完成构建后，Fast-RUA 任务由对应的仿真进程启动虚拟机。

## 快速复现

以下步骤适用于 x86-64 Ubuntu 24.04。请使用获授权的[官方固件包](https://www.limxdynamics.com/zh/documents/920624900388032512)。若已完成首页预览，请安装下方系统依赖，然后在已激活的仓库环境中从 `curl` 开始。

```bash
sudo apt-get update
sudo apt-get install -y git qemu-system-arm cpio curl dpkg python3-venv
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

带扰动测试的通过标准为 `metrics.json` 中的 `pass_functional` 和 `perturbation_test.passed` 均为 `true`，同时虚拟机日志包含 `LAB-END status=0`。接入自己的场景请参见[自定义物理循环](benchmark.zh-CN.md#自定义物理循环)和[多目标示例](../examples/sequence.py)。

从 v0.1.0 升级时，Python 发行包名已改为 `tron2-mani-sim`，导入名仍为 `tron2_sim`。请使用新的虚拟环境或卸载旧发行包，并将原 `runtime/build` 移到其他目录后重新运行固件构建，以获得新的运动网关。

在每次启动新的虚拟机后，可以选择一个后端运行[五种运控接口实测程序](../examples/motion_suite.py)。

```bash
python -m examples.motion_suite --backend mujoco --out results/mujoco-motion.json
# 重启独立 QEMU 客体后：
"$ISAAC_PYTHON" -m examples.motion_suite --backend isaac --out results/isaac-motion.json
```

如果控制器和仿真器部署在两台物理机，请按照[双机模式](#双机模式)转发电机端口和运控服务端口。

固定底座 DACH_TRON2A 在 Ubuntu 上实测了双臂 MoveJ、MoveP、MoveL、ServoJ、ServoP 和闭环扰动响应。Isaac 使用 CPU PhysX，完整物理模型一致性和其他控制器子系统仍需进一步验证。运行日志、官方固件和虚拟机镜像保存在本机，适配层源码采用 Apache-2.0。

## 移动底盘版

用 `--model dam` 选择带四轮独立转向和升降柱的 [DAM_TRON2A](https://github.com/limxdynamics/tron2-robot-description/tree/0b68a827353edadec31fcbc06a6c731310654a45/tron2a/DAM_TRON2A)。默认仍为固定底座 `DACH_TRON2A`。两种型号共用 V2.8.7 Arm 虚拟机和原来的 16 通道协议。[宿主机控制器](../tron2_sim/mobile.py)根据转角、轮速和升降位置反馈，计算另外 9 个执行器的力矩和推力。底盘控制增益和升降速度由仿真程序设定。页首 Ubuntu 徽章只覆盖 DACH。

### DAM 四连杆夹爪场景

准备[原厂夹爪](grippers.zh-CN.md)和上文的虚拟机，将[原厂 DAM](https://github.com/limxdynamics/tron2-robot-description/tree/0b68a827353edadec31fcbc06a6c731310654a45/tron2a/DAM_TRON2A) 的 `xml/robot.xml` 传给 `OEMRuntime(dam_xml=path)`，或使用固件版 `runtime/build/DAM_TRON2A/xml/robot.xml`。保留同级网格目录。`mirror=True` 可交换方块位置。场景用 DAM 的自由基座、升降柱和底盘替换 DACH 支架，保留双臂、固定头部、相机与四连杆夹爪。九个底盘和升降电机由 Mani-Sim 控制，14 个手臂关节由原厂插件控制。

`driver.drive(vx, vy, wz, lift, n)` 使用底盘系前向、左向速度（m/s）、偏航角速度（rad/s）和升降关节目标（m，正向降低躯干），保持 n 个 40 ms 周期后制动 0.8 s。移动版的方块坐标与 `hand_world` 在世界系中，左右手常规反馈仍在 `base_Link`。详见 [Fast-RUA 运行步骤](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/setup.zh-CN.md#dam-移动双臂)。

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

[示例](../examples/mobile.py)会检查前进、横移、转向、刹停、升降和双臂误差。除了最后一帧的最大轮速，还会记录刹停最后 0.2 秒内采到的四轮角速度绝对值峰值，要求低于 0.1 rad/s。结果写入 `results/mobile.json`，可对照 [MuJoCo 和 Isaac Sim 实测记录](../validation/README.md#dam_tron2a-mobile-manipulation)。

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

## DAM 底盘质量敏感性试验

准备原厂夹爪资源与固定版本的 DAM XML。核查工具在零转角下输出轴距、轮距、质量、质心以及按底盘坐标轴表示的质心惯量张量。导出 USD 还需要 usd-core。

[逐际动力指南第 1.4 节](https://www.limxdynamics.com/zh/documents/913377538636648448?product=all)列出的整备重量为 50–55 kg，具体计重边界待确认。原厂底盘子树合计 16.404 kg，另有 31.316 kg 升降支架。USD 中固定连接的部件并入支架，核对底盘质量时应将合并体与轮组相加，再扣除支架自身质量。

示例假设该重量范围对应底盘子树，以 52.5 kg 作敏感性试验。参数指定目标总质量，按固定壳体形状等比例调整其质量与主惯量，保持轮组、传感器和支架参数不变。省略参数保留原厂设置。`build_oem_scene` 和 `OEMRuntime` 也接受 `chassis_mass_kg`。请独立存放试验 USD，避免覆盖默认场景。

```bash
python -m examples.audit_dam --dam-xml "$DAM_XML"
python -m examples.audit_dam --dam-xml "$DAM_XML" --chassis-mass-kg 52.5
python -m examples.export_isaac_oem --dam-xml "$DAM_XML" --chassis-mass-kg 52.5 --out results/sensitivity/robot.usdc
```
