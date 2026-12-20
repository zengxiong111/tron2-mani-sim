# TRON2-Mani-Sim

面向 MuJoCo、Isaac Sim 和其他 Benchmark 的 TRON 2 仿真控制器接入框架。控制器来自逐际动力 [TRON 2 固件版本记录](https://www.limxdynamics.com/zh/documents/920624900388032512) 中 2026-12-14 发布的 **主控软件 V2.8.7**。ARM64 版双臂运控插件在隔离 QEMU 客体中运行，仿真端通过电机级闭环反馈状态与力矩。

## 快速复现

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

两种后端共用官方 MoveJ、MoveP、MoveL、ServoJ、ServoP 接口和反馈数据契约。默认 16 轴协议顺序是左臂 7、右臂 7、头部 pitch/yaw。更换为自己的仿真场景时，使用 `MotorBridge` 交换按名称排序的关节位置、速度、加速度和电机力矩，并通过 `ControllerClient` 提交运控指令。请参见 [Benchmark API](README.md#benchmark-api)、[多目标示例](examples/sequence.py) 和[五种运控接口实测程序](examples/motion_suite.py)。

从 v0.1.0 升级时，Python 发行包名已改为 `tron2-mani-sim`，导入名仍为 `tron2_sim`。请使用新的虚拟环境或卸载旧发行包，并将原 `runtime/build` 移到其他目录后重新运行固件构建，以获得新的运动网关。

MoveP、MoveL 和 ServoP 使用 `[x,y,z,qw,qx,qy,qz]`，单位为米，四元数采用 wxyz 顺序。目标组 0 为左臂，1 为右臂，2 为双臂。ServoJ 使用官方 Arm 插件的 7/14 轴臂关节协议，头部两轴保留在状态反馈中。可以用 `get_joint_state()` 和 `get_ee_pose()` 获取实测状态。

```bash
python -m examples.motion_suite --backend mujoco --out results/mujoco-motion.json
# 重启独立 QEMU 客体后：
"$ISAAC_PYTHON" -m examples.motion_suite --backend isaac --out results/isaac-motion.json
```

如果控制器和仿真器部署在两台物理机，请按照[双机模式](README.md#separate-controller-and-simulator-computers)转发状态端口和 MoveJ 服务端口。

测试范围为 DACH_TRON2A 双臂 MoveJ、MoveP、MoveL、ServoJ、ServoP 和闭环扰动响应。Isaac 使用固定基座、CPU PhysX，完整物理模型一致性和其他控制器子系统仍需进一步验证。运行日志、官方固件和虚拟机镜像保存在本机，适配层源码采用 Apache-2.0。
