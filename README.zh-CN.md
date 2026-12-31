# TRON2-Mani-Sim

[English](README.md) · **简体中文** · [快速预览](#移动双臂预览) · [原厂控制器](#原厂控制器闭环) · [柜内取件](#isaac-sim-柜内取件放桌)

在 **MuJoCo** 和 **Isaac Sim** 中运行逐际动力 TRON 2 的原厂双臂控制器。支持固定底座 `DACH_TRON2A` 和带四轮转向、升降柱的移动双臂 `DAM_TRON2A`。

原厂 V2.8.7 双臂插件在 ARM64 QEMU 虚拟机中运行。宿主机负责物理仿真、底盘、升降和夹爪控制。[tron2-fast-rua](https://github.com/zengxiong111/tron2-fast-rua/blob/main/README.zh-CN.md) 负责视觉决策与动作调用。

[![适配的 TRON 2 固件](validation/badges/firmware.svg)](runtime/manifest.json)
[![MuJoCo 在 Ubuntu 上的测试状态](validation/badges/mujoco.svg)](validation/upstream.json)
[![Isaac Sim 在 Ubuntu 上的测试状态](validation/badges/isaac.svg)](validation/upstream.json)

## 移动双臂预览

准备 Python 3.10 及以上版本和 Git。在新目录中运行下面的命令，已有对应版本时可跳过 Git 步骤。这个 MuJoCo 示例用本地 PD 控制双臂，无需固件、虚拟机或模型权重。

```bash
git clone https://github.com/zengxiong111/tron2-mani-sim.git
git clone https://github.com/limxdynamics/tron2-robot-description.git
git -C tron2-robot-description checkout 0b68a827353edadec31fcbc06a6c731310654a45
cd tron2-mani-sim

python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[mujoco]'
export DAM_XML="$PWD/../tron2-robot-description/tron2a/DAM_TRON2A/xml/robot.xml"
python -m examples.mobile --offline --xml "$DAM_XML"
```

若 `results/mobile.json` 中的 `passed` 为 `true`，表示前进、横移、转向、制动、升降和双臂跟踪均通过检查。加 `--viewer` 可查看动画，macOS 下用 `mjpython` 启动查看器。

## 原厂控制器闭环

按 [Ubuntu 安装指南](docs/setup.zh-CN.md#快速复现)准备 QEMU 和获授权的 V2.8.7 固件。首次构建时给 `runtime/prepare.py` 加上 `--model both`，即可同时准备 DACH 和 DAM。

1. 在仓库根目录运行 `bash runtime/run_vm.sh`。
2. 看到 `Ready. Start the simulation client` 后，在另一个终端进入仓库并激活同一环境，运行下方扰动测试。

```bash
python -m tron2_sim --backend mujoco --probe --out results/mujoco-probe
```

检查 `metrics.json` 中的 `pass_functional` 和 `perturbation_test.passed` 均为 `true`，同时确认虚拟机日志含 `LAB-END status=0`。每次独立测试需要新虚拟机。运行 Fast-RUA 任务时，由对应的仿真进程管理虚拟机。

## 长春产线移动底盘控制

[Fast-RUA 产线分支](https://github.com/zengxiong111/tron2-fast-rua/tree/feature/changchun-line/docs/tron2/changchun)通过 `steering_profile` 在首次运动前启用平滑转向。Mani-Sim 每毫秒统计四轮转向力矩指令，达到 9.99 Nm 计为触限，原 10 Nm 硬限不变。默认控制模式保持不变。

第六轮冷启动完成取件、扫码、退场和 `finish()`。44,729 个受监测物理步中峰值为 **9.001 Nm**，零触限。底盘后退 174.31 mm，调轮时最大前移 7.71 mm。空旷仿真工位允许前移 15 mm，原限制为 5 mm。该结果仅覆盖一个布局。[底盘质量敏感性测试](docs/setup.zh-CN.md)可单独运行，默认使用原厂模型质量。

## Isaac Sim 柜内取件放桌

1. 准备[原厂夹爪与相机标定](docs/grippers.zh-CN.md)。头部使用 D455，双腕使用 D405。原厂相机网格与私有标定文件单独配置。
2. 按[实时 RGB-D 指南](validation/isaac-native.zh-CN.md)导出机器人和场景，启动 Isaac Sim 5.1 的 PhysX 和 RTX 相机进程。
3. 启动 [Fast-RUA 客户端](https://github.com/zengxiong111/tron2-fast-rua/blob/main/README.zh-CN.md#isaac-sim-柜内取件放桌)。在 `trace.jsonl` 中检查 [`score.success`](validation/isaac-full.zh-CN.md#如何判分)。

| 500 克工件实验 | 物理结果 |
| --- | --- |
| [单句定位与闭环搬放](validation/artifacts/dam-isaac/single-task-visual.json) | 取出并放稳，最大抬升 35.3 毫米，稳定 1.145 秒 |
| [单句逐动作控制，含双腕 D405 外壳](validation/artifacts/dam-isaac/single-task-d405.json) | 未夹住工件，最大抬升 0 毫米 |
| [提供几何候选的早期实验](validation/artifacts/dam-isaac/native-cabinet.json) | 第 4 轮取出并放稳，最大抬升 36.2 毫米，稳定放置 1.108 秒 |

实验仅覆盖一个桌位。柜门预先打开，头部固定。MuJoCo 的原厂夹爪场景使用四连杆机构，Isaac 整机实验用滑动夹指近似。详见[实验条件与结果](validation/isaac-native.zh-CN.md#柜内取件放桌实测)。

## 开发与验证

| 目标 | 文档 |
| --- | --- |
| 理解电机闭环和控制器时序 | [控制器架构](docs/controller.zh-CN.md) · [固件清单](runtime/manifest.json) |
| 调用 MoveJ、MoveP、MoveL、ServoJ、ServoP | [Benchmark API](docs/benchmark.zh-CN.md) · [移动底盘接口](docs/setup.zh-CN.md#通过-benchmark-控制底盘) |
| 接入训练环境或复查测试 | [Isaac Lab](validation/isaac-lab-shared.zh-CN.md) · [抓取实测](validation/pickup.zh-CN.md) · [验证记录](validation/README.md) |

仅用于仿真。适配层采用 [Apache-2.0](LICENSE)，第三方组件见 [NOTICE](NOTICE)。
