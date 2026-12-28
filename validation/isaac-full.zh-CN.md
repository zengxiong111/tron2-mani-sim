# Isaac Sim 5.1 · DAM 柜中取件

[English](isaac-full.md) · **简体中文** · [项目准备](../README.zh-CN.md)

[服务端](../examples/isaac_full.py)加载浮动底座的 DAM 整机和可自由运动的 500 克阶梯圆盘工件。Isaac Sim 使用 CPU PhysX，每个物理步 1 毫秒。原厂 V2.8.7 Arm 控制器在 QEMU 客体中运行。宿主机执行双臂控制指令，控制升降、四轮转向、四轮驱动和四个夹指滑块。头部固定在俯仰 0.78 弧度、偏航 0。复位后按关节施力，由 PhysX 求解接触。

## 离线导出与检查

先准备[原厂夹爪网格](../docs/grippers.zh-CN.md#复现原厂四连杆夹爪)和 [DAM 模型](../docs/setup.zh-CN.md#移动底盘版)。首次构建客体及两套机器人模型时，按[快速复现](../docs/setup.zh-CN.md#快速复现)准备固件，并在运行 `runtime/prepare.py` 时加上 `--model both`。使用常规 Python 环境，在仓库根目录执行以下命令。此步骤无需启动 Isaac Sim 或 QEMU。

```bash
python -m pip install -e '.[mujoco]' usd-core
export TRON2_CAMERA_BUNDLE=nominal
export RUN="$PWD/results/isaac-full"
export DAM_XML="$PWD/runtime/build/DAM_TRON2A/xml/robot.xml"
mkdir -p "$RUN"
cp "$DAM_XML" "$RUN/dam.xml"
python -m examples.export_isaac_oem --dam-xml "$DAM_XML" --out "$RUN/robot.usdc"
python - <<'PY'
import os
from pathlib import Path
from examples.cabinet_usd import export
from tron2_sim.cabinet import Cabinet

export(Path(os.environ["RUN"]), Cabinet(mass=0.5, friction=0.25))
PY
python -m unittest discover -s tests -p test_isaac_oem.py -v
```

默认的 `Cabinet()` 生成 260 克工件。此服务端要求 500 克。[离线测试](../tests/test_isaac_oem.py)在临时目录重新导出两份资产，检查组合后的 USD、关节坐标系、初始姿态、指间距以及工件是否为独立刚体。缺少依赖或模型时会跳过测试。测试通过仅说明场景结构与几何符合预期，抓取效果需运行仿真验证。

[导出器](../tron2_sim/backends/isaac_oem.py)生成 28 个刚体和 27 个关节。服务端将机器人引用到 `/World/Robot`，浮动根为 `base_Link`。每只手用两个独立滑块带动原厂夹指网格，用凸包求解碰撞。每指正向行程 35.128 毫米，正向为张开，刚性指间距为 7.788 至 78.043 毫米。曲柄连杆保持全开姿态。按 101 档等分开度与 MuJoCo 四连杆对照，沿腕轴最大偏差为 4.68 毫米，指间距最大偏差为 0.67 毫米。柜体尺寸按照片估算，夹爪档位和摩擦系数均为仿真设定。

## 启动一次仿真

在 Isaac 主机上将 `ISAAC_ROOT` 指向 Isaac Sim 5.1 安装目录，准备好 QEMU、客体镜像和 DACH 模型。在仓库根目录执行以下命令。服务端工作目录应含 `robot.usdc`、`cabinet.usdc` 和 `dam.xml`。要保留已有轨迹，请换用新工作目录。虚拟机池自行启动客体。GPU 编号用于选择无界面应用的活动显卡。

```bash
export SIM="$PWD"
export TRON2_RUNTIME="$SIM/runtime"
export PYTHONPATH="$SIM${PYTHONPATH:+:$PYTHONPATH}"
export TRON2_ISAAC_GPU=0
cd "$SIM/results/isaac-full"
"$ISAAC_ROOT/python.sh" "$SIM/examples/isaac_full.py"
```

出现 `READY` 后，另开终端进入同一工作目录。每次 Unix 套接字连接发送一行 JSON 请求并读取一行回复。下面的示例获取状态后保留服务运行。发送 `{"op":"stop"}` 可结束本次仿真。默认套接字文件为 `isaac.sock`，可通过 `TRON2_ISAAC_SOCKET` 指定。

```bash
python - <<'PY'
import json, os, socket

with socket.socket(socket.AF_UNIX) as client:
    client.connect(os.environ.get("TRON2_ISAAC_SOCKET", "isaac.sock"))
    client.sendall(b'{"op":"state"}\n')
    print(json.loads(client.makefile("rb").readline()))
PY
```

| `op` | 输入与作用 |
| --- | --- |
| `drive` | 底盘坐标系下 `vx`、`vy` 为米/秒，`wz` 为弧度/秒，各分量绝对值不超过 0.3。`lift` 范围为 0 至 0.611 米，数值增加时躯干下降。行驶 `n` × 40 毫秒后给定零速 800 毫秒，`n` 为 1 至 100 的整数。 |
| `move` | `q` 每行先左臂 7 轴、再右臂 7 轴，单位弧度。`times` 单位秒，从零开始严格递增，至少两个时刻。运行时检查腕部路径并等待动作结束。 |
| `gripper` | 单独发指令。`arm` 为 `left` 或 `right`，`opening` 从 0（闭合）至 1（全开），`speed` 和 `force` 大于 0 且不超过 100。步进 480 毫秒后返回，查看 `openings` 确认实际开度。 |
| `wait` | 步进 `n` × 40 毫秒，`n` 为 1 至 200 的整数。 |
| `state`、`stop` | 获取当前状态或结束仿真。 |

## 如何判分

两次请求之间仿真继续运行。服务端每 40 个物理步向 `trace.jsonl` 记录一次状态，每步更新接触计数。查看所关心时刻的 `score.success`。判定取出工件时，以下三项必须同时满足。

- **同一只手的两指**各自对工件的接触力须连续至少 500 步大于 0.01 牛顿。`hold_s_by_arm` 为左右手独立计时，任一指失去接触时只清零该手的计时。
- 当前工件中心相对初始高度上升超过 20 毫米。
- 工件整体沿世界 X 轴退出柜体前沿，净距超过 10 毫米。净距按 `0.340 − 工件中心 x − 0.034` 米计算。

无旁桌场景只评估夹持取出。工件位姿、接触力和分数仅供评测使用。此服务端提供仿真状态，未提供 RGB-D 图像流。

## 旁桌放置与彩色 RTX 录像

导出时使用 `Cabinet(mass=0.5, friction=0.25, side_table=True)`，Fast-RUA 客户端加 `--angled`。桌面为 380 × 550 毫米，与货架等高。取件后，`extracted_by` 记录的每只取件手都须收到张开指令，两指各自的滑动行程均须超过 33 毫米，左右手的四个夹指都须脱离工件。工件中心需落在桌面内缩一个工件半径的区域内，高度误差小于 1.5 毫米，线速度小于 5 毫米/秒、角速度小于 0.1 弧度/秒，以上条件连续满足 500 个物理步。服务端分别记录 `extracted` 和 `settled_s`。

机器人配色为示意，使用暖白机身、石墨色关节、蓝色底盘和黑色轮胎。D455 外壳质量已包含在固定头部内。外部 MuJoCo 视角需启用 `MjvOption.geomgroup[3]` 才能显示供头部自身相机隐藏的外壳。

运行结束后，在场景目录执行 `"$ISAAC_ROOT/python.sh" "$SIM/examples/isaac_replay.py" --out isaac.mp4 --stride 2 --fps 25` 生成 2 倍速视频。录像在暂停的 RTX 场景中回放实测关节、底座和工件位姿，物理步进和判分由在线服务端完成。录像需要 Isaac 环境内有 Pillow、SciPy 和 imageio-ffmpeg。
