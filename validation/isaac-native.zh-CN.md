# Isaac Sim 5.1 头部和双腕实时 RGB-D

[English](isaac-native.md) · **简体中文** · [DAM 环境与评分](isaac-full.zh-CN.md)

两个 Kit 进程和策略客户端可以同在一台 Linux 主机上。[物理进程](../examples/isaac_full.py)负责浮动底盘 DAM、自由工件和 V2.8.7 双臂控制器虚拟机。[RTX 相机进程](../examples/isaac_rgbd.py)单独持有暂停的 USD 场景。每次采集时，[桥接程序](../examples/native_bridge.py)从 `isaac.sock` 读取一次当前状态，计算相机位姿，再把测量值交给 `vision.sock`。本次请求的所有相机共享同一 `step_id`。渲染和推理期间物理仿真继续步进。

## 1. 准备独立场景目录

从仓库根目录开始，按照 [Ubuntu 环境准备](../docs/setup.zh-CN.md#快速复现)用 `runtime/prepare.py --model both` 准备固件和两套模型，另备好[原厂夹爪网格](../docs/grippers.zh-CN.md#复现原厂四连杆夹爪)。物理进程应能从 PATH 找到 `qemu-system-aarch64`。导出使用普通 Python 环境。物理进程以写入方式打开 `trace.jsonl`，每轮请选择新目录。

```bash
export SIM="$PWD"
export RUN="$SIM/results/live"
export DAM_XML="$SIM/runtime/build/DAM_TRON2A/xml/robot.xml"
export TRON2_CAMERA_BUNDLE=nominal
python -m pip install -e '.[mujoco]' usd-core scipy pillow
mkdir -p "$SIM/results"
mkdir -m 700 "$RUN"
cp "$DAM_XML" "$RUN/dam.xml"
cp examples/native_bridge.py "$RUN/"
python -m examples.export_isaac_oem --dam-xml "$DAM_XML" --out "$RUN/robot.usdc"
python -m examples.isaac_shuffle "$RUN" --seed 27
python - <<'PY'
import json, os
from pathlib import Path
from tron2_sim.oem_camera import camera_profile
from tron2_sim.oem_gripper import load_oem_model

profile = camera_profile(load_oem_model(cameras=True))
Path(os.environ["RUN"], "camera_profile.json").write_text(json.dumps(profile))
print(profile["source"], list(profile["cameras"]))
PY
python -m unittest discover -s tests -p test_isaac_rgbd.py -v
```

导出前将 `TRON2_DACH_MESHES` 指向 [LimX DACH 网格目录](https://github.com/limxdynamics/tron2-robot-description/tree/0b68a827353edadec31fcbc06a6c731310654a45/tron2a/DACH_TRON2A/meshes)，即可使用原厂腕部机身和支架。Fast-RUA 主机应使用相同的 DAM、网格和标定。修改标定后请一同重新导出 `robot.usdc` 和 `camera_profile.json`。USD 已包含机身和支架，Isaac 主机无需另装 STL。

要使用实测标定，请在导出前把上面的 `nominal` 换成私有 `calibration_bundle.json` 的绝对路径，检查输出为 `deployment_bundle`。名义配置显示 `simulation_defaults`，使用原厂 15° 安装角和近似内参。相机配置和原始标定请保存在本地。测试覆盖投影、编码、曝光步号、私有字段和相机正运动学，依赖缺失时会跳过对应的可选项。

[场景生成脚本](../examples/isaac_shuffle.py)将侧桌桌面与桌腿一起平移，保持柜体和 500 g 工件的初始位置。对比实验可复用种子，省略种子会重新采样桌子位置。在启动两个进程之前统一生成一次资产。更换布局后需要重启两个进程。

## 2. 同机启动两个 Kit 进程

将 `ISAAC_PYTHON` 设为已安装 Isaac Sim 5.1、SciPy 和 Pillow 的 Python 可执行文件绝对路径。打开**两个终端**，分别从仓库根目录执行下列命令。示例选择 GPU 0，显存充足时两个进程可共用同一张卡。

```bash
export SIM="$PWD"
export RUN="$SIM/results/live"
export TRON2_ISAAC_GPU=0
export TRON2_RUNTIME="$SIM/runtime"
export PYTHONPATH="$SIM${PYTHONPATH:+:$PYTHONPATH}"
cd "$RUN"
```

在**终端 A** 启动相机进程，等待 `RTX RGB-D ready`。

```bash
"$ISAAC_PYTHON" -u "$SIM/examples/isaac_rgbd.py" --gpu "$TRON2_ISAAC_GPU"
```

在**终端 B** 启动 CPU PhysX，等待 `READY`。保留默认的 `vision.sock`、`isaac.sock` 文件名，桥接程序在同一目录内连接它们。虚拟机池会自行启动控制器客体。

```bash
"$ISAAC_PYTHON" -u "$SIM/examples/isaac_full.py"
```

每个物理步对应 1 ms 仿真时间。服务端根据反馈施加双臂控制器指令、底盘与夹指驱动力，关闭渲染后推进 PhysX。每 40 步写一条私有评测记录。控制器或渲染负载较高时，实际耗时会增加。未收到新命令时，物理进程默认等待 240 秒。推理较长时，可在启动物理进程前调大 `TRON2_IDLE_S`。相机进程用 USD 关节坐标系重建当前姿态，时间线步长为零。它不会读取轨迹文件或写入物理场景。

## 3. 从客户端采集

在**第三个终端**用已安装 NumPy 和 SciPy 的普通 Python，从仓库根目录执行。以下连通性测试只打印图像尺寸和曝光步号。

```bash
cd results/live
python - <<'PY'
import json, subprocess, sys

request = {"op": "capture", "names": ["head", "left_wrist", "right_wrist"]}
raw = subprocess.check_output(
    [sys.executable, "-u", "native_bridge.py"],
    input=(json.dumps(request) + "\n").encode(),
)
reply = json.loads(raw)
if "error" in reply:
    raise RuntimeError(reply["error"])
assert not {"puck", "score", "contacts", "pad_forces_n"} & reply.keys()
assert set(reply["frames"]) == set(request["names"])
for name, frame in reply["frames"].items():
    assert frame["rgb"] and frame["depth"]
    print(reply["step_id"], name, frame["w"], frame["h"])
PY
```

持续调用时，在场景目录执行 `python -u native_bridge.py`，每条请求和回复各占一行 JSON。异机客户端可通过 `ssh -T` 在仿真主机的同一目录执行该命令，两个 Unix 套接字都留在仿真主机。每次可以只请求一台或两台相机。桥接程序还支持 `state`、`drive`、`move`、`gripper` 和 `wait`，参数见[物理服务说明](isaac-full.zh-CN.md)。

每帧包括 Base64 编码的 JPEG 彩图 `rgb`、灰度 PNG 深度图 `depth`（无符号 16 位，单位毫米，零表示无效）、尺寸 `w,h`、矫正内参 `K` 和从相机到世界的变换 `T`。OpenCV 光学轴依次指向右、下、前方。RTX `distance_to_image_plane` 输出沿光轴的 Z 深度。程序先扩大居中渲染范围，再按最近像素取样，处理不同横纵焦距和主点偏移。头部近裁剪为 60 mm，以避开相机外壳，双腕为 5 mm，三路远裁剪均为 10 m。

**评测数据须隔离。** 原始套接字、场景资产、标定、日志和轨迹仅供仿真主机上的可信进程使用。相机进程需要工件变换来渲染画面。策略只接收桥接后的观测，其中不包含工件位姿、专属于目标的接触力和接触计数，也不包含评分。夹指总载荷来自所有接触，不能据此判断接触了哪种物体。不要把随机种子或桌子位置作为策略输入。

实验结束后，由可信进程在仿真主机的场景目录执行以下命令停止物理服务，再到终端 A 按 Ctrl+C 关闭相机。

```bash
python -c 'from native_bridge import exchange; print(exchange("isaac.sock", {"op": "stop"}))'
```

## 离线检查相机光心

在原始场景目录保留完整的 trace.jsonl，用导出环境从仓库根目录执行。该检查按 40 毫秒采样计算三路光心到柜门三根横梁、两根立柱及三个铰链的最小有符号距离。负值表示光心位于几何体内部。正值无法排除相机外壳、其他机器人部位或采样间隙发生碰撞。

```bash
python -m examples.isaac_optical_clearance "$RUN/trace.jsonl" --profile "$RUN/camera_profile.json" --cabinet "$RUN/cabinet.usdc" --dam-xml "$DAM_XML" > "$RUN/optical.json"
```

## 柜内取件放桌实测

### 单句视觉定位与搬放

[整机记录](artifacts/dam-isaac/single-task-visual.json)保留了逐动作对照和五轮高层控制。[Fast-RUA](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/visual-grounding.md#中文) 只在首次曝光后接收一句任务与三路原图，返回工件选点、目的地和操作计划。执行器通过后续 RGB-D 与本体反馈计算抓姿、底盘路径和松爪条件。在最后一轮，500 克工件抬升最高 35.3 毫米，脱离夹爪后在桌面稳定 1.145 秒。完整任务只验证了一个桌位。

在采集结束后，将同轮的 `trace.jsonl` 和 `cabinet.usdc` 放到含 `events.json` 与 `frames/` 的本地目录。在仓库根目录执行以下命令，使用独立的 USD 射线与深度比对，分开统计模型原始选点与视觉估计。只在离线评分时使用工件位姿。深度容差为 2 毫米，物理记录每 40 毫秒采样。

```bash
python validation/isaac_visual_audit.py results/grounded \
  --cabinet results/grounded/cabinet.usdc --out results/grounded/visual-audit.json
```

### Fast-RUA 单句指令实验

装上两套 LimX D405 机身和支架后，[500 克工件复测](artifacts/dam-isaac/single-task-d405.json)的**最大抬升为 0 毫米**。15 组曝光中，双腕均未被相机外壳遮挡。[模型的 14 次决策](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/single-task-d405.json)中有 12 次设置夹爪开度，两次像素选点分别落在柜内导轨和背板上，均被运动检查拦截。模型没有发出底盘指令。

[此前三轮实验](artifacts/dam-isaac/single-task.json)沿用此前的开门柜、500 克工件、桌位与相机标定。**三轮均未夹住工件**，模型没有发出底盘指令，三次最高抬升均为 0 毫米。可对照[单句任务与输入设置](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/single-task.md#中文)和[模型原始回复](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/single-task-run.json)。

[物理评测](isaac-full.zh-CN.md#如何判分)分别记录左右手两指与工件的连续接触时间，任一只手都可以完成取件。桥接程序不把特定工件的接触信息、位姿或评分交给策略。

### 之前有几何引导的搬放实验

在 Isaac Sim 5.1 中，移动双臂 TRON2 用左夹爪从已开门的柜子中取出 **500 克金属工件**，放到生成场景时随机摆放的侧桌。Mani-Sim 运行原厂 V2.8.7 双臂控制器，闭环控制轮组、升降柱和夹指。PhysX 每 1 毫秒推进一次整机和自由工件的运动。

1. 按[实时 RGB-D 指南](#1-准备独立场景目录)导出场景并启动物理和 RTX 相机进程。复现实测需指定真机标定包，省略 `--seed` 可重新采样桌位。
2. 在 [Fast-RUA 仓库](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/native-cabinet.md#中文)启动 `native_cabinet`。头部和双腕相机在同一物理步曝光，策略读不到仿真中的工件位姿、桌子坐标和评分。
3. 按[放置判据](isaac-full.zh-CN.md)核对 `trace.jsonl` 的 `score.success`。工件须夹持出柜、脱离双指，并在桌内稳定至少 0.5 秒。

[第四轮实测记录](artifacts/dam-isaac/native-cabinet.json)显示工件最高升起 **36.2 毫米**，落稳后距最近桌边 **66.3 毫米**，结束时已连续稳定 **1.108 秒**。前三轮调试未完成任务。四轮沿用同一随机布局，头部固定，夹指用滑动关节近似。每 40 毫秒采样的左腕光心到柜门构件最小距离为 101.8 毫米，这项检查未覆盖相机外壳或采样间隙。
