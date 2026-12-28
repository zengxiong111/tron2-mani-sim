# 接入评测与训练环境

[English](benchmark.md) · **简体中文** · [返回首页](../README.zh-CN.md)

## Benchmark API

控制器虚拟机在另一终端或计算机上运行时，可将客户端装到已有的基准测试环境。以下示例安装 v0.2.0 客户端。要使用本文的原厂夹爪预演，请从 `main` 分支按[夹爪说明](grippers.zh-CN.md)安装。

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

Move 返回控制器的服务响应。执行期间要保持电机通信，并根据[实测反馈](controller.zh-CN.md#benchmark-如何判断到位)判断到位。虚拟机先按原厂 URDF 限位检查关节目标，控制器再施加自身约束。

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

多路点 MoveL 使用 `tron2_sim.motion.cartesian_waypoint`。在 `execution_duration`、`execution_speed` 和 `execution_acc` 中选择一个正值，并设置 `blending_radius`。单路点也可用 `move_l(left, target_group=0, speed=0.04)` 或 `move_l(left, target_group=0, acceleration=0.2)`。完整示例见[运动测试](../examples/motion_suite.py)。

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
- **并行运行**　每个工作线程持有独立的 MuJoCo plant，使用 `with pool.acquire(plant, timeout=60) as env` 独占一个客体。池满后排队。提前结束一轮时可直接退出该上下文。所有任务退出后再关闭池。运行期间需持续调用 `env.loop.tick()`，耗时的 Move 请求放到后台线程。池的空闲客体不需要发送反馈。启动器的 `HIL_VM_TIMEOUT` 限制整台客体的寿命，默认 1800 秒，长任务请相应设置。Isaac Sim 应在自己的仿真线程管理 World。[Ubuntu 短测](../validation/parallel_ubuntu.md#recorded-runs)采用每个 worker 独立的 Kit 进程和虚拟机。

运行 `python -m examples.pool_benchmark` 可以复测 [时序和吞吐量](../validation/README.md#simulation-time-servo-and-vm-pool)，逐帧轨迹和指标写入 `results/pool-benchmark/`。`VMPool(reuse=False)` 会为每轮独立启动和关闭虚拟机，便于对照。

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
本示例在每个 World 中接入一个固定式 DACH 实例。多实例联机运行与独立复位见 [Isaac Lab 共享世界实测](../validation/isaac-lab-shared.zh-CN.md)。

完整示例见 [MuJoCo 外部场景](../examples/embedded_mujoco.py)、[Isaac 外部场景](../examples/embedded_isaac.py)、
[推理等待](../examples/agent_wait.py)、[轨迹和取消](../examples/trajectory_servo_j.py)、[交替复位](../examples/reset_benchmark.py)
及 [Ubuntu 并行实测](../validation/parallel_ubuntu.md)。

将模型推理放在独立线程。每次重新观察后再提交动作，把 `controller_fault` 从训练奖励统计中单独剔除。
用 `MotionResult.reached` 和宿主的物体状态分别判断机械臂到位与任务完成。示例中的等待由计时器模拟，
没有加载 Fast-RUA 或 PyRUA 模型，也没有测量抓取成功率。

在 Ubuntu 上用单个 RTX 5080 做的首轮短测中，MuJoCo 的 4 个 worker 完成 8/8 回合，Isaac 的 2 个
独立进程完成 4/4 回合。样本量不足以推荐并发数。两种后端的复位记录、渲染时的轨迹拒绝和未完成的长测见
[验证报告](../validation/parallel_ubuntu.md#recorded-runs)。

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
后续四路短测两批共完成 16/16 个控制回合。详见[启动与渲染实测](../validation/render_startup.md)。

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

自定义场景可以直接使用电机桥。位置、速度、加速度和力矩按 `tron2_sim.NAMES` 排序，单位依次为 rad、rad/s、rad/s² 和 N·m。[力矩计算](controller.zh-CN.md#一轮电机闭环)接收 16 对电机限值并返回每个轴的力矩。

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

评测程序提供 `should_stop()` 和返回本轮物理步数的 `steps_due()`。也可直接用 [SimulationLoop](../tron2_sim/runner.py) 管理节拍和追赶步数。更换端口时，在启动 `runtime/run_vm.sh` 时设置 `HIL_STATE_PORT` 和 `HIL_CONTROL_PORT`，并将相应端口传给 `MotorBridge` 和 `ControllerClient`。

[多目标示例](../examples/sequence.py)展示了完整的评测循环。

```bash
# 先启动新的虚拟机。
python -m examples.sequence --backend mujoco --out results/mujoco-sequence.json
```

## 抓取与训练示例

**抓取与训练接入**　见 [P0、P1 实测与复现](../validation/pickup.zh-CN.md)。准备好 DACH 模型和原厂镜像后，可用 `python -m examples.tron2_pickup --obstruct` 运行接触、停止确认、后撤和提起。加 `--rgbd` 可同时采集三路 RGB-D。[RTX 5080 实测](../validation/isaac-robodojo.zh-CN.md)提供 Isaac Lab 双臂测试、RoboDojo 官方剪刀场景的脚本抓取和复现命令。

**跨仓库使用**　本仓库负责控制器与仿真适配。[TRON2 RoboDojo](https://github.com/zengxiong111/tron2-robodojo/blob/tron2/TRON2.zh-CN.md)负责场景、夹爪和任务判分。[TRON2 Fast-RUA](https://github.com/zengxiong111/tron2-fast-rua/blob/main/TRON2.zh-CN.md)通过原生环境接口提交动作并记录奖励。Mani-Sim 与 Fast-RUA 使用 `main` 分支，RoboDojo 使用 `tron2` 分支。

[固定相机与 SAM3 记录](https://github.com/zengxiong111/tron2-robodojo/blob/tron2/VISION.zh-CN.md)提供 RGB-D 原始帧和深度检查。[模型与延迟实测](https://github.com/zengxiong111/tron2-fast-rua/blob/main/VISION.zh-CN.md)展示 Fast-RUA-4B-SFT 如何在预对准的布局中选择闭爪或保持开爪，包含两种指令的原始输出和官方判分。

[两轮抓取实测](https://github.com/zengxiong111/tron2-fast-rua/blob/main/TURNS.zh-CN.md)结合深度和指间几何判断是否闭爪，再用新画面与夹指行程决定是否抬升。另在 [Isaac Lab 共享世界](../validation/isaac-lab-shared.zh-CN.md)中验证了指定机器人单独复位、其他环境持续步进和延迟故障恢复。
