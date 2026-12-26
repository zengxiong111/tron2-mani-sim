# TRON2 抓取与训练接入实测

验证环境为 Apple Silicon、16 GiB 内存、Python 3.12、MuJoCo 3.3.7、QEMU HVF 和 V2.8.7 Arm 插件。基础版本为 `7054ce5`。本页记录第一轮本机验证，外部场景接口用 CPU PyTorch 张量测试。后续的 [Ubuntu 与 RTX 5080 实测](isaac-robodojo.zh-CN.md)已在 Kit 启动原生 Isaac Lab 和 RoboDojo General Pickup。两轮均未运行 SAM3、Fast-RUA 模型或训练。

## 复现路径

在仓库根目录进入已装好本项目和 MuJoCo 的环境，按 [准备步骤](../README.zh-CN.md) 生成 DACH 资产和原厂镜像。Apple Silicon 设置 `USE_HVF=1`，ARM64 Linux 有 KVM 时使用 `USE_KVM=1`。渲染需要可用的 GL 上下文。Isaac Lab 适配器只在实例化时引入 PyTorch。CPU 张量测试需要另装 PyTorch，真实宿主使用其 Isaac Lab 环境中的版本。

```bash
export USE_HVF=1
python -m examples.contact_pickup
python -m examples.agent_wait --mode continuous --wait-s .5 5 15 --repeat 1 --out results/p0/wait-continuous
python -m examples.agent_wait --mode realtime --wait-s .5 5 15 --repeat 1 --out results/p0/wait-realtime
python -m examples.tron2_pickup --obstruct --rgbd --out results/p1/integrated
python -m examples.rgbd_benchmark --process
python -m examples.replay_pickup --out results/p1/replay
python -m examples.replay_pickup --mode continuous --out results/p1/continuous
python -m examples.replay_pickup --standby --fixed-only --repeat 9 --out results/p1/standby
python -m examples.shared_world_benchmark --steps 500
python -m examples.shared_mujoco --sizes 4 8 --inject-timeout --out results/p1/shared-live
python -m examples.shared_mujoco --sizes 16 --boot-parallelism 1 --inject-timeout --out results/p1/shared-live
TRON2_LIVE=1 python -m unittest discover -s tests -v
```

本机启用 `TRON2_LIVE=1` 后 137 项测试全部通过。只装 NumPy 的最小环境通过 98 项，按条件跳过 39 项。默认单测不启动虚拟机。与外部部署有关的接口仍需按本文末尾的检查项在目标环境复测。脚本会更新所选输出目录下的同名报告，保留历史结果时请指定新的 `--out`。本次的[测量摘要和分环境记录](artifacts/pickup-20261223/)保存在仓库内。详细轨迹、图像和运行日志由上述命令生成在本机 `results/` 目录中。

## P0 单场景闭环

| 任务 | 交付和本次观测 |
| --- | --- |
| 1. 原生 Isaac Lab | [IsaacLabAdapter](../tron2_sim/adapters/isaac_lab.py) 处理 14 臂轴、可选头部、关节别名、方向、限位交集及非连续 `env_ids`。CPU 张量回归验证重复写入、关节覆盖、夹爪和复位隔离。 |
| 2. 推理等待 | [HostTiming](../tron2_sim/timing.py) 在 1 ms 物理步长下独立调度观测和渲染。25 Hz 每 40 步采样一次，ServoJ 由原厂运行时按墙钟 40 Hz 发布。两种模式各测 0.5、5、15 秒，6 次等待均保持反馈并完成后续双肘动作，最大漂移 0.000266 rad。 |
| 3. 接触和后撤 | [整机脚本](../examples/tron2_pickup.py) 在预检后把活动挡板放入路径，检测到约 33.9 N 的接触后上报并撤走挡板。ServoJ 约 1.02 秒确认停止，后撤和再次提起均到位。持续卡死由未确认停止的保护回归覆盖。 |
| 4. 物理夹持 | 左手以平行夹爪替换固定手部，保留 0.53 kg 总质量，物体为自由刚体。带相机及挡板时抬高 17.04 cm，干扰物升高小于 0.001 mm，释放后回到桌面。独立[夹爪试验](../examples/contact_pickup.py)还覆盖空抓、平移、降低力限后滑移和掉落。 |
| 5. 轨迹预检 | [路径校验](../tron2_sim/path_validation.py)解析检查腕部及 Hermite 段内极值，按时间和角度共同限制碰撞采样间隔。测试覆盖静止对侧臂、穿桌、双臂互碰和合法边界。 |

**任务边界**　脚本使用预先对准的抓取位姿，目标位于打开的指间。目标和干扰物的真值只供宿主诊断与判定。提起后、主动释放前，以目标升高至少 10 cm、干扰物未达到 10 cm、双指仍接触目标且稳定持物计算本地奖励。原厂 Arm 负责左右臂，手指使用单独驱动。触觉估计依赖模拟压力和接触点相对速度，实机是否具有相同传感器尚未确认。挡板力、夹持力和示例运动限制均为仿真试验参数。

**时钟和恢复**　`HostTiming.wait` 接收后台 Future 和宿主步进函数。`realtime` 限制推进速度，`continuous` 沿用宿主节拍。独立后端已有墙钟节拍，外部场景可以在等待时更快或更慢。两者均继续物理反馈，禁用 `lockstep`。原厂 Move 无可靠停止确认，受阻或超时后必须重置。ServoJ 会向当前实测位置发布保持目标，要求新的电机参考、实测位置和低速同时稳定。默认 3 秒墙钟内无法确认就进入 `reset_required`。确认后的状态为 `retreat_required`，必须再步进并取新观测。提交同组后撤时指定 `retreat_from=stop.action_id`、`observed=fresh` 和有效校验器。后撤成功才开放普通动作。运行时验证路径和状态，后撤方向、撤离距离及重试预算由任务规划器选择。示例只重试一次。

**规划范围**　DACH 的默认腕部约束采用 `|pitch| + |roll| ≤ π/2 − 0.03`，可通过 `WristLimit` 更换。启用 `acceleration_limits` 和 `jerk_limits` 时，校验包括首尾保持处的导数连续性。示例采用 `JointTrajectory.rest_to_rest` 和 3 rad/s²、10 rad/s³ 的测试上限。抓取后调用 `attach` 按观测位姿附着物体，只放行指定手指接触，桌面支撑压缩容差为 0.5 mm。重规划前调用 `update_scene`，释放后调用 `release`。动态障碍可传 `predict_obstacles(t)` 给出世界系几何位置和 wxyz 四元数。碰撞检查为离散采样，默认最大间隔 10 ms 和每关节 0.01 rad。载荷按刚性随动估计，仍需监测实际滑移和跟踪误差。

## P1 观测、复位与并行

### 6. 三路同步 RGB-D

[MuJoCoRGBD](../tron2_sim/observation.py) 在物理线程复制曝光状态和手指读数。后台 GL 在同一份快照上计算关节、双 TCP 和相机位姿，再渲染三路 RGB 与光轴 Z 深度。深度单位为米，像素中心从 (0, 0) 开始，相机朝向为右、下、前。`T_world_camera` 从光学系变换到世界系。采集时间使用仿真时钟。跨回合丢弃旧 `episode_id` 的结果。

[标记试验](../examples/rgbd_benchmark.py)用原模型头部 D455 和两台假设安装位、垂直视场 60° 的 D405。在 640×480 下从 RGB 提取同一标记像素，再使用实测深度反投影。静止一组、运动五组，三路最大误差分别为 1.10 和 1.55 mm，曝光快照与宿主 TCP 位置、关节和仿真时刻差为 0。运动由重力补偿下的初速产生，结果只衡量仿真同步。Mac GL 报告缺少 ARB_clip_control，深度精度可能受限。

整机另测 320×240 的异步采集。每 40 步请求一次，消费了 54 组，繁忙时跳过 155 次，回合结束时尚有一次请求未消费。当前配置不能持续输出墙钟 25 Hz。三路数据用于同步验证，脚本没有使用视觉识别选取目标。整机示例未加载独立的头部控制插件，持物等待时实测头部俯仰约 1.047 rad，接入视觉任务前还需明确头部保持策略。

### 7. 同一静止初态复现

[复现实验](../examples/replay_pickup.py)每组用种子 42 采样物体偏移、质量、摩擦、照明和相机视场。初始化时固定机器人并让物体稳定 0.4 仿真秒，测得速度不超过 1e-6 后保存。每次复位从序列化的 [MuJoCoInitialState](../tron2_sim/initial_state.py) 重建，清理手指反馈历史和上一个回合的任务记录，重新校验实测数据、控制器就绪状态、参考角和回合代号。应使用同一编译资产和对应任务版本，不能把该接口用于运动中间状态或在渲染过程中修改共享模型。

每种模式前 8 次保持 0.5 秒等待，后 8 次循环采用 0.5、5、15 秒。期间仿真持续步进。对每次回放在前 3.2 仿真秒按相同的 40 ms 时点与首轮对齐，计算双臂关节最大绝对差和目标物体位置最大欧氏距离。等待开始后的高度变化单独记录。该对照包含原厂异步发布、调度和接触求解的共同影响，部分测试与其他基准共享宿主资源。

| 模式 | 等待组 | 实际初态最大误差 | 最大臂轴差 | 最大物体位置差 | 奖励为 1 |
| --- | --- | ---: | ---: | ---: | ---: |
| [realtime](artifacts/pickup-20261223/replay.json) | 固定 | 0 | 0.0509 rad | 30.65 mm | 8/8 |
| realtime | 变时长 | 0 | 0.0509 rad | 31.20 mm | 8/8 |
| [continuous](artifacts/pickup-20261223/continuous.json) | 固定 | 0 | 0.0421 rad | 25.12 mm | 8/8 |
| continuous | 变时长 | 0 | 0.0377 rad | 22.45 mm | 8/8 |

两种模式使用相同的初态 ID，各 16 次都通过。每种模式内有两次 15 秒等待。此时 `realtime` 实际推进 12.77～14.65 仿真秒，目标下降 0.65～0.70 mm。`continuous` 推进 35.32～44.73 仿真秒，下降 1.10～1.31 mm。等待期间的高度变化包含手臂跟踪和指间相对滑动。奖励相同仍可伴随轨迹差异。样本是预先对准的固定脚本，无法据此推断模型成功率或 GRPO 有效组比例。

### 8. 共享世界和单环境复位

[SharedWorld](../tron2_sim/shared_world.py) 为每行分配独立的 VM 租约和通信线程。单行同时最多一个在途请求，超时和过期命令只隔离该行。宿主批量读取、写入力矩并统一推进一次。激活和故障行收到零力矩，宿主必须把这些行保持在静止初态。单行复位要同时调用场景侧的物体与传感器复位，并通过 `clear_cache(env_id)` 清除该行缓存。每次从 `world.runtime(env_id)` 重新获取运行时。

[MuJoCo 实验](../examples/shared_mujoco.py)使用同一 MjModel、同一 MjData 中的多台 DACH，先保持 500 个物理步，再复位第 0 行，随后在第 1 行的一次真实 socket 交换前额外等待 350 ms。该行触发过期保护并重启，其他行继续工作。下面的 RTF 只覆盖保持阶段，未包含启动、复位、渲染和抓取。16 路限制为一次只引导一台 VM，以降低内存峰值。

| QEMU 数 | 保持阶段 RTF | 最低交换频率 | 第 1 行超时期间第 0 行推进步数 | 单行复位与重连 |
| ---: | ---: | ---: | ---: | --- |
| 4 | 1.000 | 246.0 Hz | 265 | 通过 |
| 8 | 0.800 | 198.3 Hz | 157 | 通过 |
| 16 | 0.265 | 141.4 Hz | 42 | 通过 |

[CPU 张量回环](../examples/shared_world_benchmark.py)另测慢响应、断连、命令停更、恢复及夹爪写入隔离，使用控制器替身。这两组结果不能外推为 Kit 性能或每小时可用训练样本数。

### 9. 热复位

| 方案 | 切换样本数 | 前台 P50 / P95 | 含 0.4 仿真秒稳定期的 P50 / P95 |
| --- | ---: | ---: | ---: |
| 一台常驻 VM，重启插件 | 15 | 2.611 / 2.670 s | 3.022 / 3.139 s |
| 两台常驻 VM，交替预热 | 8 | 0.00193 / 0.01255 s | 0.402 / 0.624 s |

两种方案均为 `realtime`，不含首次引导和首轮激活。一台 VM 的计时从旧会话断开到新会话就绪，包含场景复位和读回。两台 VM 的 [StandbyReset](../tron2_sim/standby.py) 在当前回放时，把同一静止初态的独立反馈副本持续送到下一台 VM。切换前结束旧动作、重建场景、比对实测位置与新电机参考，并刷新 FK 和时间原点。后台激活 P50 / P95 仍需 2.591 / 2.655 s。预热方案用额外 VM 换取前台等待缩短，适用于已知静止初态，若上轮过短仍会等待。9 次抓取均成功，8 次切换含稳定期均在 2 秒以内。

## 外部宿主的复测范围

单环境使用 [Isaac Lab 物理循环](../examples/embedded_isaac_lab.py)或 [RoboDojo 物理循环](https://github.com/zengxiong111/tron2-robodojo/blob/1f6d61923937f459c030ac0102b8f81108301fe8/tron2_robodojo/robodojo_control.py)。后者的 `env.sim_step()` 已包含场景写入、物理步进和反馈更新。每步只能由一个循环负责。两种宿主均要求受控轴关闭隐式 PD 增益，手指单独驱动。

[第二轮实测](isaac-robodojo.zh-CN.md)覆盖固定基座、双臂往返、预对准抓取、目标判分与同一布局复测。之后在两个独立仓库中补测了[固定相机与 SAM3](https://github.com/zengxiong111/tron2-robodojo/blob/tron2/VISION.zh-CN.md)和[同回合模型决策与推理等待](https://github.com/zengxiong111/tron2-fast-rua/blob/tron2/VISION.zh-CN.md)。受阻恢复和共享世界单行复位在该 RoboDojo 场景下仍需单独验证。

[两轮抓取](https://github.com/zengxiong111/tron2-fast-rua/blob/tron2/TURNS.zh-CN.md)已在同一回合分两次决定闭爪与抬升。[共享世界单行复位](isaac-lab-shared.zh-CN.md)另用独立的 DACH 机器人阵列验证，不含桌面物体和相机。
