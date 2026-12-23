# 在 Isaac Lab 共享世界中单独复位一台 TRON2

2026 年 12 月 23 日，在一台 Ubuntu RTX 5080 主机上，用一个 Kit 进程、一个 `SimulationContext` 和一个批量 `Articulation` 运行多台 DACH。成功运行中，指定其中一台复位时，其余机器人的七项状态读数均未变化。重新激活控制器期间，其他控制器保持原回合并继续交换状态。

这个实验测量固定基座、关节状态、独立手指驱动和原厂控制器的隔离。场景中没有桌面、任务物体、相机和奖励。[RoboDojo 两轮抓取](https://github.com/zengxiong111/tron2-fast-rua/blob/tron2/TURNS.zh-CN.md)单独在一个带视觉的环境中完成。这里的并行数不能用于推算视觉训练吞吐。

```mermaid
flowchart TB
    P["一个 Isaac Lab 世界 · 1 ms 物理步"] --> R["批量读取 DACH 关节状态"]
    R --> C{"本行控制器是否就绪"}
    C -->|已就绪| A["独立 QEMU 电机连接<br/>交换反馈并计算力矩"]
    C -->|复位或等待握手| B["本行清空旧目标<br/>受控轴保持初态并输出零力矩"]
    A --> W["合并各行力矩与手指目标"]
    B --> W
    W --> S["统一写入并步进一次"]
    S --> P
    A -->|指令过期| F["仅隔离故障行"]
    F -->|显式复位| B
```

**推荐配置**　保留原始 300 Hz 镜像时，通过整套检查的最大规模是 8 路。16 路在单虚拟 CPU、目标 60 Hz 的三次试验中通过两次，另一次在启动阶段超时。原始镜像在 16 路上曾通过复位瞬间的隔离检查，但有其他行在等待重连期间超时，不能算全程通过。

## 单环境复位与故障恢复

| 记录 | 台数 | 复位编号 | 全局物理步 | 写入与读回 | 控制器重新握手 | 终局双臂最大偏差 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [原厂与延迟注入](artifacts/shared-lab-20261223/shared2.json) | 2 | 0 | 6,314 | 0.616 ms | 6.221 s | 0.00000345 rad |
| [原厂](artifacts/shared-lab-20261223/stock4.json) | 4 | 3 | 2,539 | 0.746 ms | 8.144 s | 0.00000345 rad |
| [原厂](artifacts/shared-lab-20261223/stock8.json) | 8 | 7 | 2,019 | 1.626 ms | 8.959 s | 0.00000345 rad |
| [原厂插件，目标 60 Hz](artifacts/shared-lab-20261223/stock16-60hz-single.json) | 16 | 15 | 4,871 | 1.701 ms | 18.864 s | 0.00000345 rad |
| [原厂插件，目标 60 Hz](artifacts/shared-lab-20261223/stock16-60hz-row6-retry.json) | 16 | 6 | 5,222 | 1.184 ms | 18.890 s | 0.00000345 rad |
| [测试力矩](artifacts/shared-lab-20261223/shared4.json) | 4 | 1 | 200 | 1.395 ms | 无控制器 | 不适用 |
| [测试力矩](artifacts/shared-lab-20261223/shared8.json) | 8 | 3 | 200 | 0.485 ms | 无控制器 | 不适用 |
| [测试力矩](artifacts/shared-lab-20261223/shared16.json) | 16 | 15 | 200 | 1.904 ms | 无控制器 | 不适用 |

**计时口径**　每行是一次运行。编号从 0 开始。物理步长为 1 ms，全局物理步包含等待激活期间的步进。写入与读回从调用复位到获取新快照，原厂组还包含排队提交。控制器的 `setup_s` 从启动该行复位算到后台握手完成，包含与前一列重叠的时间，不含下一物理步采纳新指令的等待。两列不可相加。原厂控制器在这些运行中均未达到 2 秒的候选目标。单次观测不能给出 P50、P95 或长期可靠性。

**延迟故障**　双路试验先正常复位 0 号，再将它的一次真实电机交换推迟 350 ms。250 ms 指令过期保护触发后，只有 0 号进入故障状态。在注入到检出期间，1 号推进 50 步并新增 15 次交换。0 号重新握手耗时 18.029 s，代次从 1 经正常复位变为 2，再经故障恢复变为 3。1 号保持原回合和第 1 代，步数从注入前的 1,302 增至恢复后的 4,939。表中双路的终局误差取自恢复后。

## 16 路原厂控制器

[60 Hz、单虚拟 CPU 实测](artifacts/shared-lab-20261223/stock16-60hz-single.json)在第 2,982 步复位 15 号。其余 15 路每路继续推进 1,891 步，各自至少新增 489 次交换，回合编号不变。15 号代次从 1 增至 2 并完成 40 个就绪步。两个检查时刻所有就绪行的最大指令年龄为 106.63 ms。16 份客体日志均显示 `update_rate: 60.00`，这里指配置的目标值，未测得每个插件都能维持该频率。

[60 Hz、6 号复测](artifacts/shared-lab-20261223/stock16-60hz-row6-retry.json)在第 3,322 步复位 6 号。其他 15 路各推进 1,902 步，每路至少新增 481 次交换。启动时允许单次握手重试，但实际重试列表为空。此次通过不能归因于自动重试。恢复逻辑通过[注入首次握手超时的回归测试](../tests/test_lab_shared.py)验证。两次成功的复位行不同，样本不足以估计成功率。

### 未通过的运行

[首次运行](artifacts/shared-lab-20261223/stock16-first.json)在复位前由 13 号报告指令过期。[限制 Kit 线程后的运行](artifacts/shared-lab-20261223/stock16-threads.json)在第 833 步由 11 号报告指令过期，当时仍有 10 路在启动。两次都保留原始失败记录。仅凭这两次错误无法断定瓶颈发生在某一个 CPU、客体或仿真线程。

[第三次运行](artifacts/shared-lab-20261223/stock16-batched.json)把并发握手数限制为 4，常规电机通信仍逐行独立进行。第 2,074 步时 3 号指令过期，另有 9 路就绪、6 路在启动。三次均未到达指定的复位步骤。单行指令过期会使本次验收失败，程序不会延长 250 ms 阈值或将重试计为原始成功。

[第四次运行](artifacts/shared-lab-20261223/stock16-single.json)给每台客体分配 1 个虚拟 CPU，同时握手仍为 4 路。12 路已经就绪，第 6,110 步时 13 号在激活阶段收到耗时 316.65 ms 的电机回复，触发通信保护。运行结束时已无残留的测试客体。

[第五次运行](artifacts/shared-lab-20261223/stock16-pinned.json)把 16 台单虚拟 CPU 客体分别绑定到逻辑 CPU 4 至 19，三路同时握手。第 7,585 步 7 号的电机指令过期。仅绑定 CPU 和减少握手并发未能解决该配置下的超时。以上五次的目标频率均为 300 Hz。

[60 Hz、双虚拟 CPU 对照](artifacts/shared-lab-20261223/stock16-60hz.json)保留 4 路握手上限，移除 CPU 绑定。第 2,081 步时 3 号指令过期，未到达复位步骤。这一组的降频和并发配置仍出现超时。

[恢复到 300 Hz 的同配置对照](artifacts/shared-lab-20261223/stock16-300hz-single.json)同样使用每台 1 个虚拟 CPU、6 台并发引导、8 路并发握手。第 2,866 步时，8 号在创建首个回合前收到 325.06 ms 的迟到回复。测试按超时退出。这组频率对照不足以证明因果关系。

[300 Hz、允许首轮握手恢复](artifacts/shared-lab-20261223/stock16-300hz-retry.json)启动时 16 路均成功，未触发重试。第 3,451 步复位 15 号，写入与读回耗时 1.417 ms，其他行的七项变化均为零。第 3,617 步 15 号尚在重连，10 号已执行 409 步，此时触发过期保护。该行已经拥有活动回合，未被自动重启。本次记为失败。

[60 Hz、改为复位 6 号](artifacts/shared-lab-20261223/stock16-60hz-row6.json)沿用曾通过的单虚拟 CPU 配置。第 2,429 步，8 号在首次握手中收到耗时 296.38 ms 的回复。尚未进入指定复位阶段，不能据此判定 6 号复位有问题。这次和复位 15 号的成功记录使用相同资源配置，结果显示启动存在波动。

## 隔离如何验证

1. [批量场景与复位](../tron2_sim/backends/lab_shared.py)将固定基座按 3 m 间距放置，并用仿真器返回的基座位置复核。手臂和头部关闭隐式位置与速度增益。手指由宿主单独给目标。
2. [物理循环](../examples/verify_isaac_lab_shared.py)每步写入一次、步进一次、更新一次。检查零增益关节的力矩缓冲区以及两根手指的位置目标。力矩取自执行器缓冲区。每次复位先验证旧状态有运动，再改变指定行的两肘初态、清空该行的手指状态及指令。仅初始化场景时调用全局复位。
3. 在同一物理步内，对比 Lab 位置、速度、三个控制目标和 PhysX 独立读回的位置与速度。指定行必须达到新初态，其他行每项的最大绝对变化必须严格为 0。控制器启动期间保持未就绪行的受控关节静止，其他行继续步进。
4. [SharedWorld](../tron2_sim/shared_world.py)为每行保留独立电机连接。只有被复位行的回合编号和代次允许改变。其他行的步数增量必须等于宿主经过的步数，交换次数必须增长。终局偏差取最后一个快照中所有机器人的 14 个手臂关节与各自初态之差的最大绝对值，无法说明中间过程的最大误差。头部不计入该误差，手指由宿主控制。日志中的 `max_joint_change_after_reset` 记录所有关节经过步进后的变化，不能用作复位瞬间的串扰量。
5. [离线复核](../tests/test_lab_shared_records.py)重读随仓库保存的日志，对照基座、目标初态、控制器代次、交换和时钟，并验证阶段边界指令年龄不超过 250 ms。[负例测试](../tests/test_lab_shared.py)会改坏状态和回合信息来检查拒绝逻辑。

## 复现

沿用[单机环境](isaac-robodojo.zh-CN.md)与[控制器准备步骤](../README.zh-CN.md)。实测为 Ubuntu 24.04.5、i5-14600KF、20 个可用逻辑 CPU、约 46 GiB 内存、Isaac Sim 5.1.0.0、Isaac Lab 2.3.0 源码（Python 包 0.47.2）、PyTorch 2.7.0+cu128。物理计算使用 CPU PhysX，关闭相机。原厂组每行使用独立的 V2.8.7 ARM64 QEMU TCG 客体，默认分配两个虚拟 CPU 和 1,200 MB 内存，每批冷启动两台。表中握手时间不含首次引导。

从仓库根目录运行，每次使用空闲的输出路径。仅复核已存记录时，运行第一行即可。下面 2、4、8 路使用默认的 300 Hz 镜像和每台 2 个虚拟 CPU。

```bash
python -m unittest discover -s tests -p 'test_lab_shared*.py'
export TRON2_RUNTIME="$PWD/runtime"
python -m examples.verify_isaac_lab_shared --num-envs 2 --stock --inject-timeout --out results/shared2
for n in 4 8; do
  python -m examples.verify_isaac_lab_shared --num-envs "$n" --reset-env "$((n-1))" --stock --out "results/stock$n"
done
for pair in 4:1 8:3 16:15; do
  python -m examples.verify_isaac_lab_shared --num-envs "${pair%:*}" --reset-env "${pair#*:}" --steps 100 --out "results/shared${pair%:*}"
done
```

16 路的失败对照中，前两次保留每台 2 个虚拟 CPU 并一次启动全部控制器握手，第二次开始限制 Kit 和数值计算库线程。第三次开始加握手并发上限，第四次开始将每台改为 1 个虚拟 CPU。第五次还设置了 Linux 客体 CPU 亲和性。以下参数是该机的配置，要求进程可以使用第 4 至 19 号逻辑 CPU，系统安装了 `taskset`。这只限制各自的客体进程组，不独占这些 CPU。

```bash
HIL_VM_CPUS=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PXR_WORK_THREAD_LIMIT=2 \
  python -m examples.verify_isaac_lab_shared --num-envs 16 --reset-env 15 --stock \
  --kit-threads 2 --activation-parallelism 3 --boot-parallelism 6 --guest-cpu-start 4 \
  --out results/stock16-pinned
```

`--boot-parallelism` 限制同时引导的系统数。`--activation-parallelism` 在各行后台线程中限制同时激活的插件数。排队只影响待激活行。初始化阶段的总等待预算按握手批次数计算，每个客体握手的超时仍为 90 s。电机命令的有效期始终为 250 ms。

### 原始 300 Hz 镜像与启动恢复

可选参数 `--retry-handshake` 只对第 1 代、尚无回合编号、已执行步数为零的握手回复超时生效。先记录当时所有行的状态，再重新启动该行，每行至多一次。首轮激活后、常规复位时或再次故障时不自动尝试。任何运行中的指令过期均按故障处理。删除此参数可以复现直接退出的检查方式。

```bash
HIL_VM_CPUS=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PXR_WORK_THREAD_LIMIT=2 \
  python -m examples.verify_isaac_lab_shared --num-envs 16 --reset-env 15 --stock \
  --kit-threads 2 --activation-parallelism 8 --boot-parallelism 6 --retry-handshake \
  --out results/stock16-300hz
```

### 独立的 60 Hz 对照镜像

只在新的输出目录复制 [mini.yaml](../runtime/mini.yaml) 的配置变更。以下命令适用于本仓库生成的未压缩、无 CRC 的 newc 归档，等长替换并核对原配置。本机原始归档的 SHA-256 为 `bcc829fed519be87a79b0658c394715b135eb0dc027f32cefac0e3ea3fc5affb`，对照归档为 `ca0b50bd21e5b94c5b58944869a9ec42f315ebf7bfa0d7cc9dc24169ad35b288`。两个镜像中 `libtron2_manipulation_arm.so` 的 SHA-256 都是 `9c5f86a40788e415128f38ce05d5873f0280c6d9bfa0f9bfb8664dd866f33b1c`。改变管理器的目标更新频率可能改变控制动态，因此单独报告。物理步保持 1 ms。

```bash
python - <<'PYTHON'
from pathlib import Path
from shutil import copy2

src, dst = Path("runtime"), Path("results/run60")
old = (src / "mini.yaml").read_bytes()
new = old.replace(b"update_rate: 300.0", b"update_rate: 60.00")
data = (src / "build/vm.cpio").read_bytes()
if not data.startswith(b"070701") or data.count(old) != 1 or new == old or len(old) != len(new):
    raise ValueError("unexpected CPIO or controller configuration")
dst.mkdir(parents=True, exist_ok=False)
(dst / "build").mkdir()
copy2(src / "run_vm.sh", dst)
(dst / "build/Image").symlink_to((src / "build/Image").resolve(strict=True))
(dst / "build/vm.cpio").write_bytes(data.replace(old, new))
PYTHON
HIL_VM_CPUS=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PXR_WORK_THREAD_LIMIT=2 \
  python -m examples.verify_isaac_lab_shared --num-envs 16 --reset-env 15 --stock \
  --kit-threads 2 --activation-parallelism 8 --boot-parallelism 6 \
  --runtime results/run60 --xml runtime/build/model/xml/robot.xml --out results/stock16-60hz
```

复测 6 号时，将 `--reset-env 15` 改成 `--reset-env 6`，分别不加和加上 `--retry-handshake`，每次使用不同输出目录。若要复现 60 Hz 双虚拟 CPU 未通过的对照，使用 `HIL_VM_CPUS=2` 和 `--activation-parallelism 4`，并更换输出目录。

## 已知限制

MJCF 导入器仍报告 `SdfCopySpec / Invalid empty path` 和材质路径警告。验证只覆盖物理与控制，未检查渲染材质。测试过程中发现早期异常退出可能遗留独立进程组中的 QEMU。Linux 池启动器已让计时器和客体留在同一进程组。在 5080 主机上分别实测主动中止与宿主管道关闭，两种情况均释放了两个转发端口。
