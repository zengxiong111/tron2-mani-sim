# 四连杆夹爪与 RGB-D 标定

[English](grippers.md) · **简体中文** · [返回首页](../README.zh-CN.md)

## 复现原厂四连杆夹爪

[原厂模型](../tron2_sim/oem_gripper.py)沿用 [Fast-RUA-TRON2 67b8b5f](https://github.com/bcTiann/Fast-RUA-TRON2/tree/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0) 的碰撞预演几何。加载时检查清单、`robot_grasper.xml` 和全部 40 个 STL 的 SHA-256。网格单独准备。已有完整的 `runtime/build/oem/DACH_TRON2A` 目录时，可跳过下面的仓库克隆、下载与环境变量设置。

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

[示例](../examples/oem_gripper.py)输出双臂在五档开度下的指尖、抓取点和刚性网格间隙。六章提示词使用 30 mm，旧版 v1 用 `--offset-mm 42`。从闭合到全开，刚性间隙约为 7.79 到 78.04 mm，不能直接作为编码器读数或夹持判断。

此入口按关节位置复现联动，不启动虚拟机，不模拟软指或夹持力。可用 `load_oem_model(cameras=True, tabletop=True)` 添加三路相机与固定色块。RoboDojo 拾取任务使用独立的平行滑块夹具。

### 头部与双腕相机

需要 D405 原厂外观时，在仓库根目录准备下列模型。已有对应版本时只需设置两个环境变量。

```bash
git clone https://github.com/limxdynamics/tron2-robot-description.git ../tron2-robot-description
git -C ../tron2-robot-description checkout 0b68a827353edadec31fcbc06a6c731310654a45
export DAM_XML="$PWD/../tron2-robot-description/tron2a/DAM_TRON2A/xml/robot.xml"
export TRON2_DACH_MESHES="$PWD/../tron2-robot-description/tron2a/DACH_TRON2A/meshes"
```

[LimX 原厂夹爪 URDF](https://github.com/limxdynamics/tron2-robot-description/tree/0b68a827353edadec31fcbc06a6c731310654a45/tron2a/DACH_TRON2A) 用 `wrist_roll_L_Link_cam.STL` 和 `wrist_roll_R_Link_cam.STL` 表示含 D405 的手腕。[加载器](../tron2_sim/oem_wrist.py)校验文件后只取出机身和支架。支架保留原厂腕系位置，机身按各自实测光学外参安装，颜色和镜片作示意。两腕图像保留原始朝向。机身和支架沿用[部署端碰撞盒](https://github.com/bcTiann/Fast-RUA-TRON2/blob/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0/harness/src/rua_harness/real/tron2/self_collision.py#L121-L145)，尺寸分别为 42 × 42 × 23 毫米和 104.5 × 45 × 14.1 毫米，原厂腕部质量保持不变。

将 `TRON2_DACH_MESHES` 指向原厂 `tron2a/DACH_TRON2A/meshes`，或使用同一份仓库中的 `DAM_XML`。自动查找时两份相机网格都缺失，外观会退回碰撞盒。只找到一侧、校验失败或显式指定的目录无效时会停止构建。

三路 RGB-D 使用[真机标定包格式](https://github.com/bcTiann/Fast-RUA-TRON2/blob/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0/harness/src/rua_harness/real/tron2/calibration.py)。将 `TRON2_CAMERA_BUNDLE` 指向 `calibration_bundle.json`，并保留同目录的原始内外参 JSON。标定文件不随仓库分发。自动查找顺序为显式配置、下方默认路径、`~/.local/share/tron2/active/sp_vision/data/final_calibration_20261209/calibration_bundle.json`。找不到自动路径时使用名义参数。显式指定无效文件会报错。设置 `TRON2_CAMERA_BUNDLE=nominal` 可使用标称 15° 安装角和近似光学参数。

`head`、`left_wrist`、`right_wrist` 对应头部俯仰连杆和两侧腕部滚转连杆。按曝光时的关节反馈及标定补偿计算光学位姿。图像采用去畸变后的彩色相机内参，深度沿相机 Z 轴，单位为米。OpenCV 光学坐标为右、下、前。DAM 仿真沿用 DACH 上半身安装关系，移动时用当前 `base_Link` 变换。此配置不代表另一台机器已做实测标定。

```bash
export TRON2_CAMERA_BUNDLE="$HOME/tron2_camera_calibration/sp_vision/data/final_calibration_20261209/calibration_bundle.json"
python -c 'from tron2_sim.oem_gripper import load_oem_model; from tron2_sim.oem_camera import camera_profile; print(camera_profile(load_oem_model(cameras=True)))'
```

## 原厂夹爪动力学抓取

[动力学场景](../tron2_sim/oem_dynamics.py)固定底座和头部，保留四连杆约束，红色方块具有自由关节。[OEMRuntime](../tron2_sim/oem_runtime.py) 在 QEMU 中运行原厂 V2.8.7 Arm 插件。物理线程按 1 ms 仿真步施加双臂力矩和夹爪驱动力矩，在感知过程中持续交换反馈。原厂固件控制手臂，夹爪速度、力矩上限和接触参数由仿真器设定。

准备上文网格，并按[快速复现](setup.zh-CN.md#快速复现)执行到 `runtime/prepare.py`。虚拟机池自行启动客体。Apple Silicon 上请先执行 `export USE_HVF=1`。

```bash
TRON2_RUN_OEM_VM=1 python -m unittest discover -s tests -p 'test_oem*.py' -v
```

视觉抓取、开爪对照与搬运放置见 [Fast-RUA Harness 说明](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/setup.zh-CN.md#原厂控制器闭环抓取)。`OEMRuntime.snapshot()` 中的目标位姿和专用接触力仅供评测使用，不传入模型。已有的平行夹爪实验保持独立。

## 与真机对照观测

[只读转换](../tron2_sim/deployment.py)采用 [Fast-RUA-TRON2 67b8b5f](https://github.com/bcTiann/Fast-RUA-TRON2/tree/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0) 的约定。下面的输入应来自同一采样时刻。基座位置用米，四元数顺序为 WXYZ。

```python
from tron2_sim.deployment import parallel_grip, pose_matrix, sdk_grasp_point

T_world_base = pose_matrix([*base_xyz, *base_wxyz])
head = observation.camera_in_base("head", T_world_base)
point_base_m = head.to_world((u, v))
grasp_base_m = sdk_grasp_point(left_ee_pose, offset_mm=30)
feedback = parallel_grip(sliders_m, requested_opening=0)
```

- [相机](../tron2_sim/observation.py)按 `head / left_wrist / right_wrist` 读取 `d455_depth / d405_left / d405_right`。返回帧的 `to_world` 和 `to_pixel` 使用 `base_Link`。单个外置相机可用 `frame.in_base(T_world_base)`，保留相机身份。原图与内参共享，腕部安装仍是示意值。
- `left_ee_pose` 是控制器在基座系下的左臂 SDK TCP 七元组。抓取点沿其局部 −Z 偏移，六章提示词为 30 mm，默认 v1 为 42 mm。不能把偏移再加到仿真 `grip_tcp` 上。平行夹爪沿局部 X 轴闭合，真机夹爪沿局部 Y 轴闭合，迁移轨迹前需重新规划。
- `parallel_grip` 只读取 80 mm 夹具的两指行程和最后一次显式开度请求。0 表示闭合，1 表示全开。请求全开时 `holding=False`，其余情况为 `None`。它不改变驱动、触觉估计或任务得分，也不模拟真机的速度和力度档位。
