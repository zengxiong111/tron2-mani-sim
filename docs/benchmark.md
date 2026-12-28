# Benchmark integration

**English** · [简体中文](benchmark.zh-CN.md) · [Project home](../README.md)

## Benchmark API

If the controller guest already runs on a separate terminal or computer, install the client into an existing benchmark environment:

```bash
python -m pip install "tron2-mani-sim @ git+https://github.com/zengxiong111/tron2-mani-sim.git@v0.2.0"
```

The repository checkout supplies the guest build and launcher. Use the `main` checkout and the [OEM setup](grippers.md) for the four-bar preview.

After starting the guest and a simulation plant with `--serve`, a benchmark may submit joint and Cartesian goals:

```python
from tron2_sim import ControllerClient

controller = ControllerClient()
controller.wait_ready(timeout=30)
goal = [0.0] * 14
goal[3], goal[10] = -0.22, -0.19
response = controller.move_j(goal, duration=2.0)
print(response)  # official controller service acceptance
```

All Move calls return the official controller's service response. Keep exchanging state in parallel and use [measured feedback](controller.md#deciding-when-an-action-is-complete) to determine completion. The guest checks joint targets against official URDF limits and the controller applies its own constraints.

### Motion interfaces

| Python method | Payload and semantics |
| --- | --- |
| `move_j(positions, duration, target_group=2)` | 7 or 14 arm joint angles, radians |
| `move_p(poses, duration, target_group=2)` | Cartesian endpoint planning |
| `move_l(poses, duration, target_group=2)` | Cartesian straight-path planning |
| `move_l_waypoints(waypoints)` | Multiple Cartesian waypoints with timing and blending radius |
| `servo_j(positions, target_group=2)` | Stream joint-space servo targets |
| `servo_p(poses, target_group=2)` | Stream Cartesian servo targets |
| `get_joint_state()` | Latest 16-channel simulator feedback |
| `get_ee_pose()` | Measured controller FK, shape (2,7), in the `base_Link` frame |

Cartesian poses use `[x,y,z,qw,qx,qy,qz]` in the `base_Link` frame with distances in metres and scalar-first quaternion order. Flatten dual-arm targets left then right. For a single arm use its seven values and the corresponding group. Consult the official [V2.8.7 SDK guide](https://www.limxdynamics.com/en/documents/856848486581276672).

```python
# Start from a reachable, settled pose. Keep the motor stream active during planning.
poses = controller.get_ee_pose()
left = poses[0].copy()
left[0] += 0.02
controller.move_l(left, duration=1.0, target_group=0)
```

To construct multiple MoveL waypoints, use `tron2_sim.motion.cartesian_waypoint` with exactly one positive timing field (`execution_duration`, `execution_speed`, or `execution_acc`), and the desired `blending_radius`. A single waypoint can also be requested with `move_l(left, target_group=0, speed=0.04)` or `move_l(left, target_group=0, acceleration=0.2)`. See [the motion suite](../examples/motion_suite.py).

### Simulation-time Servo and VM pool

Run from the repository root after preparing the model and guest. For an older image, move `runtime/build/guest` to a backup directory and rebuild with `python runtime/prepare.py --part arm --firmware <archive>`. The pool starts QEMU itself. It inherits `USE_HVF=1` on Apple Silicon or `USE_KVM=1` on ARM64 Linux.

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

**Timing.** `env.run_servo` drives the physics loop on the calling thread. A separate thread publishes at a wall-clock cadence (`rate=40` Hz by default). Ramp and hold duration follow completed simulation steps. Slow physics increases elapsed wall time. The wall timeout defaults to 60 seconds. ServoJ interpolates joint angles linearly. ServoP uses linear positions and shortest-arc quaternion SLERP. Flatten two poses to 14 values. Use `clock="wall"` or `python -m examples.motion_suite --backend mujoco --servo-clock wall` for comparison. Standalone loops can call `loop.run_servo(controller, ...)` directly. Move planning and the internal Arm update clock remain under firmware control.

**Isolation.** Acquisition starts a fresh episode. Each `env.reset()` disconnects the motor stream, replaces the guest MROS agent, official controller and gateway, and resets the caller's plant including mobile commands. The bridge holds physics at time zero until it receives fresh commands and FK, confirms Servo readiness and checks the initial reference. The return value is the initial `JointState`. Use the new `env.controller` and `env.loop` after each reset. The pooled gateway rejects expired sessions. Calling `plant.reset()` alone resets only the physics side.

**Concurrency.** Each worker needs a separate plant and an exclusive `with pool.acquire(plant, timeout=60) as env` lease. Finish all leases before closing the pool. While connected, keep calling `env.loop.tick()` and issue blocking Move requests in another thread. Idle guests need no feedback. The launcher's `HIL_VM_TIMEOUT` applies to the entire guest lifetime (default 1800 s). Set it appropriately for longer runs. The parallel example uses separate MuJoCo plants. Drive Isaac Sim on its own simulation thread. See the [live benchmark](../examples/pool_benchmark.py) and [measurements](../validation/README.md#simulation-time-servo-and-vm-pool).

### Measured actions and agent waits

Use the episode runtime for measured completion, cancellation and stale observation checks. Keep
the physics thread ticking while the agent reasons. A caller on a different thread can block in
`handle.result(timeout=...)`. A caller timeout leaves the motion running. The execution budgets
belong to `CompletionPolicy`.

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

* Use `env.execute_trajectory(trajectory)` for a blocking standalone call with a `JointTrajectory`.
  `submit_move_j`, `submit_move_p` and `submit_move_l` take a target and keyword arguments
  `duration`, `target_group`, `policy` and `observed`. A single slot covers both arms. Concurrent
  submissions raise `BUSY`. Use only one command source in a session.
* `ResetSpec` takes 14 arm angles and optional two head angles. Only zero initial speeds are
  supported. The host owns task randomization and uses the seed. Invalid input is checked before
  teardown. After `env.reset(initial=...)`, fetch the new runtime, controller and loop. An older
  handle terminates with `reset`. Pass the input snapshot as `observed` to reject late decisions.
  Setting `max_observation_age_s` on acquire or attach makes the snapshot mandatory.
* `hold()` checks for an idle session. Keep driving the loop to maintain control.
  `inference_failed(exc)` gates new requests until `resume()` or reset. The world, gravity and
  contacts continue during inference. `pause_physics=True` raises `UnsupportedClockMode`.
* A measured `reached` result requires fresh samples within tolerance for 0.4 simulated seconds
  and controlled speeds below 0.03 rad/s. Defaults are 0.03 rad for joint targets, 0.002 rad for
  the MoveJ reference, and 12 mm plus 0.10 rad for each Cartesian arm. `get_joint_sample()` and
  `get_ee_sample()` expose independent counters and host receipt times. Only the benchmark can
  judge task success. A host can supply contact evidence via `report_blocked(action_id, reason)`.
  A timeout or obstruction on a stock Move requires reset. A confirmed ServoJ stop enters
  `retreat_required`. Submit a same-group path with a fresh post-stop observation,
  `retreat_from=result.action_id` and a path validator. Replan only after the retreat reaches
  its target. An unconfirmed stop requires reset. A controller fault ends the episode.
  Release its lease and acquire another. Never replay outstanding actions automatically.
* ServoJ uses one clock for both arms. Times start at zero and increase strictly. Supplying knot
  velocities enables cubic Hermite sampling. Position and available speed limits include interior
  extrema. The start must match within 0.02 rad. Pass `path_validator` for coupled wrist and
  collision checks, and `require_path_validator=True` to make it mandatory. A missed waypoint or
  excessive step can require retiming. `cancel(handle.action_id)` requests a measured hold for
  ServoJ. Wait for `cancelled` before replanning. Stock Move cancellation returns `UNSUPPORTED`.

### Embed in an existing simulator

```python
from tron2_sim import MuJoCoAdapter, VMPool

adapter = MuJoCoAdapter(model, data)  # initialized by the host
with VMPool() as pool, pool.attach(adapter) as session:
    session.begin_episode()           # activate at the current stationary pose
    while not host.done():
        session.before_step(sim_time_s=data.time)
        host.step_once()              # exactly one 1 ms host step
        frame = session.after_step(sim_time_s=data.time)
    session.end_episode()
```

Run `python -m examples.embedded_mujoco --fixed-head` or
`"$ISAAC_PYTHON" -m examples.embedded_isaac --fixed-head` for a DACH host with welded head joints.
Without the flag the example keeps both physical head channels. The Arm plugin does not stabilize the head.

The host owns pacing, grippers, task objects, resets and shutdown. The callbacks never step the
world. Set `name_map={protocol_name: host_name}` to rename joints. Keep the two grippers separate
from the 16 motor channels (left 7, right 7, head 2). Only a model missing **both** head joints
may opt into `fixed_head=(pitch, yaw)`. MuJoCo requires direct unit-gain torque motors. For Isaac
use `IsaacAdapter(articulation, dt=.001, limits=torque_pairs, joint_limits=position_pairs)` with
a metre-scale stage, a NumPy articulation and zero implicit gains on the controlled joints.
The host sets other efforts first. Kit 5.1 clears unselected efforts during indexed writes, so
the adapter merges the host's current values for that instance. This example uses one DACH instance per World.
For multiple instances and selective resets, see the [shared Isaac Lab trials](../validation/isaac-lab-shared.zh-CN.md).

See the complete [MuJoCo](../examples/embedded_mujoco.py) and [Isaac](../examples/embedded_isaac.py)
hosts, [agent waits](../examples/agent_wait.py), [trajectory and cancellation](../examples/trajectory_servo_j.py),
[reset benchmark](../examples/reset_benchmark.py) and [Ubuntu measurements](../validation/parallel_ubuntu.md).

Run model inference on a separate thread. Refresh observations before submitting the next action,
exclude `controller_fault` from task reward statistics and use object state to score the task
separately from `MotionResult.reached`. The examples simulate inference delays with timers.
The [short trials](../validation/parallel_ubuntu.md#recorded-runs) reached four MuJoCo workers and
two independent Isaac processes on the Ubuntu test machine. They do not establish a sustained
worker count, Fast-RUA or PyRUA training throughput, or grasp success.

### RGB capture without waiting on the physics thread

Create [MuJoCoCamera](../tron2_sim/camera.py) on the physics thread before leasing a guest.
Its GL owner uses a private `MjData` and accepts one snapshot at a time. Keep the model read-only.
Set `process=True` to spawn a dedicated interpreter with its own model copy. Use a guarded main
entry point for that mode. It costs extra memory. The default uses a dedicated thread.
Keep `observed` with the returned image and discard earlier pairs at reset.

```python
from tron2_sim import MuJoCoCamera, VMPool

with MuJoCoCamera(plant.model) as rgb, VMPool() as pool, pool.acquire(plant) as env:
    observed = env.runtime.snapshot()
    image = rgb.try_capture(plant.data)
    while not image.done():
        env.loop.tick()
    pixels = image.result()
    # Pass pixels and observed to inference and keep the physics loop running.
```

A busy camera returns `None` on another capture request. In standalone mode a delayed exchange
can advance at most 12 physics steps. Excess wall time is counted in
`env.loop.discarded_wall_steps * plant.dt` and expires immediately. Only completed steps advance
the simulation clock. Embedded hosts still own their step schedule.

```bash
# Set USE_HVF=1 on Apple Silicon or MUJOCO_GL=egl for headless MuJoCo on Ubuntu.
python -m examples.parallel_benchmark --backend mujoco --matrix agent_wait --render --render-process --episodes-per-worker 5

# Short four-worker trial on one Ubuntu GPU
"$ISAAC_PYTHON" -m examples.parallel_benchmark --backend isaac --matrix scaling --workers 4 \
  --gpu-ids 0 --kit-startup serial --isaac-reset soft --warmup 0 --episodes-per-worker 2 --repeats 1
```

The Isaac benchmark initializes one Kit at a time by default and starts all guests together.
Its fixed-base DACH workers reset scene objects without restarting an active World. Use
`--kit-startup parallel` and `--isaac-reset hard` to test the alternatives. Standalone plants
still use a full reset by default. Two subsequent four-worker trials completed 16/16 control episodes.
See the [render and startup trials](../validation/render_startup.md).

### Servo streaming

For a separate external client, this low-level example uses wall time. Use a persistent connection and confirm completion of any prior Move from measured state. Move has priority over Servo in the original plugin.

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

Servo calls acknowledge publication into the official MROS topic. Use measured state to assess motion. The guest runs only the Arm plugin, so ServoJ uses its 7/14 arm channels and the firmware-configured filter; the two head channels remain in motor feedback. The external SDK's 16-channel ServoJ and head-motion service require a head controller. The official SDK recommends 300 Hz; the live example was verified at 40 Hz command publication, subject to host timing.

### Custom physics loop

For a custom benchmark scene, use the motor bridge directly. Supply the following data in `tron2_sim.NAMES` order in radians, rad/s, rad/s², and N·m. The [torque calculation](controller.md#one-pass-through-the-motor-loop) takes an array of 16 motor limit pairs and returns one torque per axis.

```python
from tron2_sim import MotorBridge

def run_scene(plant, should_stop, steps_due):
    # plant.state() returns a JointState. plant.limits has shape (16, 2).
    with MotorBridge() as bridge:
        while not should_stop():
            command = bridge.exchange(plant.state()).command
            if command is None:
                continue  # Send the initial pose again until the plugin responds.
            for _ in range(steps_due()):
                state = plant.state()
                tau = command.effort(state.positions, state.velocities, plant.limits)
                plant.step(tau, [0.0] * 16)  # 16 motor torques, no external load
```

The benchmark supplies `should_stop()` and a scheduler `steps_due()` that returns the number of physics steps to advance. For the built-in pacing and catch-up limit, use [SimulationLoop](../tron2_sim/runner.py) directly. To select alternate host ports, set `HIL_STATE_PORT` and `HIL_CONTROL_PORT` when launching `runtime/run_vm.sh` and pass the corresponding ports to `MotorBridge` and `ControllerClient`.

See [the repeated-goal example](../examples/sequence.py) for an end-to-end custom benchmark loop.

```bash
# Start a fresh guest first.
python -m examples.sequence --backend mujoco --out results/mujoco-sequence.json
```

## Pickup and training examples

**Pickup and training integration.** See the [P0 and P1 validation report (Chinese)](../validation/pickup.zh-CN.md).
After preparing the DACH model and guest, run `python -m examples.tron2_pickup --obstruct` for physical contact, a verified stop, a retreat and a lift. Add `--rgbd` for synchronized head and wrist cameras. For a host-provided scene, see the [Isaac Lab loop](../examples/embedded_isaac_lab.py). The [RTX 5080 report](../validation/isaac-robodojo.zh-CN.md) covers the standalone Lab test, both arms in General Pickup and a scripted scissors grasp on the original layout.

**Related repositories.** The [RoboDojo fork](https://github.com/zengxiong111/tron2-robodojo/tree/tron2) owns the TRON2 scene, gripper fixture and task scoring. The [Fast-RUA fork](https://github.com/zengxiong111/tron2-fast-rua/tree/main) runs the pickup through a native stateful environment and records the reward. Use `main` for Mani-Sim and Fast-RUA, and `tron2` for RoboDojo.

The [fixed-camera report](https://github.com/zengxiong111/tron2-robodojo/blob/tron2/VISION.zh-CN.md) includes raw RGB-D frames and SAM3 localization. The [model trials](https://github.com/zengxiong111/tron2-fast-rua/blob/main/VISION.zh-CN.md) pair Fast-RUA-4B-SFT decisions with the executed commands and official rewards. The gripper starts aligned with the scissors and the lift path is fixed.

The [two-turn pickup trials](https://github.com/zengxiong111/tron2-fast-rua/blob/main/TURNS.zh-CN.md) use finger geometry to check the close decision, then request another decision from a fresh frame before lifting. The [shared Isaac Lab world](../validation/isaac-lab-shared.zh-CN.md) separately tests a selective DACH reset and controller fault recovery while other robots continue stepping.
