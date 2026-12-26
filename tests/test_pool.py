"""Offline regressions for trajectory clocks and guest isolation."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
import os
from pathlib import Path
import socket
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, Mock, patch

import numpy as np

from tron2_sim import ControllerClient, EESample, JointState, MotorBridge, SimulationLoop, VMPool
from tron2_sim import motion, protocol
from tron2_sim.pool import _VM
from tron2_sim.runner import _trajectory


class ServoTests(unittest.TestCase):
    def test_trajectory(self):
        start = [0.] * 14
        target = [1.] * 14
        sample = _trajectory("servo_j", start, target, 2)
        np.testing.assert_allclose(sample(0.25), 0.25)
        a = [0, 0, 0, 1, 0, 0, 0]
        b = [1, 0, 0, 0, 0, 0, 1]
        # Rotate one arm, use antipodal representations of the same pose for the other.
        q = _trajectory("servo_p", a + a, b + [-x for x in a], 2)(0.25)
        np.testing.assert_allclose(q[:7], [0.25, 0, 0, np.cos(np.pi / 8), 0, 0, np.sin(np.pi / 8)])
        np.testing.assert_allclose(q[7:], a)
        for op, group in (("servo_l", 2), ("servo_p", 0), ("servo_j", 3)):
            with self.assertRaises(ValueError):
                _trajectory(op, start, target, group)

    def test_sim_clock_uses_only_completed_steps(self):
        plant = SimpleNamespace(time=5.)
        loop = SimulationLoop(plant, None)
        frames = []
        event = threading.Event()

        def send(values, target_group):
            frames.append(values[0])
            event.set()
            return True

        def tick():
            # Synchronize without assuming a particular thread scheduling latency.
            self.assertTrue(event.wait(1))
            event.clear()
            plant.time = 5. + min(3, len(frames)) * 0.25

        loop.tick = tick
        controller = Mock()
        controller.servo_stream.return_value = nullcontext(SimpleNamespace(servo_j=send))
        result = loop.run_servo(controller, "servo_j", [0.] * 7, [1.] * 7, 0,
                                duration=0.5, hold=0.25, rate=60, timeout=2)
        self.assertEqual(result["clock"], "sim")
        self.assertEqual(frames[0], 0)
        self.assertIn(0.5, frames)
        self.assertEqual(frames[-2:], [1, 1])

    def test_validation_timeout_and_abort(self):
        loop = SimulationLoop(SimpleNamespace(time=0.), None)
        c = Mock()
        c.servo_stream.return_value = nullcontext(Mock())
        args = (c, "servo_j", [0.] * 14, [1.] * 14)
        for kw in ({"duration": 0}, {"hold": -1}, {"rate": np.nan}, {"timeout": 0}, {"clock": "bad"}):
            with self.assertRaises(ValueError):
                loop.run_servo(*args, **kw)
        c.servo_stream.assert_not_called()
        loop.tick = lambda: time.sleep(.001)
        with self.assertRaises(TimeoutError):
            loop.run_servo(*args, timeout=.03)
        stats = loop.run_servo(*args, duration=.01, hold=0, clock="wall", timeout=1)
        self.assertEqual(stats["sim_s"], 0)
        loop.tick = Mock(side_effect=ValueError("physics failed"))
        with self.assertRaisesRegex(ValueError, "physics failed"):
            loop.run_servo(*args, rate=0.1)


class PoolTests(unittest.TestCase):
    def test_optional_guest_cpu_affinity(self):
        self.assertIsNone(VMPool()._workers[0].host_cpu)
        with patch.object(os, "sched_getaffinity", return_value={3, 5}, create=True):
            for cpus in ((3,), (3, 3), (3, 4), (3, 5.0), (3, True)):
                with self.subTest(cpus=cpus), self.assertRaisesRegex(ValueError, "Linux CPU"):
                    VMPool(2, guest_cpu_ids=cpus)
            pool = VMPool(2, guest_cpu_ids=(5, 3))
            self.assertEqual([vm.host_cpu for vm in pool._workers], [5, 3])
            with patch("tron2_sim.pool.subprocess.Popen", side_effect=OSError("test")) as launch:
                with self.assertRaisesRegex(OSError, "test"):
                    pool._workers[1].start()
                self.assertEqual(launch.call_args.args[0], ["taskset", "--cpu-list", "3", "bash", "run_vm.sh"])

    def test_pool_handshake(self):
        for greeting in (b"RDY1", b"BAD1"):
            sock = Mock()
            sock.recv.side_effect = [greeting, bytes(range(16))]
            with patch.object(socket, "create_connection", return_value=sock):
                if greeting == b"RDY1":
                    with MotorBridge(pool_timeout=10) as bridge:
                        self.assertEqual(bridge.session, bytes(range(16)).hex())
                        sock.settimeout.assert_called_with(1)
                else:
                    with self.assertRaisesRegex(RuntimeError, "handshake"):
                        MotorBridge(pool_timeout=10)
            sock.sendall.assert_called_once_with(b"RUN1")
            sock.close.assert_called_once()

    def test_session_bound_requests(self):
        with patch.dict("sys.modules", {"mros_io": protocol, "motion": motion}):
            from runtime.control_server import ControlServer
        server = SimpleNamespace(session="fresh")
        for request in ({"op": "servo_j"}, {"op": "move_j", "session": "expired"}):
            with self.assertRaisesRegex(RuntimeError, "expired"):
                ControlServer.dispatch(server, request)
        sock = MagicMock()
        sock.__enter__.return_value = sock
        stream = sock.makefile.return_value
        stream.__enter__.return_value = stream
        stream.readline.return_value = b'{"ok":true,"published":true}\n'
        with patch.object(socket, "create_connection", return_value=sock):
            client = ControllerClient(session="fresh")
            client.status()
            client.servo_j([0.] * 14)
            client.servo_p([0, 0, 0, 1, 0, 0, 0], 1)
        self.assertEqual(sock.sendall.call_count, 3)
        for call in sock.sendall.call_args_list:
            self.assertIn(b'"session": "fresh"', call.args[0])

    def test_lease_reset_and_recovery(self):
        plant = Mock()
        plant.state.return_value = JointState(*[np.zeros(16) for _ in range(4)])
        feedback = SimpleNamespace(receive_count=16, pose_count=4, reply_ms=0., command=SimpleNamespace(positions=np.zeros(16)))
        bridges = [Mock(session=str(i)) for i in range(4)]
        for bridge in bridges:
            bridge.exchange.return_value = feedback
        bridges[2].exchange.side_effect = OSError("guest died")
        with (patch.object(_VM, "start"), patch.object(_VM, "stop") as stop,
              patch.object(_VM, "abort") as abort, patch.object(_VM, "port", 1234, create=True),
              patch.object(_VM, "control_port", 1235, create=True),
              patch("tron2_sim.pool.MotorBridge", side_effect=bridges),
              patch.object(ControllerClient, "get_ee_sample", return_value=EESample(
                  4, time.monotonic_ns(), ((0, 0, 0, 1, 0, 0, 0),) * 2)),
              patch.object(ControllerClient, "status", return_value=dict(ready=True, servo_ready=True))):
            with VMPool(1) as pool:
                with pool.acquire(plant) as env:
                    with self.assertRaises(TimeoutError), pool.acquire(plant, timeout=0):
                        pass
                    previous = env.loop
                    previous.steps = 100
                    self.assertIs(env.reset(), plant.state.return_value)
                    self.assertEqual(env.controller.session, "1")
                    self.assertIsNot(previous, env.loop)
                    self.assertEqual(env.loop.steps, 0)
                    self.assertIsNone(env.loop.first_wall)
                    plant.step.assert_not_called()
                with self.assertRaises(RuntimeError):
                    env.reset()
                with self.assertRaises(OSError), pool.acquire(plant):
                    pass
                abort.assert_called_once()
                with pool.acquire(plant, timeout=0) as recovered:
                    self.assertEqual(recovered.controller.session, "3")
            stop.assert_called_once()
            self.assertEqual(plant.reset.call_count, 4)
            for bridge in bridges:
                bridge.close.assert_called_once()

    def test_invalid_pool_and_partial_boot(self):
        for size in (0, -1, 1.5, True):
            with self.assertRaises(ValueError):
                VMPool(size)
        with (patch.object(_VM, "start", side_effect=RuntimeError("boot")),
              patch.object(_VM, "stop") as stop):
            with self.assertRaisesRegex(RuntimeError, "boot"), VMPool(2):
                pass
            self.assertEqual(stop.call_count, 2)

    @unittest.skipUnless(os.getenv("TRON2_LIVE") == "1", "requires a prepared Arm guest")
    def test_abort_releases_both_guest_ports(self):
        vm = _VM(Path("runtime").resolve(), True, 60)
        self.addCleanup(vm.abort)
        vm.start()
        vm.abort()
        for port in (vm.port, vm.control_port):
            with socket.socket() as probe:
                probe.settimeout(.25)
                self.assertNotEqual(probe.connect_ex(("127.0.0.1", port)), 0)

    @unittest.skipUnless(os.getenv("TRON2_LIVE") == "1", "requires a prepared Arm guest")
    def test_guest_exits_on_lost_owner_pipe(self):
        vm = _VM(Path("runtime").resolve(), True, 60)
        self.addCleanup(vm.abort)
        vm.start()
        vm.process.stdin.close()
        self.assertEqual(vm.process.wait(timeout=8), 143)
        for port in (vm.port, vm.control_port):
            with socket.socket() as probe:
                probe.settimeout(.25)
                self.assertNotEqual(probe.connect_ex(("127.0.0.1", port)), 0)

    @unittest.skipUnless(os.getenv("TRON2_LIVE") == "1", "requires a prepared Arm guest and MuJoCo")
    def test_interrupt_move_and_reacquire_live(self):
        from tron2_sim.backends import create_plant

        plant = create_plant("mujoco")
        self.addCleanup(plant.close)
        initial = plant.state().positions.copy()
        goal = initial[:14].copy()
        goal[3] -= 0.2
        with VMPool() as pool, ThreadPoolExecutor(1) as executor:
            with pool.acquire(plant) as env:
                old = env.controller
                ports = env.ports
                future = executor.submit(old.move_j, goal, 4.)
                deadline = time.monotonic() + 25
                while time.monotonic() < deadline:
                    env.loop.tick()
                    if future.done() and initial[3] - plant.state().positions[3] > 0.03:
                        break
                else:
                    self.fail("MoveJ never started")
                self.assertEqual(future.result()["success"], 1)
                self.assertGreater(plant.state().positions[3] - goal[3], 0.05)
                np.testing.assert_array_equal(env.reset().positions, initial)
                self.assertEqual(plant.time, 0)
                self.assertEqual(env.ports, ports)
                self.assertNotEqual(old.session, env.controller.session)
                with self.assertRaisesRegex(RuntimeError, "expired"):
                    old.servo_j(goal)
                while plant.time < 0.5:
                    feedback = env.loop.tick()
                    np.testing.assert_allclose(feedback.command.positions[:14], initial[:14], atol=.002)
                    np.testing.assert_allclose(plant.state().positions[:14], initial[:14], atol=.002)
            with pool.acquire(plant) as new:
                self.assertEqual(new.ports, ports)
                self.assertEqual(pool.boots, 1)
                new.run_servo("servo_j", initial[:14], goal)
                np.testing.assert_allclose(plant.state().positions[:14], goal, atol=.005)
