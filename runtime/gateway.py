"""ARM64 guest only. One private TCP stream. No real motor topics or device APIs."""

import math
import os
import socket
import threading
from pathlib import Path
from mros_io import Bus, STATE_PACKET, PORT, ACK, require_sandbox, read_exact
from control_server import ControlServer


def main():
    require_sandbox()
    bus = Bus()
    ix = recv = 0
    control = ControlServer(bus)
    control_thread = threading.Thread(target=control.serve_forever, daemon=True)
    control_thread.start()
    try:
        if control.session:
            sock = socket.socket(fileno=int(os.environ["HIL_SOCKET"]))
            source = sock.getpeername()
            sock.sendall(b"RDY1" + bytes.fromhex(control.session))
        else:
            with socket.create_server(("0.0.0.0", PORT), backlog=1) as server:
                server.settimeout(155)
                print("LAB awaiting simulation")
                sock, source = server.accept()
        with sock:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(1)
            print("LAB connected", source)
            last_id = 0
            while True:
                frame = read_exact(sock, STATE_PACKET.size)
                magic, seq, stamp, *state = STATE_PACKET.unpack(frame)
                if magic != b"STS1" or seq <= last_id or not all(map(math.isfinite, state)):
                    raise ValueError("invalid state")
                if max(map(abs, state[:16])) > 8 or max(map(abs, state[16:32])) > 100:
                    raise ValueError("state outside this test envelope")
                last_id = seq
                bus.send(seq, state[:16], state[16:32], state[32:48], state[48:])
                recv += 1
                ix, cmd = bus.latest or (0, b"")
                sock.sendall(
                    ACK.pack(b"CMD2", seq, stamp, ix, *bus.pose)
                    + len(cmd).to_bytes(2, "little")
                    + cmd
                )
                if recv % 200 == 0:
                    print(
                        "LAB states",
                        recv,
                        "commands",
                        ix,
                        "elbows",
                        round(state[3], 6),
                        round(state[10], 6),
                    )
                if (
                    recv >= 30
                    and not Path("/tmp/hil-states").exists()
                    and bus.pub_ok(bus.state)
                    and bus.sub_ok(bus.cmd)
                ):
                    Path("/tmp/hil-states").touch()
                if ix > 15 and not Path("/tmp/hil-active").exists():
                    Path("/tmp/hil-active").touch()
    except (EOFError, ConnectionError, TimeoutError) as e:
        print("LAB stream ended:", e)
        if control.session:
            # The supervisor tears down the whole MROS domain together.
            # Do not wait for outstanding service threads or MROS shutdown.
            os._exit(0 if isinstance(e, EOFError) else 1)
    finally:
        control.shutdown()
        control.server_close()
        print("LAB done states", recv, "commands", bus.rx, "arm_poses", bus.pose[0])
        bus.close()


if __name__ == "__main__":
    main()
