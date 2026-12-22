"""Best-effort host measurements for the isolated benchmark process tree."""

from collections import Counter, defaultdict
import csv
from importlib.metadata import PackageNotFoundError, version
import os
from pathlib import Path
import platform
import re
import subprocess
import threading
import time


def _command(*args):
    try:
        return subprocess.check_output(args, text=True, stderr=subprocess.DEVNULL, timeout=3).strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def _installed(package):
    try:
        return version(package)
    except PackageNotFoundError:
        return None


def _memory():
    if Path("/proc/meminfo").exists():
        mem = {line.split(":")[0]: int(line.split()[1]) / 1024
               for line in Path("/proc/meminfo").read_text().splitlines()}
        free = mem["MemAvailable"]
        cgroup = Path("/sys/fs/cgroup")
        try:
            quota = int((cgroup / "memory.max").read_text())
            free = min(free, (quota - int((cgroup / "memory.current").read_text())) / 2**20)
        except (OSError, ValueError):
            pass
        return mem["MemTotal"], free
    vm = _command("vm_stat")
    page = re.search(r"page size of (\d+)", vm)
    if page:
        available = sum(int(v) for v in re.findall(r"Pages (?:free|inactive|speculative):\s+(\d+)", vm))
        return int(_command("sysctl", "-n", "hw.memsize")) / 2**20, available * int(page[1]) / 2**20
    return None, None


def _gpus():
    fields = "index,name,driver_version,memory.free,memory.used,utilization.gpu"
    rows = _command("nvidia-smi", "--query-gpu=" + fields, "--format=csv,noheader,nounits")
    result = {}
    for line in csv.reader(rows.splitlines(), skipinitialspace=True):
        idx, name, driver, free, used, util = line
        result[int(idx)] = dict(name=name, driver=driver,
                                free=int(free) if free.isdigit() else None,
                                used=int(used) if used.isdigit() else None,
                                util=int(util) if util.isdigit() else None)
    return result


def preflight(batch, ram_mib, vram_mib):
    _, free = _memory()
    needed = batch["workers"] * ram_mib
    if free is not None and free < needed:
        return f"resource limit, {free:.0f} MiB RAM available, {needed} requested"
    if batch["backend"] == "isaac":
        gpus = _gpus()
        for gpu, count in Counter(batch["gpu_assignment"]).items():
            free = gpus.get(gpu, {}).get("free")
            if free is None or free < count * vram_mib:
                return f"resource limit, GPU {gpu} has {free} MiB free, {count * vram_mib} requested"
    return None


def manifest():
    cpu = _command("sysctl", "-n", "machdep.cpu.brand_string") if platform.system() == "Darwin" else ""
    if Path("/proc/cpuinfo").exists():
        cpu = next((line.split(":", 1)[1].strip() for line in Path("/proc/cpuinfo").read_text().splitlines()
                    if line.startswith("model name")), "")
    total, free = _memory()
    os_info = platform.freedesktop_os_release()["PRETTY_NAME"] if platform.system() == "Linux" else platform.system()
    qemu = _command("qemu-system-aarch64", "--version")
    thread_settings = {name: os.getenv(name) for name in
                       ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS")}
    thread_settings["TRON2_ISAAC_THREADS"] = os.getenv("TRON2_ISAAC_THREADS", "4")
    return dict(host=f"{os_info} {platform.machine()}", kernel=platform.release(),
                cpu=cpu, cpu_count=os.cpu_count(), load_avg=os.getloadavg(),
                affinity=sorted(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else None,
                total_ram_mib=total, free_ram_mib=free, gpus=_gpus(), cuda=_command("nvcc", "--version"),
                thread_settings=thread_settings, firmware="V2.8.7", physics_dt=0.001, guest_vcpus=2, guest_memory_mib=1200,
                guest_lifetime_s=int(os.getenv("HIL_VM_TIMEOUT", "1800")),
                qemu=qemu.split("\n")[0], python=platform.python_version(),
                packages={p: _installed(p) for p in ("numpy", "mujoco", "isaacsim")},
                git_sha=_command("git", "rev-parse", "HEAD"), dirty=bool(_command("git", "status", "--porcelain")),
                acceleration=("kvm" if os.getenv("USE_KVM") == "1" else
                              "hvf" if os.getenv("USE_HVF") == "1" else "tcg"))


def _cpu():
    if Path("/proc/stat").exists():
        counters = [int(v) for v in Path("/proc/stat").read_text().splitlines()[0].split()[1:9]]
        return sum(counters), counters[3] + counters[4]
    return None


def tree_usage():
    children = defaultdict(list)
    rss = {}
    for line in _command("ps", "-A", "-o", "pid=,ppid=,rss=").splitlines():
        pid, parent, size = map(int, line.split())
        children[parent].append(pid)
        rss[pid] = size
    pids = [os.getpid()]
    for pid in pids:
        pids.extend(children[pid])
    return sum(rss.get(pid, 0) for pid in pids) / 1024 if rss else None


class ResourceLog:
    """Sample outside the physics workers. Missing counters are blank, never zero-filled."""

    def __init__(self, path):
        self.path = path
        self.done = threading.Event()
        self.batch_id = ""
        self.thread = threading.Thread(target=self.sample, daemon=True)

    def sample(self):
        prev = _cpu()
        start = time.monotonic()
        with self.path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["elapsed_s", "batch_id", "host_cpu_pct", "tree_rss_mib", "free_ram_mib",
                             "gpu_id", "gpu_used_mib", "gpu_util_pct"])
            while True:
                tick = time.monotonic()
                cpu = _cpu()
                busy = None
                if prev and cpu[0] > prev[0]:
                    busy = 100 * (1 - (cpu[1] - prev[1]) / (cpu[0] - prev[0]))
                prev = cpu
                row = [tick - start, self.batch_id, busy, tree_usage(), _memory()[1]]
                for index, gpu in (_gpus() or {None: {}}).items():
                    writer.writerow([*row, index, gpu.get("used"), gpu.get("util")])
                f.flush()
                if self.done.wait(max(0, 1 - (time.monotonic() - tick))):
                    break

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.done.set()
        self.thread.join()
