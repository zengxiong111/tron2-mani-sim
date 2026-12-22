"""Rebuild a temporary ARM64 guest and/or host models locally. Python 3.10+."""

import argparse
import gzip
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager

HERE = Path(__file__).resolve().parent
META = json.loads((HERE / "manifest.json").read_text())
BUILD = HERE / "build"
GUEST = BUILD / "guest"
MODELS = {
    "dach": ("model", "DACH_TRON2A", "model"),
    "dam": ("mobile_model", "DAM_TRON2A", "DAM_TRON2A"),
}
BLOCK = 1024**2


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(BLOCK), b""):
            h.update(block)
    return h.hexdigest()


def install_debian(cache):
    """Extract regular Debian packages to our staging directory, without running scripts."""
    cache.mkdir(exist_ok=True, parents=True)

    def fetch(item):
        name, (url, sha) = item
        target = cache / name
        if target.is_file() and digest(target) == sha:
            return target
        tmp = target.with_suffix(".part")
        print("Downloading", name, flush=True)
        for source in (
            "https://deb.debian.org/debian/",
            "https://snapshot.debian.org/archive/debian/20261219T000000Z/",
        ):
            r = subprocess.run(
                [
                    "curl",
                    "-fsSL",
                    "--retry",
                    "2",
                    "--max-time",
                    "240",
                    "--proto",
                    "=https",
                    "-o",
                    str(tmp),
                    source + url,
                ]
            )
            if r.returncode == 0 and digest(tmp) == sha:
                tmp.replace(target)
                return target
        raise RuntimeError(f"Provide the exact {url} as {target}, sha256={sha}")

    with ThreadPoolExecutor(4) as pool:
        paths = list(pool.map(fetch, META["debian_arm64"].items()))
    for path in paths:
        if sys.platform == "darwin" and not shutil.which("dpkg-deb"):
            # The built-in bsdtar reads the ar container as well as its data tarball.
            with subprocess.Popen(["tar", "-xOf", path, "data.tar.*"], stdout=subprocess.PIPE) as deb:
                subprocess.run(["tar", "-xf", "-", "-C", GUEST], stdin=deb.stdout, check=True)
                if deb.wait() != 0:
                    raise RuntimeError(f"Could not read Debian package {path}")
        else:
            subprocess.run(["dpkg-deb", "-x", str(path), str(GUEST)], check=True)
    for name in (
        "virtio_mmio",
        "virtio_net",
        "virtio_console",
        "net_failover",
        "failover",
        "virtio-rng",
    ):
        shutil.copyfile(
            next((GUEST / "lib/modules").rglob(name + ".ko")), GUEST / "test" / (name + ".ko")
        )
    for file, link in [("bin/sh", "busybox"), ("usr/bin/python3", "python3.11")]:
        obj = GUEST / file
        if not obj.is_symlink() and not obj.exists():
            obj.symlink_to(link)


@contextmanager
def tgz(handle):
    with gzip.GzipFile(fileobj=handle) as src, tarfile.open(
        fileobj=src, mode="r|", bufsize=BLOCK
    ) as tf:
        yield tf


def install_official(args, vm, model):
    files = {}
    if vm:
        for rel, sha in META["controller"].items():
            files[rel] = (GUEST / "opt/limx/install" / rel, sha)
    if model:
        for name, (key, variant, directory) in MODELS.items():
            if args.model in (name, "both"):
                prefix = f"etc/robot_description/tron2a/{variant}"
                for rel, sha in META[key].items():
                    files[rel] = (BUILD / directory / Path(rel).relative_to(prefix), sha)

    def write(rel, f):
        dest, sha = files[rel]
        dest.parent.mkdir(parents=True, exist_ok=True)
        with dest.open("wb") as h:
            shutil.copyfileobj(f, h, BLOCK)
        if digest(dest) != sha:
            raise ValueError("unexpected firmware file " + rel)
        dest.chmod(0o755 if rel.startswith("bin/") else 0o644)
        del files[rel]

    print(f"Checking original V2.8.7 package, selecting {len(files)} files", flush=True)
    if args.install:
        for rel in list(files):
            with (args.install / rel).open("rb") as f:
                write(rel, f)
        return
    archive = args.firmware
    if digest(archive) != META["sha256"]:
        raise ValueError("Wrong release or incomplete download. Expected " + META["firmware_url"])
    with archive.open("rb") as handle, tgz(handle) as outer:
        for entry in outer:
            if entry.isfile() and Path(entry.name).name == Path(META["firmware_url"]).name:
                with outer.extractfile(entry) as sub, tgz(sub) as inner:
                    for m in inner:
                        if not m.isfile() or not m.name.startswith("install/"):
                            continue
                        rel = m.name[len("install/") :]
                        if rel in files:
                            with inner.extractfile(m) as src:
                                write(rel, src)
                        if not files:
                            return
                break
    raise RuntimeError("Missing V2.8.7 files " + str(list(files)))


def setup_vm(cache):
    for d in (
        "proc",
        "dev",
        "sys",
        "tmp",
        "run",
        "var/log",
        "var/tmp",
        "var/lib",
        "opt/limx/imptdata",
        "home/limx",
        "root",
        "test",
        "etc",
        "sbin",
    ):
        (GUEST / d).mkdir(parents=True, exist_ok=True)
    install_debian(cache)
    (GUEST / "etc/passwd").write_text("root:x:0:0:root:/root:/bin/sh\n")
    (GUEST / "etc/group").write_text("root:x:0:\n")
    (GUEST / "etc/hosts").write_text("127.0.0.1 localhost simlab\n::1 localhost\n")
    (GUEST / "opt/limx/imptdata/sn.yaml").write_text("sn: DACH_TRON2A_001\n")
    shutil.copyfile(HERE / "guest_init.sh", GUEST / "init")
    (GUEST / "init").chmod(0o755)
    for f in ("trial.sh", "gateway.py", "control_server.py", "pool_server.py", "mini.yaml"):
        shutil.copyfile(HERE / f, GUEST / "test" / f)
    shutil.copyfile(HERE.parent / "tron2_sim" / "protocol.py", GUEST / "test" / "mros_io.py")
    shutil.copyfile(HERE.parent / "tron2_sim" / "motion.py", GUEST / "test" / "motion.py")
    (GUEST / "test/isolated-arm-lab").touch()
    # Owner 0 inside the guest, no host-side privileges or device access required.
    with (BUILD / "vm.cpio").open("wb") as out:
        find = subprocess.Popen(
            [
                "find",
                ".",
                "-path",
                "./lib/modules",
                "-prune",
                "-o",
                "-path",
                "./boot",
                "-prune",
                "-o",
                "-path",
                "./usr/share",
                "-prune",
                "-o",
                "-print0",
            ],
            stdout=subprocess.PIPE,
            cwd=GUEST,
        )
        subprocess.run(
            ["cpio", "--null", "-o", "-H", "newc", "--owner=0:0", "--quiet"],
            cwd=GUEST,
            stdin=find.stdout,
            stdout=out,
            check=True,
        )
        if find.wait() != 0:
            raise RuntimeError("find failed")
    shutil.copyfile(next((GUEST / "boot").glob("vmlinuz-*")), BUILD / "Image")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument("--firmware", type=Path, help="original unmodified outer tar.gz")
    source.add_argument("--install", type=Path, help="offline extracted V2.8.7 install directory")
    p.add_argument("--debs-cache", type=Path, default=HERE / "cache")
    p.add_argument("--part", choices=("both", "pc", "arm"), default="both")
    p.add_argument("--model", choices=(*MODELS, "both"), default="dach",
                   help="host models to extract (the ARM guest always runs the 16-channel plugin)")
    arg = p.parse_args()
    want_vm, want_model = arg.part != "pc", arg.part != "arm"
    if want_vm and (GUEST.exists() or GUEST.is_symlink()):
        raise SystemExit(
            "build/guest already exists. Use a fresh folder or move the previous build aside."
        )
    install_official(arg, want_vm, want_model)
    if want_vm:
        setup_vm(arg.debs_cache.resolve())
    print("Ready in", BUILD)
