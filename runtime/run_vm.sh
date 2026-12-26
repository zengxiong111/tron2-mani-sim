#!/usr/bin/env bash
# Disposable ARM64 guest. The two exposed ports listen on host loopback only.
set -euo pipefail
cd "$(dirname "$0")"
test -s build/vm.cpio && test -s build/Image || { echo 'Run runtime/prepare.py first'; exit 2; }

state_port="${HIL_STATE_PORT:-28477}"
control_port="${HIL_CONTROL_PORT:-28479}"
max_seconds="${HIL_VM_TIMEOUT:-1800}"
vcpus="${HIL_VM_CPUS:-2}"
case "$vcpus" in
    1|2) ;;
    *) echo 'HIL_VM_CPUS must be 1 or 2' >&2; exit 2 ;;
esac
boot_args="console=ttyAMA0 loglevel=3 rdinit=/init panic=1"
if [[ "${HIL_POOL:-0}" == 1 ]]; then
    boot_args+=" hil_pool=1"
fi
mkdir -p results
out=$(mktemp -d "results/session-XXXXXXXX")
echo "Results: $out"

args=(-cpu max -accel tcg)
if [[ "${USE_KVM:-0}" == 1 ]]; then
    [[ $(uname -m) == aarch64 && -r /dev/kvm && -w /dev/kvm ]] || { echo 'ARM64 KVM unavailable'; exit 3; }
    args=(-cpu host -accel kvm)
elif [[ "${USE_HVF:-0}" == 1 ]]; then
    [[ $(uname -s) == Darwin && $(uname -m) == arm64 ]] || { echo 'Apple Silicon required for HVF'; exit 3; }
    args=(-cpu host -accel hvf)
fi
if [[ -n "${QEMU_DATA_DIR:-}" ]]; then args+=(-L "$QEMU_DATA_DIR"); fi

timer=(timeout "${max_seconds}s")
if [[ "${HIL_WATCH_OWNER:-0}" == 1 && $(uname -s) == Linux ]]; then
    # GNU timeout otherwise creates a second process group. During pool
    # aborts the launcher's group must include the guest, even on SIGKILL.
    timer=(timeout --foreground "${max_seconds}s")
fi
if [[ $(uname -s) == Darwin ]] && ! command -v timeout >/dev/null; then
    # macOS ships without GNU timeout. The alarm survives exec into QEMU.
    timer=(python3 -c 'import os, signal, sys; signal.alarm(int(sys.argv[1])); os.execvp(sys.argv[2], sys.argv[2:])' "$max_seconds")
fi
"${timer[@]}" qemu-system-aarch64 -machine virt "${args[@]}" -smp "$vcpus" -m 1200 \
    -kernel build/Image -initrd build/vm.cpio \
    -append "$boot_args" \
    -no-reboot -nodefaults -display none -serial stdio -monitor none \
    -netdev "user,id=v,restrict=on,hostfwd=tcp:127.0.0.1:$state_port-10.0.2.15:28477,hostfwd=tcp:127.0.0.1:$control_port-10.0.2.15:28479" \
    -device virtio-net-device,netdev=v -device virtio-rng-device > "$out/arm.log" 2>&1 &
vm=$!
on_exit() {
    if [[ -n "${owner_watch:-}" ]]; then
        kill "$owner_watch" 2>/dev/null || true
        wait "$owner_watch" 2>/dev/null || true
    fi
    if [[ -n "${vm:-}" ]]; then
        kill "$vm" 2>/dev/null || true
        wait "$vm" 2>/dev/null || true
    fi
    tail -30 "$out/arm.log" >&2 || true
}
trap on_exit EXIT
trap 'exit 143' TERM
if [[ "${HIL_WATCH_OWNER:-0}" == 1 ]]; then
    # The pool owns the sole write end. EOF also arrives when a Kit worker
    # is killed before its Python cleanup can close this isolated guest.
    exec 9<&0
    (IFS= read -r _ <&9 || kill -TERM "$$" 2>/dev/null || true) &
    owner_watch=$!
    exec 9<&-
fi
until grep -q 'LAB awaiting simulation' "$out/arm.log"; do
    kill -0 "$vm" 2>/dev/null || { echo 'VM startup failed'; exit 1; }
    sleep 0.2
done
if [[ "${HIL_POOL:-0}" == 1 ]] && ! grep -q 'LAB awaiting simulation (pool)' "$out/arm.log"; then
    echo 'VM image predates pool support. Rebuild with runtime/prepare.py --part arm.'
    exit 2
fi
echo "Ready. Start the simulation client on loopback port $state_port."
wait "$vm"
vm=
grep -q 'LAB-END status=0' "$out/arm.log"
echo "ARM session completed. Log: $out/arm.log"
