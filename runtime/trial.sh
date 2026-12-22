#!/bin/sh
# Runs in the dedicated disposable guest only.
set -eu
[ -e /test/isolated-arm-lab ] && [ "$IS_SIM" = 1 ] && [ "$MROS_DOMAIN_ID" = hil287 ] && [ "$MROS_LOCALHOST_ONLY" = 1 ] && [ ! -e /opt/limx/install/etc/autolaunch/robot-ctrl.yaml ] || exit 8
cd /test
cat mini.yaml
mrosagent >/tmp/a 2>&1 &
if [ -n "${HIL_SESSION:-}" ]; then sleep 0.1; else sleep 1; fi
controllerloader -f /test/mini.yaml >/tmp/c 2>&1 &
if [ -z "${HIL_SESSION:-}" ]; then sleep 1; fi
python3 -u gateway.py &
gw=$!
wait_for() {
    for count in $(seq 1 1650); do
        if [ -f "$1" ]; then return 0; fi
        kill -0 "$gw" || return 1
        sleep 0.1
    done
    echo "LAB timeout $1"
    return 1
}
result() {
    grep -E 'response:|error|timeout|not found' "$1" | tail -4
}
wait_for /tmp/hil-states || { tail /tmp/c; exit 10; }
timeout 10 mrosservice call /tron2/controller_manager/switch_controller controller_manager_msgs/SwitchController '{"start_controllers":["tron2_manipulation_arm"],"stop_controllers":[],"strictness":2,"start_asap":true,"timeout":3.0}' >/tmp/s 2>&1 || { tail /tmp/s; exit 11; }
result /tmp/s
grep -Eq '"ok":[[:space:]]*(1|true)' /tmp/s || exit 11
wait_for /tmp/hil-active || { tail /tmp/c; exit 12; }
touch /tmp/hil-ready
echo 'LAB controller ready'
wait "$gw"
grep -E 'Successfully|identified_on_robot|falling back|\[Move\]|ArmController.cpp.*(error|fail|success)|Initialization|update rate reset|error' /tmp/c |tail -18
