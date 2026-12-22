#!/bin/sh
export PATH=/bin:/usr/bin:/sbin:/usr/sbin
/bin/busybox --install -s /bin
mount -t proc proc /proc
mount -t sysfs sysfs /sys
mount -t devtmpfs devtmpfs /dev
mkdir -p /dev/shm /dev/pts /tmp /opt/limx/log /home/limx/bigdata
mount -t tmpfs tmpfs /dev/shm
mount -t devpts devpts /dev/pts
exec </dev/console >/dev/console 2>&1
hostname simlab
ip link set lo up
for k in virtio_mmio virtio-rng failover net_failover virtio_net virtio_console;do insmod /test/$k.ko;done
if [ -d /sys/class/net/eth0 ];then ip addr add 10.0.2.15/24 dev eth0; ip link set eth0 up; fi
export HOME=/root LANG=C.UTF-8 PYTHONDONTWRITEBYTECODE=1
export MROS_PKG_PATH=/opt/limx/install
export LD_LIBRARY_PATH=$MROS_PKG_PATH/lib
export MROS_LIB_PATH=$MROS_PKG_PATH/lib MROS_BIN_PATH=$MROS_PKG_PATH/bin MROS_ETC_PATH=$MROS_PKG_PATH/etc
export PATH=$MROS_BIN_PATH:$PATH IS_SIM=1 MROS_DOMAIN_ID=hil287 MROS_LOCALHOST_ONLY=1 SIM_ROBOT_SN=DACH_TRON2A_001
export MROS_LOG_SCREEN=1
ulimit -c 0
cd /test
echo ARM-LAB-READY; uname -m; ip link
if grep -qw 'hil_pool=1' /proc/cmdline; then
    python3 -u /test/pool_server.py
else
    sh /test/trial.sh
fi
status=$?
echo LAB-END status=$status
poweroff -f
