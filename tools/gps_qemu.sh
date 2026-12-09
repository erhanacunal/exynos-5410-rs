#!/bin/sh
# Samsung's gpsd, under qemu-arm on Linux / WSL, driving the phone's GPS chip through
# gps_test's bridge (tools/gps_bridge.py), every byte logged: how the protocol was read.
#
#   gps_qemu.sh ROOT SECONDS [COMMAND]
#
# ROOT: a directory holding the stock firmware's system/ (bin, lib, etc: e.g. debugfs
# `rdump /bin /lib /etc` out of system.img into ROOT/system). COMMAND goes into gpsd's control
# pipe 4 s after it starts, e.g. '$pglirm,req_pos_single,100' (a single fix: gpsd gives it
# 30 s). Then on Windows, with gps_test running on the phone:
#   python tools/gps_bridge.py serial --port COM8
# Out, in $HOME/s4gps: bridge.log (decode: python3 tools/gps_log.py bridge.log), nmea.txt,
# gpsd.out; gpsd's logcat in ROOT/dev/log/main.
#
# gps.xml as the phone's, but: the port, the power line, the files here; no SUPL, LBS or LTO
# download (nothing reaches the network); no sensors (they need Android's binder); the
# control pipe on.
set -e
ROOT=$(cd "$1" && pwd); SECONDS_=$2; COMMAND=$3
D=$HOME/s4gps; HERE=$(cd "$(dirname "$0")" && pwd)
mkdir -p $D "$ROOT/dev/log"
rm -f $D/glgpsctrl $D/gpspipe $D/bridge.log $D/tty $D/nmea.txt
for f in main radio events system; do : > "$ROOT/dev/log/$f"; done
sed -e "s|<hal|<hal SensorsEnable=\"false\" NmeaOutName=\"$D/gpspipe\" CtrlPipe=\"$D/glgpsctrl\" CtrlPipeEnabled=\"true\"|" \
    -e "s|PortName=\"[^\"]*\"|PortName=\"$D/tty\"|" \
    -e "s|GpioNStdbyPath=\"[^\"]*\"|GpioNStdbyPath=\"$D/pwr\"|" \
    -e "s|NvStorageDir=\"[^\"]*\"|NvStorageDir=\"$D/\"|" \
    -e "s|FactoryTestFilePath=\"[^\"]*\"|FactoryTestFilePath=\"$D/\"|" \
    -e "s|LogDirectory=\"[^\"]*\"|LogDirectory=\"$D/\"|" \
    -e "s|LtoDir=\"[^\"]*\"|LtoDir=\"$D/\"|" \
    -e 's|SuplEnable="true"|SuplEnable="false"|' \
    -e 's|LbsEnable="true"|LbsEnable="false"|' \
    -e 's|HttpSyncLto="true"|HttpSyncLto="false"|' \
    "$ROOT/system/etc/gps.xml" > "$ROOT/gps_qemu.xml"
mkfifo -m 666 $D/gpspipe
(cat $D/gpspipe > $D/nmea.txt &)
python3 "$HERE/gps_bridge.py" pty --link $D/tty --power $D/pwr --log $D/bridge.log > $D/pty.out 2>&1 &
BRIDGE=$!
echo "waiting for the serial half (gps_bridge.py serial on Windows)"
while [ ! -f $D/bridge.log ]; do sleep 0.2; done
cd "$ROOT"
timeout "$SECONDS_" qemu-arm -E ANDROID_ROOT=/system -E ANDROID_DATA=/data -L "$ROOT" \
    "$ROOT/system/bin/gpsd" -c /gps_qemu.xml > $D/gpsd.out 2>&1 &
GPSD=$!
sleep 4
[ -n "$COMMAND" ] && printf '%s\r\n' "$COMMAND" > $D/glgpsctrl
wait $GPSD || true
kill $BRIDGE 2>/dev/null || true
echo "done: $D/bridge.log"
