#!/usr/bin/env bash
# Build DroneBridge firmware in the ESP-IDF 5.4.4 container (image adum-idf:5.4.4, adum/docker/Dockerfile).
# The repo's own sdkconfig is not touched: each variant has its own build dir and sdkconfig under adum/build/.
#
# Usage: adum/tools/build_fw.sh [variant] [idf.py args...]
#   variant  c3_usb   ESP32-C3, data port = native USB (USB-Serial/JTAG)   [default]
#            c3_uart  ESP32-C3, data port = UART1 (pins from NVS gpio_tx/gpio_rx)
#            c3_base  c3_usb + RTK base task on UART1 (components/adum_rtk_base), ESP log on USB
#            c3_base_air  c3_base with the receiver on GPIO10/8 (rover pinout); base as ESP-NOW AIR node behind the PC dongle
#            c3_rover c3_uart + RTK rover output (components/adum_rtk_rover): UART0 GPIO10/8 raw RTCM, UART1 MAVLink, ESP log on USB-Serial/JTAG console
#            c3_base_test  c3_base with survey max time 5 s (TEST ONLY)
#   extra args replace "build" (e.g. "fullclean").
# Output: adum/build/<variant>/ (flash_args, *.bin)
set -euo pipefail
ROOT=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
VARIANT=${1:-c3_usb}
shift || true
IMAGE=adum-idf:5.4.4

case "$VARIANT" in
  c3_usb)  TARGET=esp32c3; DEFAULTS="config_defaults/sdkconfig.defaults.USBSerial;adum/config/sdkconfig.defaults.adum_node" ;;
  c3_uart) TARGET=esp32c3; DEFAULTS="config_defaults/sdkconfig.defaults;adum/config/sdkconfig.defaults.adum_node" ;;
  c3_base) TARGET=esp32c3; DEFAULTS="config_defaults/sdkconfig.defaults.USBSerial;adum/config/sdkconfig.defaults.rtk_base;adum/config/sdkconfig.defaults.adum_node" ;;
  c3_base_air) TARGET=esp32c3; DEFAULTS="config_defaults/sdkconfig.defaults.USBSerial;adum/config/sdkconfig.defaults.rtk_base;adum/config/sdkconfig.defaults.rtk_base_air;adum/config/sdkconfig.defaults.adum_node" ;;
  c3_rover) TARGET=esp32c3; DEFAULTS="config_defaults/sdkconfig.defaults;adum/config/sdkconfig.defaults.rtk_rover;adum/config/sdkconfig.defaults.adum_node" ;;
  c3_base_test) TARGET=esp32c3; DEFAULTS="config_defaults/sdkconfig.defaults.USBSerial;adum/config/sdkconfig.defaults.rtk_base;adum/config/sdkconfig.defaults.rtk_base_test;adum/config/sdkconfig.defaults.adum_node" ;;
  *) echo "unknown variant: $VARIANT" >&2; exit 2 ;;
esac

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  docker build -t "$IMAGE" "$ROOT/adum/docker"
fi

BUILD=adum/build/$VARIANT
# defaults only apply to a new sdkconfig: drop the generated one when a defaults file is newer
for f in ${DEFAULTS//;/ }; do
  if [ "$ROOT/$f" -nt "$ROOT/$BUILD/sdkconfig" ]; then rm -f "$ROOT/$BUILD/sdkconfig"; fi
done
ARGS=("$@"); [ ${#ARGS[@]} -eq 0 ] && ARGS=(build)
LOG=$ROOT/$BUILD.log
mkdir -p "$ROOT/adum/build"
echo "Building firmware $VARIANT (${ARGS[*]}), full output: $LOG"
if docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -v "$ROOT:/project" -w /project "$IMAGE" \
  idf.py -B "$BUILD" -D SDKCONFIG="$BUILD/sdkconfig" -D SDKCONFIG_DEFAULTS="$DEFAULTS" -D IDF_TARGET="$TARGET" "${ARGS[@]}" > "$LOG" 2>&1; then
  echo "OK: $ROOT/$BUILD"
else
  echo "FAILED, errors:" >&2
  grep -nE 'error:|Error|FAILED|undefined reference' "$LOG" | head -20 >&2 || true
  echo "last lines of the log:" >&2
  tail -15 "$LOG" >&2
  exit 1
fi
