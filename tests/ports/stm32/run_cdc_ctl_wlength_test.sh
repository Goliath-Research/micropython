#!/bin/sh
# Compile the STM32 CDC control path and run the wLength checks.
# Exits non-zero while an oversized class setup still walks past ctl_packet_buf.
set -eu
ROOT=$(CDPATH= cd -- "$(dirname "$0")/../../.." && pwd)
cd "$ROOT"

CC=${CC:-gcc}
INC="-I tests/ports/stm32/include -I . -I ports/stm32 -I ports/stm32/usbdev/core/inc -I ports/stm32/usbdev/class/inc"
CFLAGS="-std=c11 -Wall -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable -DSTM32_HAL_H=\"stm32f4xx_hal.h\" -include stm32f4xx_hal.h"

# Compile a copy of usbd_cdc_interface.c from an empty directory so quoted
# includes such as irq.h resolve to the host stubs before ports/stm32/irq.h.
# The copy is byte-for-byte the port source.
STAGE=$(mktemp -d)
cp ports/stm32/usbd_cdc_interface.c "$STAGE/usbd_cdc_interface.c"
SRC="
ports/stm32/usbdev/core/src/usbd_core.c
ports/stm32/usbdev/core/src/usbd_ioreq.c
ports/stm32/usbdev/core/src/usbd_ctlreq.c
ports/stm32/usbdev/class/src/usbd_cdc_msc_hid.c
$STAGE/usbd_cdc_interface.c
tests/ports/stm32/cdc_ctl_wlength_test.c
"

status=0
build_and_run() {
    name=$1
    shift
    out=$(mktemp)
    # shellcheck disable=SC2086
    $CC $CFLAGS $INC "$@" $SRC -o "$out"
    echo "== $name =="
    set +e
    "$out"
    one=$?
    set -e
    rm -f "$out"
    echo "$name exited $one"
    if [ "$one" -ne 0 ]; then
        status=$one
    fi
}

build_and_run fs
build_and_run hs -DMICROPY_HW_USB_HS=1 -DMICROPY_HW_USB_HS_IN_FS=0
exit "$status"
