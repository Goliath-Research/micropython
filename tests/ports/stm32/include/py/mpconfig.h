#ifndef MICROPY_INCLUDED_PY_MPCONFIG_H
#define MICROPY_INCLUDED_PY_MPCONFIG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NORETURN __attribute__((noreturn))
#define STATIC static

#ifndef MICROPY_HW_ENABLE_USB
#define MICROPY_HW_ENABLE_USB (1)
#endif
#ifndef MICROPY_HW_USB_SELF_POWERED
#define MICROPY_HW_USB_SELF_POWERED (0)
#endif
#ifndef MICROPY_HW_USB_HS
#define MICROPY_HW_USB_HS (0)
#endif
#ifndef MICROPY_HW_USB_HS_IN_FS
#define MICROPY_HW_USB_HS_IN_FS (0)
#endif
#ifndef MICROPY_HW_USB_CDC_NUM
#define MICROPY_HW_USB_CDC_NUM (1)
#endif
#ifndef MICROPY_HW_USB_MSC
#define MICROPY_HW_USB_MSC (0)
#endif
#ifndef MICROPY_HW_USB_HID
#define MICROPY_HW_USB_HID (0)
#endif
#ifndef MICROPY_HW_USB_CDC_RX_DATA_SIZE
#define MICROPY_HW_USB_CDC_RX_DATA_SIZE (1024)
#endif
#ifndef MICROPY_HW_USB_CDC_TX_DATA_SIZE
#define MICROPY_HW_USB_CDC_TX_DATA_SIZE (1024)
#endif
#ifndef MICROPY_HW_USB_IS_MULTI_OTG
#define MICROPY_HW_USB_IS_MULTI_OTG (1)
#endif
#ifndef MICROPY_HW_USB_CDC_1200BPS_TOUCH
#define MICROPY_HW_USB_CDC_1200BPS_TOUCH (0)
#endif

#endif
