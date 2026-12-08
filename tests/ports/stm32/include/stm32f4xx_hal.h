#ifndef MICROPY_INCLUDED_STM32_TEST_HAL_H
#define MICROPY_INCLUDED_STM32_TEST_HAL_H

#include <stdint.h>

#define __WFI() ((void)0)
#define USB_OTG_GINTMSK_SOFM (1U << 3)

typedef struct {
    volatile uint32_t GINTMSK;
} USB_OTG_GlobalTypeDef;

typedef struct {
    uint8_t *xfer_buff;
    uint32_t xfer_len;
    uint32_t xfer_count;
    uint32_t maxpacket;
    uint8_t is_in;
    uint8_t num;
    uint8_t is_stall;
} USB_OTG_EPTypeDef;

typedef struct {
    uint8_t dma_enable;
    uint16_t ep0_mps;
} PCD_InitTypeDef;

typedef struct {
    USB_OTG_GlobalTypeDef *Instance;
    PCD_InitTypeDef Init;
    USB_OTG_EPTypeDef IN_ep[16];
    USB_OTG_EPTypeDef OUT_ep[16];
    uint32_t Setup[12];
    void *pData;
} PCD_HandleTypeDef;

uint32_t HAL_GetTick(void);

#endif
