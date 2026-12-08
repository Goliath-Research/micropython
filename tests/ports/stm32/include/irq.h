#ifndef MICROPY_INCLUDED_STM32_TEST_IRQ_H
#define MICROPY_INCLUDED_STM32_TEST_IRQ_H

#include <stdint.h>

#define IRQ_STATE_DISABLED (0x00000001)
#define IRQ_STATE_ENABLED (0x00000000)
#define IRQ_PRI_OTG_FS (0)

static inline uint32_t query_irq(void) {
    return IRQ_STATE_ENABLED;
}
static inline uint32_t disable_irq(void) {
    return IRQ_STATE_ENABLED;
}
static inline void enable_irq(uint32_t state) {
    (void)state;
}
static inline uint32_t raise_irq_pri(uint32_t pri) {
    (void)pri;
    return 0;
}
static inline void restore_irq_pri(uint32_t basepri) {
    (void)basepri;
}

#endif
