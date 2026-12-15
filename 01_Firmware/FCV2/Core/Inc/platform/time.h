#ifndef PLATFORM_TIME_H_
#define PLATFORM_TIME_H_

#include <stdint.h>
#include <stdbool.h>

void     time_init(void);
uint32_t millis(void);
uint32_t micros(void);
uint32_t cycles(void);
void     time_on_tick_1khz(void);
bool     time_take_ctrl_tick(void);

static inline uint32_t cycles_to_us(uint32_t c)
{
    return c / 72U;
}

#endif
