#ifndef DRIVERS_MS5611_H_
#define DRIVERS_MS5611_H_

#include <stdbool.h>
#include <stdint.h>

bool     ms5611_init(void);
void     ms5611_task(void);
bool     ms5611_get(float *pressure_pa, float *temp_c, uint32_t *t_ms);
uint8_t  ms5611_crc4(const uint16_t prom[8]);
void     ms5611_compute(const uint16_t prom[8], uint32_t d1, uint32_t d2,
                        float *pressure_pa, float *temp_c);

#endif
