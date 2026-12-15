#ifndef DRIVERS_ESC_OUT_H_
#define DRIVERS_ESC_OUT_H_

#include <stdbool.h>
#include <stdint.h>
#include "config/config.h"

void     esc_out_init(void);
void     esc_out_write(const uint16_t motor_dshot[4]);
void     esc_out_all_min(void);
void     esc_out_service(void);
void     esc_out_kill(void);
bool     esc_out_is_zero(void);

uint16_t dshot_norm_to_value(float norm, bool armed);
uint16_t dshot_sanitize_value(uint16_t v);
uint16_t dshot_pack_frame(uint16_t value, bool telem);
void     dshot_encode_dma_buffer(const uint16_t frames[4], uint16_t dma_buf[DSHOT_DMA_BUF_LEN]);
void     esc_out_map_to_tim4_values(const uint16_t motor_dshot[4], uint16_t tim4_vals[4]);

#endif
