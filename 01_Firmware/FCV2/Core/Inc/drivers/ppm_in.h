#ifndef DRIVERS_PPM_IN_H_
#define DRIVERS_PPM_IN_H_

#include <stdbool.h>
#include <stdint.h>
#include "config/config.h"

typedef struct {
    uint16_t ch[RC_MAX_CHANNELS];
    uint8_t  n;
    uint32_t frame_cnt;
    uint32_t t_ms;
} ppm_frame_t;

typedef struct {
    uint16_t prev_cap;
    bool     has_prev;
    bool     synced;
    uint8_t  idx;
    uint16_t work[RC_MAX_CHANNELS];
    ppm_frame_t latest;
    uint32_t last_sync_us;
} ppm_decoder_t;

void ppm_decoder_init(ppm_decoder_t *d);
bool ppm_decoder_feed(ppm_decoder_t *d, uint16_t capture, uint32_t now_ms);

void ppm_in_init(void);
void ppm_in_capture_cb(uint16_t capture);
bool ppm_in_get(ppm_frame_t *out);
uint32_t ppm_in_last_sync_us(void);

#endif
