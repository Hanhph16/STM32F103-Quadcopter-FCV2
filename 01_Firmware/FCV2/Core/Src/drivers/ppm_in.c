#include "drivers/ppm_in.h"
#include "platform/diag.h"
#include <string.h>

#if !defined(HOST_TEST)
#include "main.h"
#include "tim.h"
#include "platform/time.h"
#else
extern uint32_t millis(void);
#endif

void ppm_decoder_init(ppm_decoder_t *d)
{
    if (d == 0) {
        return;
    }
    memset(d, 0, sizeof(*d));
}

bool ppm_decoder_feed(ppm_decoder_t *d, uint16_t capture, uint32_t now_ms)
{
    if (d == 0) {
        return false;
    }
    if (!d->has_prev) {
        d->prev_cap = capture;
        d->has_prev = true;
        return false;
    }

    uint16_t dt = (uint16_t)(capture - d->prev_cap);
    d->prev_cap = capture;

    if (dt >= PPM_SYNC_MIN_US) {
        d->last_sync_us = dt;
        if (d->synced && (d->idx >= RC_MIN_CHANNELS)) {
            uint8_t i;
            for (i = 0U; i < d->idx; i++) {
                d->latest.ch[i] = d->work[i];
            }
            for (; i < RC_MAX_CHANNELS; i++) {
                d->latest.ch[i] = 0U;
            }
            d->latest.n = d->idx;
            d->latest.frame_cnt++;
            d->latest.t_ms = now_ms;
            d->idx = 0U;
            return true;
        }
        d->synced = true;
        d->idx    = 0U;
        return false;
    }

    if (d->synced) {
        if ((dt >= PPM_PULSE_MIN_US) && (dt <= PPM_PULSE_MAX_US)) {
            if (d->idx < RC_MAX_CHANNELS) {
                d->work[d->idx++] = dt;
            } else {
                d->synced = false;
                d->idx    = 0U;
            }
        } else {
            d->synced = false;
            d->idx    = 0U;
        }
    }

    return false;
}

static ppm_decoder_t s_dec;

void ppm_in_capture_cb(uint16_t capture)
{
    if (ppm_decoder_feed(&s_dec, capture, millis())) {
        g_diag.rc_frames = s_dec.latest.frame_cnt;
    }
}

#if !defined(HOST_TEST)

void ppm_in_init(void)
{
    ppm_decoder_init(&s_dec);
    (void)HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1);
}

bool ppm_in_get(ppm_frame_t *out)
{
    if (out == 0) {
        return false;
    }
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    *out = s_dec.latest;
    __set_PRIMASK(pm);
    return (out->frame_cnt > 0U) && (out->n >= RC_MIN_CHANNELS);
}

uint32_t ppm_in_last_sync_us(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    uint32_t v = s_dec.last_sync_us;
    __set_PRIMASK(pm);
    return v;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if ((htim->Instance == TIM2) && (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)) {
        uint16_t cap = (uint16_t)HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
        ppm_in_capture_cb(cap);
    }
}

#else

void ppm_in_init(void)
{
    ppm_decoder_init(&s_dec);
}

bool ppm_in_get(ppm_frame_t *out)
{
    if (out == 0) {
        return false;
    }
    *out = s_dec.latest;
    return (out->frame_cnt > 0U) && (out->n >= RC_MIN_CHANNELS);
}

uint32_t ppm_in_last_sync_us(void)
{
    return s_dec.last_sync_us;
}

#endif
