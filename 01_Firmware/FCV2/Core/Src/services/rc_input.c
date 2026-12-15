#include "services/rc_input.h"
#include "config/config.h"
#include "platform/diag.h"
#include <string.h>

#if !defined(HOST_TEST)
#include "platform/time.h"
#else
extern uint32_t millis(void);
#endif

static uint16_t clamp_u16(uint16_t v, uint16_t lo, uint16_t hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static float norm_axis(uint16_t us)
{
    uint16_t c = clamp_u16(us, RC_MIN_US, RC_MAX_US);
    int32_t  d = (int32_t)c - (int32_t)RC_CENTER_US;
    int32_t  db = (int32_t)RC_DEADBAND_US;
    if ((d >= -db) && (d <= db)) {
        return 0.0f;
    }
    int32_t eff = (d > 0) ? (d - db) : (d + db);
    float span  = (float)((int32_t)(RC_MAX_US - RC_CENTER_US) - db);
    float v     = (float)eff / span;
    if (v > 1.0f)  { v = 1.0f; }
    if (v < -1.0f) { v = -1.0f; }
    return v;
}

static float norm_throttle(uint16_t us)
{
    uint16_t c = clamp_u16(us, RC_MIN_US, RC_MAX_US);
    return (float)(c - RC_MIN_US) / (float)(RC_MAX_US - RC_MIN_US);
}

bool rc_input_from_ppm(const ppm_frame_t *f, uint32_t now_ms, rc_cmd_t *out)
{
    if (out != 0) {
        memset(out, 0, sizeof(*out));
        out->thr   = 0.0f;
        out->mode  = RC_MODE_ANGLE;
        out->valid = false;
    }
    if ((f == 0) || (out == 0)) {
        return false;
    }
    if ((f->frame_cnt == 0U) || (f->n < RC_MIN_CHANNELS) || (f->n > RC_MAX_CHANNELS)) {
        return false;
    }
    if ((now_ms - f->t_ms) > RC_FRAME_TIMEOUT_MS) {
        return false;
    }

    for (uint8_t i = 0U; i < f->n; i++) {
        if ((f->ch[i] < RC_VALID_MIN_US) || (f->ch[i] > RC_VALID_MAX_US)) {
            return false;
        }
    }

    out->roll  = norm_axis(f->ch[0]);
    out->pitch = norm_axis(f->ch[1]);
    out->thr   = norm_throttle(f->ch[2]);
    out->yaw   = norm_axis(f->ch[3]);

    for (uint8_t k = 0U; k < 4U; k++) {
        uint8_t idx = (uint8_t)(4U + k);
        out->aux[k] = (idx < f->n) ? f->ch[idx] : 0U;
    }
    out->ch_count  = f->n;
    out->frame_cnt = f->frame_cnt;

    out->mode = RC_MODE_ANGLE;

    out->valid = true;
    return true;
}

static bool s_was_alive = false;

bool rc_input_get(rc_cmd_t *out)
{
    ppm_frame_t f;
    if (ppm_in_get(&f) && rc_input_from_ppm(&f, millis(), out)) {
        s_was_alive = true;
        return true;
    }
    if (s_was_alive) {
        s_was_alive = false;
        g_diag.rc_lost_cnt++;
    }
    if (out != 0) {
        memset(out, 0, sizeof(*out));
        out->thr   = 0.0f;
        out->mode  = RC_MODE_ANGLE;
        out->valid = false;
    }
    return false;
}

static bool sw_hysteresis(uint16_t us, uint16_t on_us, uint16_t off_us,
                          bool active_high, bool prev_raw)
{
    if (active_high) {
        if (us >= on_us)  { return true; }
        if (us <= off_us) { return false; }
    } else {
        if (us <= off_us) { return true; }
        if (us >= on_us)  { return false; }
    }
    return prev_raw;
}

void rc_arm_sw_init(rc_arm_sw_t *sw)
{
    if (sw == 0) {
        return;
    }
    memset(sw, 0, sizeof(*sw));
}

void rc_arm_sw_update(rc_arm_sw_t *sw, const rc_cmd_t *rc, bool rc_alive, uint32_t now_ms)
{
    if (sw == 0) {
        return;
    }

    sw->rc_valid = rc_alive && (rc != 0) && rc->valid;
    uint8_t aux_idx = (uint8_t)(ARM_SW_CH - 5U);
    sw->has_ch5 = sw->rc_valid && (rc->ch_count >= ARM_SW_CH) && (aux_idx < 4U) &&
                  (rc->aux[aux_idx] >= RC_VALID_MIN_US) && (rc->aux[aux_idx] <= RC_VALID_MAX_US);

    if (!sw->rc_valid || !sw->has_ch5) {
        sw->ch5_us        = 0U;
        sw->raw_on        = false;
        sw->stable_on     = false;
        sw->on_since_ms   = 0U;
        sw->off_frame_cnt = 0U;
        sw->off_kill      = false;
        return;
    }

    sw->ch5_us = rc->aux[aux_idx];
    bool new_frame = (!sw->has_last_frame) || (rc->frame_cnt != sw->last_frame_cnt);

    bool new_raw = sw_hysteresis(sw->ch5_us, ARM_SW_ON_US, ARM_SW_OFF_US,
                                 (ARM_SW_ACTIVE_HIGH != 0), sw->raw_on);

    if (new_raw) {
        if (!sw->raw_on) {
            sw->on_since_ms = now_ms;
        }
        sw->raw_on    = true;
        sw->stable_on = ((now_ms - sw->on_since_ms) >= ARM_SW_ON_HOLD_MS);
        if (new_frame) {
            sw->off_frame_cnt = 0U;
            sw->off_kill      = false;
        }
    } else {
        sw->raw_on      = false;
        sw->stable_on   = false;
        sw->on_since_ms = 0U;
        if (new_frame) {
            if (sw->off_frame_cnt < 255U) {
                sw->off_frame_cnt++;
            }
            sw->off_kill = (sw->off_frame_cnt >= ARM_SW_OFF_FRAMES);
        }
    }

    if (new_frame) {
        sw->last_frame_cnt = rc->frame_cnt;
        sw->has_last_frame = true;
    }
}

void rc_sw2_init(rc_sw2_t *sw)
{
    if (sw == 0) {
        return;
    }
    memset(sw, 0, sizeof(*sw));
}

void rc_sw2_update(rc_sw2_t *sw, const rc_sw2_cfg_t *cfg, const rc_cmd_t *rc, bool rc_alive)
{
    if ((sw == 0) || (cfg == 0)) {
        return;
    }

    bool rc_valid = rc_alive && (rc != 0) && rc->valid;
    bool ch_ok    = (cfg->ch >= 5U) && (cfg->ch <= 8U);
    uint8_t aux_idx = ch_ok ? (uint8_t)(cfg->ch - 5U) : 0U;
    bool has_ch   = rc_valid && ch_ok && (rc->ch_count >= cfg->ch) &&
                    (rc->aux[aux_idx] >= RC_VALID_MIN_US) &&
                    (rc->aux[aux_idx] <= RC_VALID_MAX_US);

    if (!has_ch) {
        sw->has_ch     = false;
        sw->ch_us      = 0U;
        sw->raw_on     = false;
        sw->stable_on  = false;
        sw->seen_off   = false;
        sw->cnt        = 0U;
        sw->off_streak = 0U;
        return;
    }

    sw->has_ch = true;
    sw->ch_us  = rc->aux[aux_idx];

    bool new_frame = (!sw->has_last_frame) || (rc->frame_cnt != sw->last_frame_cnt);
    if (!new_frame) {
        return;
    }

    uint8_t req = (cfg->debounce_frames > 0U) ? cfg->debounce_frames : 1U;
    bool new_raw = sw_hysteresis(sw->ch_us, cfg->on_us, cfg->off_us,
                                 cfg->active_high, sw->raw_on);
    if (new_raw != sw->raw_on) {
        sw->raw_on = new_raw;
        sw->cnt    = 1U;
    } else if (sw->cnt < 255U) {
        sw->cnt++;
    }

    if (sw->cnt >= req) {
        sw->stable_on = sw->raw_on;
    }

    bool in_off = cfg->active_high ? (sw->ch_us <= cfg->off_us) : (sw->ch_us >= cfg->on_us);
    if (in_off) {
        if (sw->off_streak < 255U) {
            sw->off_streak++;
        }
        if (sw->off_streak >= req) {
            sw->seen_off = true;
        }
    } else {
        sw->off_streak = 0U;
    }

    sw->last_frame_cnt = rc->frame_cnt;
    sw->has_last_frame = true;
}
