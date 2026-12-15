#ifndef SERVICES_ALT_CTRL_H
#define SERVICES_ALT_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ALT_MODE_MANUAL = 0U,
    ALT_MODE_HOLD   = 1U,
    ALT_MODE_LAND   = 2U,
    ALT_MODE_LANDED = 3U
} alt_ctrl_mode_t;

typedef struct {
    uint32_t now_ms;
    float    dt;
    bool     armed;
    bool     failsafe;
    bool     est_valid;
    bool     baro_healthy;
    bool     high_vib;

    bool     swb_on;
    bool     swb_seen_off;
    bool     swb_has_ch;
    bool     swd_on;
    bool     swd_seen_off;
    bool     swd_has_ch;

    float    rc_thr;
    float    stick_raw;
    float    h_m;
    float    v_ms;
    float    a_filt_ms2;
    float    roll_deg;
    float    pitch_deg;
} alt_ctrl_in_t;

typedef struct {
    float    thr_out;
    bool     land_disarm;
} alt_ctrl_out_t;

typedef struct {
    alt_ctrl_mode_t mode;
    bool     was_armed;
    bool     swb_armed_off;
    bool     swd_armed_off;
    bool     swb_abort_latched;
    bool     swd_abort_latched;
    bool     was_failsafe;
    bool     fs_landing;
    bool     fs_hold;
    bool     ceiling_hold;

    float    thr_hover;
    float    h_sp_m;
    float    vz_sp_ms;
    float    vel_i;
    float    acc_d_lpf;
    float    thr_corr_lpf;
    float    thr_alt;
    float    thr_last;

    uint16_t exit_blend_ms;
    uint16_t exit_rem_ms;
    float    exit_start;

    uint32_t land_start_ms;
    uint32_t touch_start_ms;
    bool     touch_timing;
    uint32_t crash_start_ms;
    bool     crash_timing;
} alt_ctrl_t;

void alt_ctrl_init(alt_ctrl_t *c);
alt_ctrl_out_t alt_ctrl_step(alt_ctrl_t *c, const alt_ctrl_in_t *in);

#ifdef __cplusplus
}
#endif

#endif
