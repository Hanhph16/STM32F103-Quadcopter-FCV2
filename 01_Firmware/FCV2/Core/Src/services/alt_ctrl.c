#include "services/alt_ctrl.h"
#include "services/fast_math.h"
#include "config/config.h"

#include <math.h>
#include <string.h>

#define ALT_PI_F            3.14159265f
#define ALT_DEG2RAD_F       (ALT_PI_F / 180.0f)
#define ALT_H_SP_LEAD_MAX_M 1.5f
#define ALT_TILT_COS_MIN    0.75f

static float clamp_f(float x, float lo, float hi)
{
    if (x < lo) { return lo; }
    if (x > hi) { return hi; }
    return x;
}

static float lpf_alpha(float fc_hz, float dt)
{
    float wc_dt = 2.0f * ALT_PI_F * fc_hz * dt;
    if (wc_dt <= 0.0f) { return 0.0f; }
    return wc_dt / (1.0f + wc_dt);
}

static float clamp_thr(float x)
{
    return clamp_f(x, 0.0f, THR_MAX_NORM);
}

static void reset_armed_runtime(alt_ctrl_t *c, float rc_thr, float h_m)
{
    float clamped = clamp_thr(rc_thr);
    c->mode              = ALT_MODE_MANUAL;
    c->swb_abort_latched = false;
    c->swd_abort_latched = false;
    c->fs_landing        = false;
    c->fs_hold           = false;
    c->ceiling_hold      = false;
    c->h_sp_m            = h_m;
    c->vz_sp_ms          = 0.0f;
    c->vel_i             = 0.0f;
    c->acc_d_lpf         = 0.0f;
    c->thr_corr_lpf      = 0.0f;
    c->thr_alt           = clamped;
    c->thr_last          = clamped;
    c->exit_blend_ms     = 0U;
    c->exit_rem_ms       = 0U;
    c->exit_start        = clamped;
    c->land_start_ms     = 0U;
    c->touch_start_ms    = 0U;
    c->touch_timing      = false;
    c->crash_start_ms    = 0U;
    c->crash_timing      = false;
}

static void start_exit_blend(alt_ctrl_t *c, uint16_t blend_ms)
{
    c->mode          = ALT_MODE_MANUAL;
    c->fs_hold       = false;
    c->ceiling_hold  = false;
    c->vz_sp_ms      = 0.0f;
    c->vel_i         = 0.0f;
    c->acc_d_lpf     = 0.0f;
    c->thr_corr_lpf  = 0.0f;
    c->touch_timing  = false;
    c->exit_blend_ms = blend_ms;
    c->exit_rem_ms   = blend_ms;
    c->exit_start    = c->thr_last;
}

static void enter_closed_loop(alt_ctrl_t *c, alt_ctrl_mode_t new_mode,
                              const alt_ctrl_in_t *in, bool from_manual)
{
    c->mode         = new_mode;
    c->h_sp_m       = in->h_m;
    if ((new_mode == ALT_MODE_HOLD) && (c->h_sp_m > ALT_CEILING_M)) {
        c->h_sp_m = ALT_CEILING_M;
    }
    c->vz_sp_ms     = clamp_f(in->v_ms, -ALT_VZ_DESC_MAX_MS, ALT_VZ_CLIMB_MAX_MS);
    c->touch_timing = false;
    c->exit_rem_ms  = 0U;

    if (new_mode == ALT_MODE_LAND) {
        c->land_start_ms = in->now_ms;
    }

    if (from_manual) {
        float rc_f  = clamp_f(in->rc_thr, ALT_THR_MIN_NORM, ALT_THR_MAX_NORM);
        float i_min = (new_mode == ALT_MODE_LAND)
                      ? ALT_VEL_I_LAND_MIN_NORM : -ALT_VEL_I_MAX_NORM;
        float i_max = (new_mode == ALT_MODE_LAND)
                      ? ALT_VEL_I_LAND_MAX_NORM : ALT_VEL_I_MAX_NORM;
        c->thr_hover = clamp_f(c->thr_hover, ALT_HOVER_MIN_NORM, ALT_HOVER_MAX_NORM);
        if ((new_mode == ALT_MODE_LAND) && (in->v_ms <= 0.3f) && (rc_f > c->thr_hover)) {
            c->thr_hover = clamp_f(rc_f, ALT_HOVER_MIN_NORM, ALT_HOVER_MAX_NORM);
        }
        c->vel_i        = clamp_f(rc_f - c->thr_hover, i_min, i_max);
        c->thr_corr_lpf = c->vel_i;
        c->acc_d_lpf    = in->a_filt_ms2;
        c->thr_last     = rc_f;
        c->thr_alt      = rc_f;
    } else if (new_mode == ALT_MODE_LAND) {
        float prev_hov  = c->thr_hover;
        c->thr_hover    = clamp_f(c->thr_hover + c->vel_i, ALT_HOVER_MIN_NORM, ALT_HOVER_MAX_NORM);
        float dh        = c->thr_hover - prev_hov;
        c->thr_corr_lpf -= dh;
        c->vel_i        = 0.0f;
    }
}

static float alt_sqrt_pos_vz(float err_m, float dt)
{
    float vz;
    if (ALT_POS_SQRT_ACCEL_MS2 > 0.0f) {
        float linear_dist = ALT_POS_SQRT_ACCEL_MS2 / (ALT_POS_P * ALT_POS_P);
        if (err_m > linear_dist) {
            vz = sqrtf(2.0f * ALT_POS_SQRT_ACCEL_MS2 * (err_m - (0.5f * linear_dist)));
        } else if (err_m < -linear_dist) {
            vz = -sqrtf(2.0f * ALT_POS_SQRT_ACCEL_MS2 * (-err_m - (0.5f * linear_dist)));
        } else {
            vz = ALT_POS_P * err_m;
        }
    } else {
        vz = ALT_POS_P * err_m;
    }
    if (dt > 0.0f) {
        float step_lim = fabsf(err_m) / dt;
        vz = clamp_f(vz, -step_lim, step_lim);
    }
    return clamp_f(vz, -ALT_VZ_DESC_MAX_MS, ALT_VZ_CLIMB_MAX_MS);
}

static float compute_stick_vz(alt_ctrl_t *c, float stick_raw, float h_m, float dt)
{
    if (c->fs_hold || c->ceiling_hold) {
        if (c->ceiling_hold && (c->h_sp_m > ALT_CEILING_M)) {
            c->h_sp_m = ALT_CEILING_M;
        }
        float vz_hold = alt_sqrt_pos_vz(c->h_sp_m - h_m, dt);
        if (c->ceiling_hold && (vz_hold > 0.0f) && (h_m >= ALT_CEILING_M)) {
            vz_hold = 0.0f;
        }
        return vz_hold;
    }

    float mid_lo = 0.5f - ALT_STICK_DB_NORM;
    float mid_hi = 0.5f + ALT_STICK_DB_NORM;

    if (stick_raw > mid_hi) {
        float span = THR_MAX_NORM - mid_hi;
        float u = (span > 0.001f) ? clamp_f((stick_raw - mid_hi) / span, 0.0f, 1.0f) : 0.0f;
        float vz = u * ALT_VZ_CLIMB_MAX_MS;
        c->h_sp_m = clamp_f(c->h_sp_m + (vz * dt),
                            h_m - ALT_H_SP_LEAD_MAX_M,
                            h_m + ALT_H_SP_LEAD_MAX_M);
        if (c->h_sp_m > ALT_CEILING_M) {
            c->h_sp_m = ALT_CEILING_M;
        }
        if (h_m >= ALT_CEILING_M) {
            return clamp_f(ALT_POS_P * (ALT_CEILING_M - h_m), -ALT_VZ_DESC_MAX_MS, 0.0f);
        }
        return vz;
    }

    if (stick_raw < mid_lo) {
        float span = mid_lo - ARM_THR_MAX_NORM;
        float u = (span > 0.001f) ? clamp_f((mid_lo - stick_raw) / span, 0.0f, 1.0f) : 0.0f;
        float vz = -u * ALT_VZ_DESC_MAX_MS;
        c->h_sp_m = clamp_f(c->h_sp_m + (vz * dt),
                            h_m - ALT_H_SP_LEAD_MAX_M,
                            h_m + ALT_H_SP_LEAD_MAX_M);
        return vz;
    }

    return alt_sqrt_pos_vz(c->h_sp_m - h_m, dt);
}

static float compute_tilt_comp(float thr_hover, float roll_deg, float pitch_deg)
{
    float r = clamp_f(fabsf(roll_deg), 0.0f, ALT_TILT_MAX_DEG) * ALT_DEG2RAD_F;
    float p = clamp_f(fabsf(pitch_deg), 0.0f, ALT_TILT_MAX_DEG) * ALT_DEG2RAD_F;
    float cos_t = clamp_f(fast_cosf(r) * fast_cosf(p), ALT_TILT_COS_MIN, 1.0f);
    if (thr_hover <= 0.0f) { return 0.0f; }
    return clamp_f(thr_hover * ((1.0f / cos_t) - 1.0f), 0.0f, ALT_TILT_COMP_MAX_NORM);
}

static float step_closed_loop(alt_ctrl_t *c, const alt_ctrl_in_t *in, float dt)
{
    float vz_target = (c->mode == ALT_MODE_LAND)
                      ? ALT_LAND_VZ_MS
                      : compute_stick_vz(c, in->stick_raw, in->h_m, dt);
    if (c->mode == ALT_MODE_LAND) {
        c->h_sp_m = in->h_m;
    }

    float dv_sp = vz_target - c->vz_sp_ms;
    if (dv_sp > 0.0f) {
        float max_up = ALT_VZ_ACCEL_UP_MS2 * dt;
        if (dv_sp > max_up) { dv_sp = max_up; }
    } else {
        float max_dn = -ALT_VZ_ACCEL_DOWN_MS2 * dt;
        if (dv_sp < max_dn) { dv_sp = max_dn; }
    }
    c->vz_sp_ms += dv_sp;
    float vz_sp = c->vz_sp_ms;

    float err_v   = vz_sp - in->v_ms;
    float p_gain  = in->high_vib ? (ALT_VEL_P * ALT_VEL_P_VIB_SCALE) : ALT_VEL_P;
    float p_term  = p_gain * err_v;
    float alpha_d = lpf_alpha(ALT_ACC_D_LPF_HZ, dt);
    c->acc_d_lpf += alpha_d * (in->a_filt_ms2 - c->acc_d_lpf);
    float d_term  = clamp_f(-ALT_VEL_D * c->acc_d_lpf,
                            -ALT_VEL_D_MAX_NORM, ALT_VEL_D_MAX_NORM);
    float tilt    = compute_tilt_comp(c->thr_hover, in->roll_deg, in->pitch_deg);

    float thr_lo   = ALT_THR_MIN_NORM;
    float thr_hi   = ALT_THR_MAX_NORM;
    float d_lo     = c->thr_hover - ALT_THR_DELTA_MAX_NORM;
    float d_hi     = (c->mode == ALT_MODE_LAND)
                     ? (c->thr_hover + ALT_LAND_THR_HEADROOM_NORM)
                     : (c->thr_hover + ALT_THR_DELTA_MAX_NORM);
    if ((c->mode == ALT_MODE_HOLD) && (d_lo > thr_lo)) { thr_lo = d_lo; }
    if (d_hi < thr_hi) { thr_hi = d_hi; }

    float corr_lo      = thr_lo - c->thr_hover;
    float corr_hi      = thr_hi - c->thr_hover;
    float raw_corr     = tilt + p_term + d_term + c->vel_i;
    float clamped_corr = clamp_f(raw_corr, corr_lo, corr_hi);
    float pre_cmd      = c->thr_hover + raw_corr;

    float back_calc = clamped_corr - raw_corr;
    if (((back_calc > 0.0f) && (c->vel_i > 0.0f)) ||
        ((back_calc < 0.0f) && (c->vel_i < 0.0f))) {
        back_calc = 0.0f;
    }

    bool sat_hi = (pre_cmd >= thr_hi) && (err_v > 0.0f);
    bool sat_lo = (pre_cmd <= thr_lo) && (err_v < 0.0f);

    {
        float i_min  = -ALT_VEL_I_MAX_NORM;
        float i_max  =  ALT_VEL_I_MAX_NORM;
        float i_gain = ALT_VEL_I;
        if (c->mode == ALT_MODE_HOLD) {
            if (in->high_vib) {
                i_gain = ALT_VEL_I * ALT_VEL_I_VIB_SCALE;
            }
        } else if (c->mode == ALT_MODE_LAND) {
            float i_req = ALT_THR_MIN_NORM - c->thr_hover;
            bool land_blocked = ((in->now_ms - c->land_start_ms) >= 1500U) &&
                                (err_v < -0.20f) &&
                                (fabsf(in->v_ms) <= ALT_LAND_DETECT_VZ_MS) &&
                                (fabsf(c->acc_d_lpf) <= ALT_LAND_DETECT_ACC_MS2);
            i_min  = (i_req < ALT_VEL_I_LAND_MIN_NORM) ? i_req : ALT_VEL_I_LAND_MIN_NORM;
            i_max  = ALT_VEL_I_LAND_MAX_NORM;
            i_gain = land_blocked ? (ALT_VEL_I * ALT_LAND_BLOCK_I_MULT) : ALT_VEL_I;
        }
        float di_err = (!sat_hi && !sat_lo) ? (i_gain * err_v) : 0.0f;
        float di_bc  = ALT_VEL_I_BACKCALC_KT * back_calc;
        c->vel_i = clamp_f(c->vel_i + ((di_err + di_bc) * dt), i_min, i_max);
    }

    if ((c->mode == ALT_MODE_HOLD) &&
        !c->ceiling_hold &&
        (ALT_HOVER_HOLD_TAU_S > 0.0f) &&
        (fabsf(c->h_sp_m - in->h_m) < ALT_HOVER_HOLD_ERR_M) &&
        (fabsf(in->v_ms) < ALT_HOVER_HOLD_VZ_MS)) {
        float dv      = c->vel_i * (dt / (ALT_HOVER_HOLD_TAU_S + dt));
        float new_hov = clamp_f(c->thr_hover + dv, ALT_HOVER_MIN_NORM, ALT_HOVER_MAX_NORM);
        float act_dv  = new_hov - c->thr_hover;
        c->thr_hover     = new_hov;
        c->vel_i         = clamp_f(c->vel_i - act_dv, -ALT_VEL_I_MAX_NORM, ALT_VEL_I_MAX_NORM);
        c->thr_corr_lpf -= act_dv;
        corr_lo          = thr_lo - c->thr_hover;
        corr_hi          = thr_hi - c->thr_hover;
    }

    float out_corr   = clamp_f(tilt + p_term + d_term + c->vel_i, corr_lo, corr_hi);
    float alpha_t    = lpf_alpha(ALT_THR_LPF_HZ, dt);
    c->thr_corr_lpf += alpha_t * (out_corr - c->thr_corr_lpf);

    float target_thr = clamp_f(c->thr_hover + c->thr_corr_lpf, thr_lo, thr_hi);
    float max_step   = ALT_THR_SLEW_NORM_S * dt;
    float slewed     = clamp_f(target_thr,
                               c->thr_last - max_step,
                               c->thr_last + max_step);
    c->thr_last = slewed;
    c->thr_alt  = slewed;
    return slewed;
}

void alt_ctrl_init(alt_ctrl_t *c)
{
    if (!c) { return; }
    (void)memset(c, 0, sizeof(*c));
    c->mode      = ALT_MODE_MANUAL;
    c->thr_hover = ALT_HOVER_DEFAULT_NORM;
    c->thr_alt   = 0.0f;
    c->thr_last  = 0.0f;
}

alt_ctrl_out_t alt_ctrl_step(alt_ctrl_t *c, const alt_ctrl_in_t *in)
{
    alt_ctrl_out_t out = { 0.0f, false };
    if (!c || !in) { return out; }

    if (!in->armed) {
        c->was_armed     = false;
        c->was_failsafe  = false;
        c->swb_armed_off = false;
        c->swd_armed_off = false;
        reset_armed_runtime(c, in->rc_thr, in->h_m);
        out.thr_out = clamp_thr(in->rc_thr);
        return out;
    }

    if (!c->was_armed) {
        c->was_armed     = true;
        c->was_failsafe  = false;
        c->swb_armed_off = false;
        c->swd_armed_off = false;
        reset_armed_runtime(c, in->rc_thr, in->h_m);
    }

    if (in->swb_has_ch && in->swb_seen_off && !in->swb_on) {
        c->swb_armed_off     = true;
        c->swb_abort_latched = false;
    } else if (!in->swb_on) {
        c->swb_abort_latched = false;
    }

    if (in->swd_has_ch && in->swd_seen_off && !in->swd_on) {
        c->swd_armed_off     = true;
        c->swd_abort_latched = false;
    } else if (!in->swd_on) {
        c->swd_abort_latched = false;
    }

    float dt = (in->dt > 0.0005f && in->dt < 0.1f) ? in->dt : CTRL_DT;
    bool est_ready = in->est_valid && in->baro_healthy;

    if (c->was_failsafe && !in->failsafe) {
        c->was_failsafe      = false;
        c->fs_landing        = false;
        c->ceiling_hold      = false;
        c->swb_armed_off     = false;
        c->swd_armed_off     = false;
        c->swb_abort_latched = false;
        c->swd_abort_latched = false;
        if ((c->mode == ALT_MODE_LAND) && est_ready) {
            enter_closed_loop(c, ALT_MODE_HOLD, in, false);
            c->fs_hold = true;
        } else if (c->mode != ALT_MODE_LANDED) {
            start_exit_blend(c, FAILSAFE_RECOVER_BLEND_MS);
        }
    }

    if (c->mode == ALT_MODE_LANDED) {
        c->vz_sp_ms     = 0.0f;
        c->thr_corr_lpf = 0.0f;
        c->thr_alt      = 0.0f;
        c->thr_last     = 0.0f;
        out.thr_out     = 0.0f;
        out.land_disarm = true;
        return out;
    }

    {
        bool inverted = ((fabsf(in->roll_deg) > ALT_CRASH_INV_ROLL_DEG) ||
                         (fabsf(in->pitch_deg) > ALT_CRASH_INV_PITCH_DEG)) &&
                        (fabsf(in->v_ms) < ALT_CRASH_INV_VZ_MS);
        if (inverted) {
            if (!c->crash_timing) {
                c->crash_timing   = true;
                c->crash_start_ms = in->now_ms;
            } else if ((in->now_ms - c->crash_start_ms) >= ALT_CRASH_INV_CONFIRM_MS) {
                c->mode         = ALT_MODE_LANDED;
                c->vz_sp_ms     = 0.0f;
                c->thr_corr_lpf = 0.0f;
                c->thr_alt      = 0.0f;
                c->thr_last     = 0.0f;
                out.thr_out     = 0.0f;
                out.land_disarm = true;
                return out;
            }
        } else {
            c->crash_timing = false;
        }
    }

    if (in->failsafe) {
        c->was_failsafe = true;
        c->fs_hold      = false;
        c->ceiling_hold = false;
        if (c->mode == ALT_MODE_LAND) {
            c->fs_landing = true;
            if (!est_ready || ((in->now_ms - c->land_start_ms) >= ALT_LAND_MAX_MS)) {
                reset_armed_runtime(c, in->rc_thr, in->h_m);
                out.thr_out = clamp_thr(in->rc_thr);
                return out;
            }
        } else if (est_ready && (in->rc_thr > ALT_LAND_ENTRY_MIN_NORM)) {
            enter_closed_loop(c, ALT_MODE_LAND, in, (c->mode == ALT_MODE_MANUAL));
            c->fs_landing = true;
        } else {
            reset_armed_runtime(c, in->rc_thr, in->h_m);
            out.thr_out = clamp_thr(in->rc_thr);
            return out;
        }
    } else {
        bool swb_req = in->swb_has_ch && in->swb_on && c->swb_armed_off && !c->swb_abort_latched;
        bool swd_req = in->swd_has_ch && in->swd_on && c->swd_armed_off && !c->swd_abort_latched;

        if (c->mode == ALT_MODE_LAND) {
            if (!est_ready) {
                c->swd_abort_latched = true;
                if (in->swb_on) { c->swb_abort_latched = true; }
                start_exit_blend(c, ALT_ABORT_BLEND_MS);
            } else if (in->stick_raw >= ALT_LAND_ABORT_THR_NORM) {
                c->swd_abort_latched = true;
                if (in->swb_on) { c->swb_abort_latched = true; }
                start_exit_blend(c, ALT_EXIT_BLEND_MS);
            } else if ((in->now_ms - c->land_start_ms) >= ALT_LAND_MAX_MS) {
                c->swd_abort_latched = true;
                if (in->swb_on) { c->swb_abort_latched = true; }
                start_exit_blend(c, ALT_ABORT_BLEND_MS);
            } else if (!swd_req) {
                if (swb_req) {
                    enter_closed_loop(c, ALT_MODE_HOLD, in, false);
                } else {
                    start_exit_blend(c, ALT_EXIT_BLEND_MS);
                }
            }
        } else if (c->mode == ALT_MODE_HOLD) {
            if (!est_ready) {
                if (!c->fs_hold && !c->ceiling_hold) {
                    c->swb_abort_latched = true;
                }
                start_exit_blend(c, ALT_ABORT_BLEND_MS);
            } else if (swd_req) {
                c->fs_hold      = false;
                c->ceiling_hold = false;
                enter_closed_loop(c, ALT_MODE_LAND, in, false);
            } else if (c->fs_hold) {
                if (swb_req) {
                    c->fs_hold = false;
                } else if ((in->stick_raw >= ALT_FS_HOLD_EXIT_MIN_NORM) &&
                           (in->stick_raw < (0.5f - ALT_STICK_DB_NORM))) {
                    start_exit_blend(c, FAILSAFE_RECOVER_BLEND_MS);
                }
            } else if (c->ceiling_hold) {
                if (swb_req) {
                    c->ceiling_hold = false;
                } else if ((in->stick_raw < (0.5f - ALT_STICK_DB_NORM)) ||
                           (in->rc_thr < (c->thr_hover - 0.040f))) {
                    start_exit_blend(c, ALT_EXIT_BLEND_MS);
                }
            } else if (!swb_req) {
                start_exit_blend(c, ALT_EXIT_BLEND_MS);
            }
        } else {
            if (est_ready) {
                if (swd_req && (in->rc_thr > ALT_LAND_ENTRY_MIN_NORM)) {
                    enter_closed_loop(c, ALT_MODE_LAND, in, true);
                } else if (swb_req && (in->rc_thr >= ALT_ENTRY_THR_MIN_NORM)) {
                    enter_closed_loop(c, ALT_MODE_HOLD, in, true);
                } else if ((in->h_m >= ALT_CEILING_M) &&
                           (in->rc_thr > ALT_ENTRY_THR_MIN_NORM) &&
                           (in->stick_raw >= (0.5f - ALT_STICK_DB_NORM)) &&
                           (in->rc_thr >= (c->thr_hover - 0.040f))) {
                    enter_closed_loop(c, ALT_MODE_HOLD, in, true);
                    c->h_sp_m = ALT_CEILING_M;
                    if (c->vz_sp_ms > 0.0f) {
                        c->vz_sp_ms = 0.0f;
                    }
                    if (c->vel_i > 0.0f) {
                        c->vel_i = 0.0f;
                    }
                    if (c->thr_corr_lpf > 0.0f) {
                        c->thr_corr_lpf = 0.0f;
                    }
                    c->ceiling_hold = true;
                }
            }
        }
    }

    if ((c->mode == ALT_MODE_HOLD) || (c->mode == ALT_MODE_LAND)) {
        float thr_cmd = step_closed_loop(c, in, dt);

        if (c->mode == ALT_MODE_LAND) {
            float land_thr = ALT_LAND_DETECT_THR_NORM;
            float rel_thr  = c->thr_hover - ALT_LAND_DETECT_REL_NORM;
            if (rel_thr < land_thr) { land_thr = rel_thr; }
            if (land_thr < (ALT_THR_MIN_NORM + 0.020f)) { land_thr = ALT_THR_MIN_NORM + 0.020f; }
            bool at_ground = (thr_cmd <= land_thr) &&
                             (fabsf(in->v_ms) <= ALT_LAND_DETECT_VZ_MS) &&
                             (fabsf(c->acc_d_lpf) <= ALT_LAND_DETECT_ACC_MS2);
            if (at_ground) {
                if (!c->touch_timing) {
                    c->touch_timing   = true;
                    c->touch_start_ms = in->now_ms;
                } else if ((in->now_ms - c->touch_start_ms) >= ALT_LAND_CONFIRM_MS) {
                    c->mode         = ALT_MODE_LANDED;
                    c->vz_sp_ms     = 0.0f;
                    c->thr_alt      = 0.0f;
                    c->thr_last     = 0.0f;
                    out.thr_out     = 0.0f;
                    out.land_disarm = true;
                    return out;
                }
            } else {
                c->touch_timing = false;
            }
        }

        out.thr_out = clamp_thr(thr_cmd);
        return out;
    }

    c->h_sp_m   = in->h_m;
    c->vz_sp_ms = 0.0f;

    float thr_out = in->rc_thr;
    if ((c->exit_rem_ms > 0U) && (c->exit_blend_ms > 0U)) {
        uint16_t dt_ms = (uint16_t)((dt * 1000.0f) + 0.5f);
        if (dt_ms < 1U) { dt_ms = 1U; }
        c->exit_rem_ms = (c->exit_rem_ms > dt_ms) ? (c->exit_rem_ms - dt_ms) : 0U;
        float alpha = (float)c->exit_rem_ms / (float)c->exit_blend_ms;
        thr_out = (alpha * c->exit_start) + ((1.0f - alpha) * in->rc_thr);
    } else if (est_ready &&
               (in->rc_thr >= ALT_HOVER_LEARN_MIN_NORM) &&
               (fabsf(in->v_ms) < 0.5f)) {
        float lpf_hz = in->high_vib ? (ALT_HOVER_LPF_HZ * ALT_VEL_I_VIB_SCALE) : ALT_HOVER_LPF_HZ;
        float ah = lpf_alpha(lpf_hz, dt);
        c->thr_hover = clamp_f(c->thr_hover + ah * (in->rc_thr - c->thr_hover),
                               ALT_HOVER_MIN_NORM, ALT_HOVER_MAX_NORM);
    }

    c->thr_alt  = thr_out;
    c->thr_last = thr_out;
    out.thr_out = clamp_thr(thr_out);
    return out;
}
