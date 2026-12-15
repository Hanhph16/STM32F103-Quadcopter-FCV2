#include "services/alt_estimator.h"
#include "services/fast_math.h"
#include "config/config.h"
#include <math.h>
#include <string.h>

#define ALT_DEG2RAD_F   0.0174532925f
#define ALT_TWO_PI_F    6.2831853072f

float alt_baro_pa_to_m(float press_pa, float ground_pa)
{
    if ((ground_pa <= 10000.0f) || (press_pa <= 10000.0f)) {
        return 0.0f;
    }
    float u = 1.0f - (press_pa / ground_pa);
    return 8435.775f * (u + 0.404853f * u * u);
}

float alt_accel_up_ms2(int16_t ax, int16_t ay, int16_t az,
                       float roll_grav_deg, float pitch_grav_deg,
                       float g_ref, bool rotate_yaw_180)
{
    float ax_g = (float)ax / ACCEL_LSB_PER_G;
    float ay_g = (float)ay / ACCEL_LSB_PER_G;
    float az_g = (float)az / ACCEL_LSB_PER_G;
    if (rotate_yaw_180) {
        ax_g = -ax_g;
        ay_g = -ay_g;
    }

    float r_rad = roll_grav_deg  * ALT_DEG2RAD_F;
    float p_rad = pitch_grav_deg * ALT_DEG2RAD_F;
    float sp = 0.0f, cp = 1.0f, sr = 0.0f, cr = 1.0f;
    fast_sincosf(p_rad, &sp, &cp);
    fast_sincosf(r_rad, &sr, &cr);

    float gr = ((g_ref >= 0.5f) && (g_ref <= 1.5f)) ? g_ref : 1.0f;
    float a_up_g = ax_g * sp + ay_g * cp * sr + az_g * cp * cr;
    return (a_up_g - gr) * ALT_GRAVITY_MS2;
}

static float clamp_f(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static void kf_reset_cov(alt_est_t *e, bool reset_bias_cov)
{
    e->p00 = ALT_KF_P0_H;
    e->p01 = 0.0f;
    e->p02 = 0.0f;
    e->p11 = ALT_KF_P0_V;
    e->p12 = 0.0f;
    if (reset_bias_cov) {
        e->p22 = ALT_KF_P0_B;
    }
}

void alt_est_init(alt_est_t *e)
{
    if (e == 0) {
        return;
    }
    memset(e, 0, sizeof(*e));
    kf_reset_cov(e, true);
}

void alt_est_reset(alt_est_t *e)
{
    alt_est_init(e);
}

void alt_est_start_session(alt_est_t *e, uint32_t now_ms)
{
    if (e == 0) {
        return;
    }
    memset(e, 0, sizeof(*e));
    kf_reset_cov(e, true);
    e->session_start_ms = now_ms;
    e->session_active   = true;
}

void alt_est_step(alt_est_t *e, uint32_t now_ms, float dt,
                  float a_up_ms2,
                  bool baro_ok, float baro_press_pa, uint32_t baro_sample_ms,
                  float thr_norm)
{
    if ((e == 0) || (dt <= 0.0f) || (dt > 0.1f)) {
        return;
    }

    e->a_up_ms2 = a_up_ms2;

    const float tau_lpf = 1.0f / (ALT_TWO_PI_F * ALT_ACCEL_LPF_HZ);
    const float tau_hp  = 1.0f / (ALT_TWO_PI_F * ALT_VIB_HP_HZ);
    const float al_lpf  = dt / (tau_lpf + dt);
    const float al_hp   = dt / (tau_hp  + dt);

    if (!baro_ok) {
        e->baro_age_ms  = 65535U;
        e->baro_healthy = false;
        e->est_valid    = false;
        e->a_filt_ms2   = 0.0f;
        return;
    }

    uint32_t age = (now_ms >= baro_sample_ms) ? (now_ms - baro_sample_ms) : 0U;
    e->baro_age_ms = (age > 65535U) ? 65535U : (uint16_t)age;

    if (age > ALT_BARO_TIMEOUT_MS) {
        e->baro_healthy = false;
        e->est_valid    = false;
        e->a_filt_ms2   = 0.0f;
        return;
    }

    e->baro_healthy = true;

    bool baro_new = (!e->has_last_baro) || (baro_sample_ms != e->last_baro_ms);
    if (baro_new) {
        e->last_baro_ms  = baro_sample_ms;
        e->has_last_baro = true;
    }

    if (!e->ground_ready) {
        if (!e->session_active) {
            e->session_start_ms = now_ms;
            e->session_active   = true;
        }
        e->a_hp_ref += al_hp  * (a_up_ms2  - e->a_hp_ref);
        e->a_lpf1   += al_lpf * (a_up_ms2  - e->a_lpf1);
        e->a_lpf2   += al_lpf * (e->a_lpf1 - e->a_lpf2);

        if (baro_new) {
            if (e->gnd_cnt == 0U) {
                e->gnd_base_pa   = baro_press_pa;
                e->gnd_delta_sum = 0.0f;
            } else {
                e->gnd_delta_sum += (baro_press_pa - e->gnd_base_pa);
            }
            if (e->gnd_cnt < 65535U) {
                e->gnd_cnt++;
            }
        }

        float cur_gnd_pa = (e->gnd_cnt > 0U)
                         ? (e->gnd_base_pa + (e->gnd_delta_sum / (float)e->gnd_cnt))
                         : baro_press_pa;
        e->baro_alt_m = alt_baro_pa_to_m(baro_press_pa, cur_gnd_pa);

        uint32_t elapsed = now_ms - e->session_start_ms;
        bool time_done  = (elapsed >= ALT_GROUND_AVG_MS) && (e->gnd_cnt >= 1U);
        bool early_done = (thr_norm > ALT_GROUND_EARLY_THR_NORM) &&
                          (e->gnd_cnt >= ALT_GROUND_MIN_SAMPLES);
        if (time_done || early_done) {
            e->ground_pa         = cur_gnd_pa;
            e->ground_ready      = true;
            e->air_cushion_guard = true;
            e->h_m             = alt_baro_pa_to_m(baro_press_pa, e->ground_pa);
            e->v_ms            = 0.0f;
            e->b_ms2           = 0.0f;
            e->baro_alt_m      = e->h_m;
            e->a_filt_ms2      = 0.0f;
            e->vib_ms2         = 0.0f;
            e->high_vib        = false;
            e->consec_outliers = 0U;
            kf_reset_cov(e, true);
            e->est_valid       = true;
        }
        return;
    }

    if (!e->est_valid) {
        if (baro_new) {
            float baro_z = alt_baro_pa_to_m(baro_press_pa, e->ground_pa);
            e->baro_alt_m      = baro_z;
            e->h_m             = baro_z;
            e->v_ms            = 0.0f;
            e->consec_outliers = 0U;
            kf_reset_cov(e, false);
            e->est_valid       = true;
        }
        return;
    }

    e->a_hp_ref += al_hp * (a_up_ms2 - e->a_hp_ref);
    float inst_vib = fabsf(a_up_ms2 - e->a_hp_ref);
    float tau_env  = (inst_vib > e->vib_ms2) ? ALT_VIB_ATK_S : ALT_VIB_REL_S;
    e->vib_ms2 += (dt / (tau_env + dt)) * (inst_vib - e->vib_ms2);
    e->high_vib = (e->vib_ms2 > ALT_VIB_THRESH_MS2);

    e->a_lpf1 += al_lpf * (a_up_ms2  - e->a_lpf1);
    e->a_lpf2 += al_lpf * (e->a_lpf1 - e->a_lpf2);

    float vex = e->vib_ms2 - ALT_VIB_THRESH_MS2;
    if (vex < 0.0f) {
        vex = 0.0f;
    }
    float vr        = vex / ALT_VIB_SCALE_MS2;
    float mult_raw  = 1.0f + (vr * vr);
    float mult_qa   = (mult_raw > ALT_KF_QA_MAX_MULT)   ? ALT_KF_QA_MAX_MULT   : mult_raw;
    float mult_fade = (mult_raw > ALT_KF_FADE_MAX_MULT) ? ALT_KF_FADE_MAX_MULT : mult_raw;
    float qa        = ALT_KF_QA_BASE * mult_qa;
    float qb        = ALT_KF_QB_BASE / mult_fade;
    float w_acc     = 1.0f;
    if (mult_fade > ALT_KF_VIB_FADE_MULT) {
        float rf = ALT_KF_VIB_FADE_MULT / mult_fade;
        w_acc = rf * rf;
        if (w_acc < ALT_KF_W_ACC_MIN) {
            w_acc = ALT_KF_W_ACC_MIN;
        }
    }

    float dt2    = 0.5f * dt * dt;
    float a_unw  = e->a_lpf2 - e->b_ms2;
    float a_corr = w_acc * a_unw;
    e->a_filt_ms2 = a_corr;
    e->h_m  += (e->v_ms * dt) + (a_corr * dt2);
    e->v_ms  = clamp_f(e->v_ms + (a_corr * dt), -ALT_VZ_MAX_MS, ALT_VZ_MAX_MS);

    float dt_b  = w_acc * dt;
    float dt2_b = w_acc * dt2;
    float fp00 = e->p00 + (dt * e->p01) - (dt2_b * e->p02);
    float fp01 = e->p01 + (dt * e->p11) - (dt2_b * e->p12);
    float fp02 = e->p02 + (dt * e->p12) - (dt2_b * e->p22);
    float fp11 = e->p11 - (dt_b * e->p12);
    float fp12 = e->p12 - (dt_b * e->p22);
    float fp22 = e->p22;

    float dt3 = dt * dt * dt;
    e->p00 = clamp_f(fp00 + (dt * fp01) - (dt2_b * fp02) + (qa * dt3 * (1.0f / 3.0f)), 1e-6f, 100.0f);
    e->p01 = fp01 + (dt * fp11) - (dt2_b * fp12) + (qa * dt2);
    e->p02 = fp02 - (dt2_b * fp22);
    e->p11 = clamp_f(fp11 - (dt_b * fp12) + (qa * dt), 1e-6f, 100.0f);
    e->p12 = fp12 - (dt_b * fp22);
    e->p22 = clamp_f(fp22 + (qb * dt), 1e-7f, 4.0f);

    if (baro_new) {
        float baro_z = alt_baro_pa_to_m(baro_press_pa, e->ground_pa);
        e->baro_alt_m = baro_z;

        bool cushion_skip = false;
        bool cushion_freeze_bias = false;
        if (e->air_cushion_guard) {
            if (thr_norm > ALT_AIR_CUSHION_MID_THR) {
                if ((baro_z >= ALT_AIR_CUSHION_EXIT_M) ||
                    ((baro_z >= 0.0f) && (fabsf(e->h_m - baro_z) <= ALT_AIR_CUSHION_BAND_M))) {
                    e->air_cushion_guard = false;
                } else if (baro_z < ALT_AIR_CUSHION_BAND_M) {
                    cushion_skip = true;
                    cushion_freeze_bias = true;
                }
            } else if (baro_z < -ALT_AIR_CUSHION_BAND_M) {
                baro_z = 0.0f;
                cushion_freeze_bias = true;
            }
        }

        if (cushion_skip) {
            e->consec_outliers = 0U;
        } else {
            float err = baro_z - e->h_m;

            if (fabsf(err) > ALT_BARO_OUTLIER_M) {
                if (e->outlier_cnt < 65535U) {
                    e->outlier_cnt++;
                }
                if (e->consec_outliers < 255U) {
                    e->consec_outliers++;
                }
                if (e->consec_outliers >= ALT_BARO_OUTLIER_RESET) {
                    e->h_m             = baro_z;
                    e->v_ms            = 0.0f;
                    e->consec_outliers = 0U;
                    kf_reset_cov(e, false);
                }
            } else {
                e->consec_outliers = 0U;

                float s     = e->p00 + ALT_KF_R_BARO;
                float inv_s = 1.0f / s;
                float k0    = e->p00 * inv_s;
                float k1    = e->p01 * inv_s;
                float k2    = ((mult_fade >= ALT_KF_VIB_FADE_MULT) || cushion_freeze_bias)
                              ? 0.0f : (e->p02 * inv_s);

                e->h_m   += k0 * err;
                e->v_ms   = clamp_f(e->v_ms + (k1 * err), -ALT_VZ_MAX_MS, ALT_VZ_MAX_MS);
                e->b_ms2  = clamp_f(e->b_ms2 + (k2 * err), -ALT_BIAS_MAX_MS2, ALT_BIAS_MAX_MS2);

                float op00 = e->p00;
                float op01 = e->p01;
                float op02 = e->p02;
                float omk0 = 1.0f - k0;

                e->p00 = clamp_f((omk0 * omk0 * op00) + (k0 * k0 * ALT_KF_R_BARO), 1e-6f, 100.0f);
                e->p01 = omk0 * op01;
                e->p02 = omk0 * op02;
                e->p11 = clamp_f(e->p11 - (2.0f * k1 * op01) + (k1 * k1 * s), 1e-6f, 100.0f);
                e->p12 = e->p12 - (k1 * op02);
                e->p22 = clamp_f(e->p22 - (2.0f * k2 * op02) + (k2 * k2 * s), 1e-7f, 4.0f);
            }
        }
    }
}

uint8_t alt_est_build_flags(const alt_est_t *e,
                            bool swb_on, bool swd_on,
                            bool swb_seen_off, bool swd_seen_off)
{
    uint8_t f = 0U;
    if (e != 0) {
        if (e->baro_healthy) { f |= (uint8_t)ALT_FLAG_BARO_HEALTHY; }
        if (e->est_valid)    { f |= (uint8_t)ALT_FLAG_EST_VALID; }
        if (e->ground_ready) { f |= (uint8_t)ALT_FLAG_GROUND_READY; }
        if (e->high_vib)     { f |= (uint8_t)ALT_FLAG_HIGH_VIB; }
    }
    if (swb_on)       { f |= (uint8_t)ALT_FLAG_SWB_ON; }
    if (swd_on)       { f |= (uint8_t)ALT_FLAG_SWD_ON; }
    if (swb_seen_off) { f |= (uint8_t)ALT_FLAG_SWB_SEEN_OFF; }
    if (swd_seen_off) { f |= (uint8_t)ALT_FLAG_SWD_SEEN_OFF; }
    return f;
}
