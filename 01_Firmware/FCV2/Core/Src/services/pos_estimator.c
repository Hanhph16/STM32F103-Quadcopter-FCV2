#include "services/pos_estimator.h"
#include "services/fast_math.h"
#include "config/config.h"
#include <string.h>

#define POS_DEG2RAD_F    0.0174532925f
#define POS_TWO_PI_F     6.2831853072f
#define POS_DEG_E7_TO_M  0.01113195f

static float clamp_f(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

void pos_accel_ne_ms2(int16_t ax, int16_t ay, int16_t az,
                      float roll_grav_deg, float pitch_grav_deg,
                      float heading_deg, bool rotate_yaw_180,
                      float *a_north_ms2, float *a_east_ms2)
{
    float ax_g = (float)ax / ACCEL_LSB_PER_G;
    float ay_g = (float)ay / ACCEL_LSB_PER_G;
    float az_g = (float)az / ACCEL_LSB_PER_G;
    if (rotate_yaw_180) {
        ax_g = -ax_g;
        ay_g = -ay_g;
    }

    float r_rad = roll_grav_deg  * POS_DEG2RAD_F;
    float p_rad = pitch_grav_deg * POS_DEG2RAD_F;
    float h_rad = heading_deg    * POS_DEG2RAD_F;

    float cr = 1.0f, sr = 0.0f, cp = 1.0f, sp = 0.0f, cpsi = 1.0f, spsi = 0.0f;
    fast_sincosf(r_rad, &sr, &cr);
    fast_sincosf(p_rad, &sp, &cp);
    fast_sincosf(h_rad, &spsi, &cpsi);

    float y1      = ay_g * cr - az_g * sr;
    float z1      = ay_g * sr + az_g * cr;
    float a_fwd_g = ax_g * cp - z1   * sp;
    float a_lft_g = y1;

    float an = (a_fwd_g * cpsi + a_lft_g * spsi) * ALT_GRAVITY_MS2;
    float ae = (a_fwd_g * spsi - a_lft_g * cpsi) * ALT_GRAVITY_MS2;

    if (a_north_ms2 != 0) { *a_north_ms2 = an; }
    if (a_east_ms2  != 0) { *a_east_ms2  = ae; }
}

void pos_gps_to_ne(int32_t lat_e7, int32_t lon_e7,
                   int32_t origin_lat_e7, int32_t origin_lon_e7,
                   float lon_scale, float *n_m, float *e_m)
{
    int32_t dlat = lat_e7 - origin_lat_e7;
    int32_t dlon = lon_e7 - origin_lon_e7;
    if (n_m != 0) { *n_m = (float)dlat * POS_DEG_E7_TO_M; }
    if (e_m != 0) { *e_m = (float)dlon * POS_DEG_E7_TO_M * lon_scale; }
}

void pos_gps_vel_ne(int32_t spd_cms, int32_t crs_cdeg,
                    float *vn_ms, float *ve_ms)
{
    float spd = (float)spd_cms * 0.01f;
    float rad = (float)crs_cdeg * 0.01f * POS_DEG2RAD_F;
    float s = 0.0f, c = 1.0f;
    fast_sincosf(rad, &s, &c);
    if (vn_ms != 0) { *vn_ms = spd * c; }
    if (ve_ms != 0) { *ve_ms = spd * s; }
}

static float pos_filter_gps_dt(uint32_t dms)
{
    if ((dms >= 180U) && (dms <= 220U)) { return 0.200f; }
    if ((dms >= 90U)  && (dms <= 110U)) { return 0.100f; }
    if ((dms >= 225U) && (dms <= 275U)) { return 0.250f; }
    return clamp_f((float)dms * 0.001f, 0.05f, 0.50f);
}

static void pos_axis_predict(float *p, float *v, float a_corr, float dt)
{
    *p += (*v) * dt + 0.5f * a_corr * dt * dt;
    *v  = clamp_f(*v + a_corr * dt, -POS_VEL_MAX_MS, POS_VEL_MAX_MS);
}

static void pos_axis_correct(float *p, float *v, float *b,
                             float gp, float gv, float dt_gps,
                             bool freeze_bias, float corr_boost)
{
    float err_p = gp - (*p);
    float err_v = gv - (*v);
    float dp    = clamp_f(POS_KP_POS * err_p * dt_gps * corr_boost, -5.0f, 5.0f);
    float dv    = clamp_f((POS_KI_POS * err_p + POS_KP_VEL * err_v) * dt_gps * corr_boost,
                          -3.0f, 3.0f);
    *p += dp;
    *v  = clamp_f(*v + dv, -POS_VEL_MAX_MS, POS_VEL_MAX_MS);
    if (!freeze_bias) {
        *b = clamp_f(*b - (POS_KB_POS * err_p + POS_KB_VEL * err_v) * dt_gps,
                     -POS_BIAS_MAX_MS2, POS_BIAS_MAX_MS2);
    }
}

static bool gps_input_is_healthy(const pos_gps_in_t *gps)
{
    if (gps == 0) {
        return false;
    }
    return (gps->fix >= 1U) &&
           (gps->sats >= POS_GPS_MIN_SATS) &&
           (gps->hdop_x100 > 0U) &&
           (gps->hdop_x100 <= POS_GPS_MAX_HDOP) &&
           (gps->rmc_valid != 0U);
}

void pos_est_init(pos_est_t *e)
{
    if (e == 0) {
        return;
    }
    memset(e, 0, sizeof(*e));
    e->lon_scale = 1.0f;
}

void pos_est_start_session(pos_est_t *e, uint32_t now_ms)
{
    (void)now_ms;
    pos_est_init(e);
    if (e != 0) {
        e->session_active = true;
    }
}

void pos_est_step(pos_est_t *e, uint32_t now_ms, float dt,
                  float a_north_ms2, float a_east_ms2,
                  bool heading_valid, bool high_vib,
                  const pos_gps_in_t *gps)
{
    if ((e == 0) || (dt <= 0.0f) || (dt > 0.2f)) {
        return;
    }

    if (!e->lpf_inited) {
        e->an_lpf1     = a_north_ms2;
        e->ae_lpf1     = a_east_ms2;
        e->an_filt_ms2 = a_north_ms2;
        e->ae_filt_ms2 = a_east_ms2;
        e->lpf_inited  = true;
    } else {
        float rc = 1.0f / (POS_TWO_PI_F * POS_ACCEL_LPF_HZ);
        float k  = dt / (rc + dt);
        e->an_lpf1     += k * (a_north_ms2 - e->an_lpf1);
        e->ae_lpf1     += k * (a_east_ms2  - e->ae_lpf1);
        e->an_filt_ms2 += k * (e->an_lpf1  - e->an_filt_ms2);
        e->ae_filt_ms2 += k * (e->ae_lpf1  - e->ae_filt_ms2);
    }

    if (e->origin_set) {
        if (heading_valid) {
            float w_acc  = high_vib ? 0.25f : 1.0f;
            float a_corr_n = (e->an_filt_ms2 - e->bn_ms2) * w_acc;
            float a_corr_e = (e->ae_filt_ms2 - e->be_ms2) * w_acc;
            pos_axis_predict(&e->pn_m, &e->vn_ms, a_corr_n, dt);
            pos_axis_predict(&e->pe_m, &e->ve_ms, a_corr_e, dt);
        } else {
            pos_axis_predict(&e->pn_m, &e->vn_ms, 0.0f, dt);
            pos_axis_predict(&e->pe_m, &e->ve_ms, 0.0f, dt);
            float damp = 1.0f - (0.5f * dt);
            if (damp < 0.0f) { damp = 0.0f; }
            e->vn_ms *= damp;
            e->ve_ms *= damp;
        }
    }

    uint8_t glitch_flag = 0U;
    if ((gps != 0) && (gps->last_fix_ms != 0U) && (gps->last_fix_ms != e->last_gps_ms)) {
        if (gps_input_is_healthy(gps)) {
            float gvn = 0.0f, gve = 0.0f;
            pos_gps_vel_ne(gps->spd_cms, gps->crs_cdeg, &gvn, &gve);

            if (!e->origin_set) {
                e->origin_lat_e7 = gps->lat_e7;
                e->origin_lon_e7 = gps->lon_e7;
                float ls = fast_cosf(((float)gps->lat_e7 * 1e-7f) * POS_DEG2RAD_F);
                e->lon_scale   = (ls >= 0.1f) ? ls : 0.1f;
                e->origin_set  = true;
                e->pn_m        = 0.0f;
                e->pe_m        = 0.0f;
                e->vn_ms       = gvn;
                e->ve_ms       = gve;
                e->bn_ms2      = 0.0f;
                e->be_ms2      = 0.0f;
                e->gps_n_m     = 0.0f;
                e->gps_e_m     = 0.0f;
                e->glitch_cnt  = 0U;
                e->gps_healthy = true;
            } else {
                float gn = 0.0f, ge = 0.0f;
                pos_gps_to_ne(gps->lat_e7, gps->lon_e7,
                              e->origin_lat_e7, e->origin_lon_e7, e->lon_scale,
                              &gn, &ge);
                e->gps_n_m = gn;
                e->gps_e_m = ge;

                if (!e->gps_healthy) {
                    e->pn_m        = gn;
                    e->pe_m        = ge;
                    e->vn_ms       = gvn;
                    e->ve_ms       = gve;
                    e->glitch_cnt  = 0U;
                    e->gps_healthy = true;
                } else {
                    float dn    = gn - e->pn_m;
                    float de    = ge - e->pe_m;
                    float dist2 = dn * dn + de * de;
                    if (dist2 > (POS_GPS_GLITCH_M * POS_GPS_GLITCH_M)) {
                        glitch_flag = POS_FLAG_GLITCH;
                        if (e->glitch_cnt < 255U) {
                            e->glitch_cnt++;
                        }
                        if (e->glitch_cnt >= POS_GPS_GLITCH_RESET) {
                            e->pn_m       = gn;
                            e->pe_m       = ge;
                            e->vn_ms      = gvn;
                            e->ve_ms      = gve;
                            e->glitch_cnt = 0U;
                        }
                    } else {
                        uint32_t dms     = gps->last_fix_ms - e->last_gps_ms;
                        float dt_gps     = pos_filter_gps_dt(dms);
                        float corr_boost = high_vib ? 1.5f : 1.0f;
                        bool freeze      = high_vib || !heading_valid;
                        e->glitch_cnt    = 0U;
                        pos_axis_correct(&e->pn_m, &e->vn_ms, &e->bn_ms2, gn, gvn, dt_gps, freeze, corr_boost);
                        pos_axis_correct(&e->pe_m, &e->ve_ms, &e->be_ms2, ge, gve, dt_gps, freeze, corr_boost);
                    }
                }
            }
            e->last_gps_ms = gps->last_fix_ms;
        }
    }

    if ((e->last_gps_ms == 0U) || ((now_ms - e->last_gps_ms) > POS_GPS_TIMEOUT_MS)) {
        if (e->gps_healthy) {
            e->gps_healthy = false;
        }
        if (e->origin_set && heading_valid) {
            float damp = 1.0f - (0.5f * dt);
            if (damp < 0.0f) { damp = 0.0f; }
            e->vn_ms *= damp;
            e->ve_ms *= damp;
        }
    }

    e->pos_valid = e->origin_set && e->gps_healthy && heading_valid;

    uint8_t fl = glitch_flag;
    if (e->origin_set)  { fl |= POS_FLAG_ORIGIN; }
    if (e->gps_healthy) { fl |= POS_FLAG_GPS_OK; }
    if (heading_valid)  { fl |= POS_FLAG_HDG_OK; }
    if (e->pos_valid)   { fl |= POS_FLAG_VALID; }
    if (high_vib)       { fl |= POS_FLAG_HIGH_VIB; }
    e->flags = fl;
}
