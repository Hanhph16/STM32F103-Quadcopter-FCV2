#include "services/attitude.h"
#include "services/fast_math.h"
#include "config/config.h"
#include <math.h>

#define DEG2RAD_F  0.0174532925f
#define RAD2DEG_F  57.29577951f
#define TWO_PI_F   6.283185307f

static int64_t  s_sum_gx = 0;
static int64_t  s_sum_gy = 0;
static int64_t  s_sum_gz = 0;
static int64_t  s_sum_ax = 0;
static int64_t  s_sum_ay = 0;
static int64_t  s_sum_az = 0;
static uint16_t s_cal_cnt = 0U;
static float    s_bias_gx = 0.0f;
static float    s_bias_gy = 0.0f;
static float    s_bias_gz = 0.0f;
static float    s_roll_trim_deg  = 0.0f;
static float    s_pitch_trim_deg = 0.0f;
static float    s_accel_g_ref    = 1.0f;

static float    s_roll_deg  = 0.0f;
static float    s_pitch_deg = 0.0f;
static float    s_yaw_deg   = 0.0f;
static float    s_heading_deg   = 0.0f;
static bool     s_heading_valid = false;
static float    s_rate_filt[3] = {0.0f, 0.0f, 0.0f};
static float    s_acc_lpf1[3]  = {0.0f, 0.0f, 0.0f};
static float    s_acc_lpf2[3]  = {0.0f, 0.0f, 0.0f};
static bool     s_ang_inited = false;

static float wrap_360_f(float deg)
{
    while (deg < 0.0f) {
        deg += 360.0f;
    }
    while (deg >= 360.0f) {
        deg -= 360.0f;
    }
    return deg;
}

static float wrap_180_f(float deg)
{
    while (deg < -180.0f) {
        deg += 360.0f;
    }
    while (deg >= 180.0f) {
        deg -= 360.0f;
    }
    return deg;
}

void attitude_calibrate_begin(void)
{
    s_sum_gx         = 0;
    s_sum_gy         = 0;
    s_sum_gz         = 0;
    s_sum_ax         = 0;
    s_sum_ay         = 0;
    s_sum_az         = 0;
    s_cal_cnt        = 0U;
    s_bias_gx        = 0.0f;
    s_bias_gy        = 0.0f;
    s_bias_gz        = 0.0f;
    s_roll_trim_deg  = 0.0f;
    s_pitch_trim_deg = 0.0f;
    s_accel_g_ref    = 1.0f;
    attitude_reset();
}

bool attitude_calibrate_step(const imu_raw_t *r)
{
    if (r == 0) {
        return false;
    }
    if (s_cal_cnt < GYRO_CALIB_SAMPLES) {
        s_sum_gx += (int64_t)r->gx;
        s_sum_gy += (int64_t)r->gy;
        s_sum_gz += (int64_t)r->gz;
        s_sum_ax += (int64_t)r->ax;
        s_sum_ay += (int64_t)r->ay;
        s_sum_az += (int64_t)r->az;
        s_cal_cnt++;
    }
    if (s_cal_cnt >= GYRO_CALIB_SAMPLES) {
        float inv = 1.0f / (float)GYRO_CALIB_SAMPLES;
        s_bias_gx = (float)s_sum_gx * inv;
        s_bias_gy = (float)s_sum_gy * inv;
        s_bias_gz = (float)s_sum_gz * inv;

#if IMU_ROTATE_YAW_180
        float ax_g = -((float)s_sum_ax * inv) / ACCEL_LSB_PER_G;
        float ay_g = -((float)s_sum_ay * inv) / ACCEL_LSB_PER_G;
#else
        float ax_g =  ((float)s_sum_ax * inv) / ACCEL_LSB_PER_G;
        float ay_g =  ((float)s_sum_ay * inv) / ACCEL_LSB_PER_G;
#endif
        float az_g    = ((float)s_sum_az * inv) / ACCEL_LSB_PER_G;
        float amag_sq = ax_g * ax_g + ay_g * ay_g + az_g * az_g;
        if ((amag_sq >= 0.64f) && (amag_sq <= 1.44f)) {
            s_accel_g_ref = sqrtf(amag_sq);
            float denom_r = sqrtf(ax_g * ax_g + az_g * az_g);
            float denom_p = sqrtf(ay_g * ay_g + az_g * az_g);
            if (denom_r > 0.05f) {
                float r_trim = fast_atan2f(ay_g, denom_r) * RAD2DEG_F;
                if (fabsf(r_trim) <= 20.0f) {
                    s_roll_trim_deg = r_trim;
                }
            }
            if (denom_p > 0.05f) {
                float p_trim = fast_atan2f(ax_g, denom_p) * RAD2DEG_F;
                if (fabsf(p_trim) <= 20.0f) {
                    s_pitch_trim_deg = p_trim;
                }
            }
        }
        return true;
    }
    return false;
}

void attitude_get_gyro_bias(int32_t bias_raw[3])
{
    bias_raw[0] = (int32_t)(s_bias_gx + ((s_bias_gx >= 0.0f) ? 0.5f : -0.5f));
    bias_raw[1] = (int32_t)(s_bias_gy + ((s_bias_gy >= 0.0f) ? 0.5f : -0.5f));
    bias_raw[2] = (int32_t)(s_bias_gz + ((s_bias_gz >= 0.0f) ? 0.5f : -0.5f));
}

float attitude_get_accel_g_ref(void)
{
    return s_accel_g_ref;
}

void attitude_get_level_trim(float *roll_trim_deg, float *pitch_trim_deg)
{
    if (roll_trim_deg != 0)  { *roll_trim_deg  = s_roll_trim_deg; }
    if (pitch_trim_deg != 0) { *pitch_trim_deg = s_pitch_trim_deg; }
}

uint16_t attitude_calibrate_progress_pct(void)
{
    uint32_t pct = ((uint32_t)s_cal_cnt * 100U) / GYRO_CALIB_SAMPLES;
    return (pct > 100U) ? 100U : (uint16_t)pct;
}

void attitude_reset(void)
{
    s_roll_deg      = 0.0f;
    s_pitch_deg     = 0.0f;
    s_yaw_deg       = 0.0f;
    s_heading_deg   = 0.0f;
    s_heading_valid = false;
    s_rate_filt[0]  = 0.0f;
    s_rate_filt[1]  = 0.0f;
    s_rate_filt[2]  = 0.0f;
    s_acc_lpf1[0]   = 0.0f;
    s_acc_lpf1[1]   = 0.0f;
    s_acc_lpf1[2]   = 0.0f;
    s_acc_lpf2[0]   = 0.0f;
    s_acc_lpf2[1]   = 0.0f;
    s_acc_lpf2[2]   = 0.0f;
    s_ang_inited    = false;
}

void attitude_update(const imu_raw_t *r, float dt, att_t *out)
{
    if ((r == 0) || (dt <= 0.0f)) {
        return;
    }
#if IMU_ROTATE_YAW_180
    float body_gx_lsb = -((float)r->gx - s_bias_gx);
    float body_gy_lsb = -((float)r->gy - s_bias_gy);
    float ax_g        = -(float)r->ax / ACCEL_LSB_PER_G;
    float ay_g        = -(float)r->ay / ACCEL_LSB_PER_G;
#else
    float body_gx_lsb =  ((float)r->gx - s_bias_gx);
    float body_gy_lsb =  ((float)r->gy - s_bias_gy);
    float ax_g        =  (float)r->ax / ACCEL_LSB_PER_G;
    float ay_g        =  (float)r->ay / ACCEL_LSB_PER_G;
#endif
    float raw_gx =  body_gx_lsb / GYRO_LSB_PER_DPS;
    float raw_gy = -body_gy_lsb / GYRO_LSB_PER_DPS;
    float raw_gz = -((float)r->gz - s_bias_gz) / GYRO_LSB_PER_DPS;

    s_rate_filt[0] = 0.7f * s_rate_filt[0] + 0.3f * raw_gx;
    s_rate_filt[1] = 0.7f * s_rate_filt[1] + 0.3f * raw_gy;
    s_rate_filt[2] = 0.7f * s_rate_filt[2] + 0.3f * raw_gz;

    float az_g = (float)r->az / ACCEL_LSB_PER_G;
    float raw_amag_sq = ax_g * ax_g + ay_g * ay_g + az_g * az_g;

    if (!s_ang_inited) {
        s_acc_lpf1[0] = ax_g; s_acc_lpf1[1] = ay_g; s_acc_lpf1[2] = az_g;
        s_acc_lpf2[0] = ax_g; s_acc_lpf2[1] = ay_g; s_acc_lpf2[2] = az_g;
    } else {
        float rc = 1.0f / (TWO_PI_F * ATT_ACCEL_LPF_HZ);
        float k  = dt / (rc + dt);
        s_acc_lpf1[0] += k * (ax_g - s_acc_lpf1[0]);
        s_acc_lpf1[1] += k * (ay_g - s_acc_lpf1[1]);
        s_acc_lpf1[2] += k * (az_g - s_acc_lpf1[2]);
        s_acc_lpf2[0] += k * (s_acc_lpf1[0] - s_acc_lpf2[0]);
        s_acc_lpf2[1] += k * (s_acc_lpf1[1] - s_acc_lpf2[1]);
        s_acc_lpf2[2] += k * (s_acc_lpf1[2] - s_acc_lpf2[2]);
    }

    float fx = s_acc_lpf2[0];
    float fy = s_acc_lpf2[1];
    float fz = s_acc_lpf2[2];
    float amag_sq = fx * fx + fy * fy + fz * fz;

    bool accel_ok = (raw_amag_sq <= ATT_ACCEL_SHOCK_G_SQ) && (amag_sq >= 0.64f) && (amag_sq <= 1.44f);
    float roll_acc  = 0.0f;
    float pitch_acc = 0.0f;
    if (accel_ok) {
        float denom_r = sqrtf(fx * fx + fz * fz);
        float denom_p = sqrtf(fy * fy + fz * fz);
        if (denom_r > 0.05f) {
            roll_acc = fast_atan2f(fy, denom_r) * RAD2DEG_F - s_roll_trim_deg;
        }
        if (denom_p > 0.05f) {
            pitch_acc = fast_atan2f(fx, denom_p) * RAD2DEG_F - s_pitch_trim_deg;
        }
    }

    if (!s_ang_inited) {
        if (accel_ok) {
            s_roll_deg  = roll_acc;
            s_pitch_deg = pitch_acc;
        }
        s_ang_inited = true;
    } else {
        s_roll_deg  += raw_gx * dt;
        s_pitch_deg += raw_gy * dt;
        s_yaw_deg   += raw_gz * dt;
        if (s_heading_valid) {
            s_heading_deg = wrap_360_f(s_heading_deg + raw_gz * dt);
        }

        float sin_dyaw   = fast_sinf(raw_gz * dt * DEG2RAD_F);
        float prev_roll  = s_roll_deg;
        float prev_pitch = s_pitch_deg;
        s_roll_deg  += prev_pitch * sin_dyaw;
        s_pitch_deg -= prev_roll  * sin_dyaw;

        if (accel_ok) {
            float alpha = COMP_GYRO_WEIGHT;
            s_roll_deg  = alpha * s_roll_deg  + (1.0f - alpha) * roll_acc;
            s_pitch_deg = alpha * s_pitch_deg + (1.0f - alpha) * pitch_acc;
        }
    }

    if (out != 0) {
        out->roll_deg      = s_roll_deg;
        out->pitch_deg     = s_pitch_deg;
        out->yaw_deg       = s_yaw_deg;
        out->heading_deg   = s_heading_deg;
        out->heading_valid = s_heading_valid;
        out->rate_dps[0]   = s_rate_filt[0];
        out->rate_dps[1]   = s_rate_filt[1];
        out->rate_dps[2]   = s_rate_filt[2];
    }
}

void attitude_invalidate_heading(void)
{
    s_heading_valid = false;
    s_heading_deg   = 0.0f;
}

void attitude_fuse_yaw(float mag_hdg_deg, float gain, bool mag_valid)
{
    if (!mag_valid) {
        return;
    }
    float m = wrap_360_f(mag_hdg_deg);
    if (!s_heading_valid) {
        s_heading_deg   = m;
        s_heading_valid = true;
        return;
    }
    if (gain < 0.0f) { gain = 0.0f; }
    if (gain > 1.0f) { gain = 1.0f; }
    float err = wrap_180_f(m - s_heading_deg);
    s_heading_deg = wrap_360_f(s_heading_deg + gain * err);
}
