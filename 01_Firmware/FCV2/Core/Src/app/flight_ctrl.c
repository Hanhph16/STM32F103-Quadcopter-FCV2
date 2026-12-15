#include "app/flight_ctrl.h"
#include "config/config.h"
#include "services/mixer.h"

#if !defined(HOST_TEST)
#include "main.h"
#include "i2c.h"
#include "platform/time.h"
#include "platform/diag.h"
#include "platform/safety.h"
#include "platform/i2c_bus.h"
#include "platform/uart_link.h"
#include "drivers/mpu6050.h"
#include "drivers/ms5611.h"
#include "drivers/ssd1306.h"
#include "drivers/ppm_in.h"
#include "drivers/esc_out.h"
#if FEATURE_GPS
#include "drivers/gps_nmea.h"
#endif
#if FEATURE_COMPASS
#include "drivers/compass.h"
#endif
#include "app/ui_display.h"
#include "app/telemetry.h"
#include "services/alt_estimator.h"
#if FEATURE_ALT_HOLD
#include "services/alt_ctrl.h"
#endif
#if FEATURE_POS_EST && FEATURE_GPS && FEATURE_COMPASS
#include "services/pos_estimator.h"
#if FEATURE_POS_CTRL && FEATURE_ALT_HOLD
#include "services/pos_ctrl.h"
#endif
#endif
#endif

static fc_sm_t s_sm;

static float clamp_f(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static void sm_reset_flight_flags(fc_sm_t *sm)
{
    sm->iterm_gate_open = false;
    sm->iterm_open_ms   = 0U;
    sm->prev_mix_clip   = MIXER_CLIP_NONE;
    sm->prev_u_roll     = 0.0f;
    sm->prev_u_pitch    = 0.0f;
    sm->prev_u_yaw      = 0.0f;
}

static arm_block_reason_t eval_arm_block_reason(const fc_sm_t *sm, bool rc_ok,
                                                const rc_arm_sw_t *swa,
                                                bool imu_stale, bool imu_healthy,
                                                bool low_thr)
{
    if (!sm->mpu_ok) {
        return ARM_BLOCK_CAM_BIEN_LOI;
    }
    if (!sm->calib_done) {
        return ARM_BLOCK_CHUA_CALIB;
    }
    if (imu_stale || !imu_healthy || (sm->imu_consec_err >= IMU_ERR_DISARM_LIMIT)) {
        return ARM_BLOCK_IMU_XAU;
    }
    if (!rc_ok) {
        return ARM_BLOCK_KHONG_RC;
    }
    if ((swa == 0) || !swa->has_ch5) {
        return ARM_BLOCK_THIEU_CH5;
    }
    if (!sm->swa_seen_off && swa->raw_on) {
        return ARM_BLOCK_SWA_CHUA_THAY_OFF;
    }
    if (!swa->stable_on) {
        return ARM_BLOCK_SWA_OFF;
    }
    if (!low_thr) {
        return ARM_BLOCK_GA_CAO;
    }
    return ARM_BLOCK_OK;
}

void fc_sm_init(fc_sm_t *sm, uint32_t now_ms)
{
    sm->state                 = FC_STATE_BOOT;
    sm->mpu_ok                = false;
    sm->baro_ok               = false;
    sm->oled_ok               = false;
    sm->calib_done            = false;
    sm->state_enter_ms        = now_ms;
    sm->arm_hold_start_ms     = 0U;
    sm->disarm_hold_start_ms  = 0U;
    sm->failsafe_start_ms  = 0U;
    sm->failsafe_start_thr = 0.0f;
    sm->imu_consec_err        = 0U;
    sm->arm_gesture_stage     = 0U;
    sm->flight_mode           = RC_MODE_ANGLE;
    sm->swa_seen_off          = false;
    sm->arm_block_reason      = ARM_BLOCK_CHUA_CALIB;
    sm->last_imu_ms           = now_ms;
    sm->has_imu_sample        = false;
    sm->kill_req              = false;
    sm->fs_auto_land_active   = false;
    sm->fs_rc_ok_frames       = 0U;
    sm->fs_last_frame         = 0U;
    sm_reset_flight_flags(sm);
}

fc_state_t fc_sm_step(fc_sm_t *sm, uint32_t now_ms, const rc_cmd_t *rc,
                      bool rc_alive, const rc_arm_sw_t *swa,
                      bool imu_fresh, bool imu_healthy, float *out_thr)
{
    float thr  = 0.0f;
    bool rc_ok = rc_alive && (rc != 0) && rc->valid;

    if (imu_fresh) {
        if (imu_healthy) {
            sm->imu_consec_err = 0U;
            sm->last_imu_ms    = now_ms;
            sm->has_imu_sample = true;
        } else if (sm->imu_consec_err < 255U) {
            sm->imu_consec_err++;
        }
    }

    bool imu_stale = (!sm->has_imu_sample) || ((now_ms - sm->last_imu_ms) >= IMU_STALE_MS);

    sm->flight_mode = RC_MODE_ANGLE;

    bool low_thr    = rc_ok && (rc->thr <= ARM_THR_MAX_NORM);
    bool yaw_left   = rc_ok && (rc->yaw <= -0.8f);
    bool yaw_right  = rc_ok && (rc->yaw >= 0.8f);
    bool yaw_center = rc_ok && (rc->yaw >= -0.2f) && (rc->yaw <= 0.2f);
    bool swa_kill   = (ARM_SW_DISARM_IN_FLIGHT != 0) && (swa != 0) && swa->has_ch5 && swa->off_kill;

    if (!rc_ok || (swa == 0) || !swa->has_ch5) {
        sm->swa_seen_off = false;
    } else if ((sm->state == FC_STATE_DISARMED) && !swa->raw_on) {
        sm->swa_seen_off = true;
    }

    if (sm->state == FC_STATE_DISARMED) {
        sm_reset_flight_flags(sm);
        sm->arm_block_reason = eval_arm_block_reason(sm, rc_ok, swa, imu_stale, imu_healthy, low_thr);
        if (sm->arm_block_reason != ARM_BLOCK_OK) {
            sm->arm_gesture_stage = 0U;
            sm->arm_hold_start_ms = 0U;
        } else if (sm->arm_gesture_stage == 0U) {
            if (yaw_left) {
                if (sm->arm_hold_start_ms == 0U) {
                    sm->arm_hold_start_ms = now_ms;
                } else if ((now_ms - sm->arm_hold_start_ms) >= 100U) {
                    sm->arm_gesture_stage = 1U;
                    sm->arm_hold_start_ms = 0U;
                }
            } else {
                sm->arm_hold_start_ms = 0U;
            }
        } else {
            if (yaw_center) {
                sm->state              = FC_STATE_ARMED;
                sm->arm_gesture_stage  = 0U;
                sm->disarm_hold_start_ms = 0U;
                sm->state_enter_ms     = now_ms;
                sm->failsafe_start_thr = 0.0f;
                sm->arm_block_reason   = ARM_BLOCK_OK;
                thr                    = 0.0f;
            }
        }
    } else if (sm->state == FC_STATE_ARMED) {
        sm->arm_block_reason = ARM_BLOCK_OK;
        if (imu_stale || (sm->imu_consec_err >= IMU_ERR_DISARM_LIMIT)) {
            sm->state          = FC_STATE_DISARMED;
            sm->state_enter_ms = now_ms;
            sm->kill_req       = true;
            sm->swa_seen_off   = false;
            sm_reset_flight_flags(sm);
            thr                = 0.0f;
        } else if (swa_kill) {
            sm->state          = FC_STATE_DISARMED;
            sm->state_enter_ms = now_ms;
            sm->kill_req       = true;
            sm->swa_seen_off   = false;
            sm_reset_flight_flags(sm);
            thr                = 0.0f;
        } else if (!rc_ok) {
            sm->state               = FC_STATE_FAILSAFE;
            sm->failsafe_start_ms   = now_ms;
            sm->state_enter_ms      = now_ms;
            sm->swa_seen_off        = false;
            if (sm->failsafe_start_thr > FAILSAFE_START_THR_MAX_NORM) {
                sm->failsafe_start_thr = FAILSAFE_START_THR_MAX_NORM;
            }
            sm->fs_auto_land_active = false;
            sm->fs_rc_ok_frames     = 0U;
            sm->fs_last_frame       = 0U;
            thr                     = sm->failsafe_start_thr;
        } else if (low_thr && yaw_right) {
            if (sm->disarm_hold_start_ms == 0U) {
                sm->disarm_hold_start_ms = now_ms;
            }
            if ((now_ms - sm->disarm_hold_start_ms) >= 100U) {
                sm->state                = FC_STATE_DISARMED;
                sm->disarm_hold_start_ms = 0U;
                sm->state_enter_ms       = now_ms;
                sm->swa_seen_off         = false;
                sm_reset_flight_flags(sm);
                thr                      = 0.0f;
            } else {
                thr                    = rc->thr;
                sm->failsafe_start_thr = thr;
            }
        } else {
            sm->disarm_hold_start_ms = 0U;
            sm->flight_mode          = RC_MODE_ANGLE;
            thr                      = rc->thr;
            sm->failsafe_start_thr   = thr;
        }
    } else if (sm->state == FC_STATE_FAILSAFE) {
        if (imu_stale || (sm->imu_consec_err >= IMU_ERR_DISARM_LIMIT)) {
            sm->state               = FC_STATE_DISARMED;
            sm->state_enter_ms      = now_ms;
            sm->kill_req            = true;
            sm->swa_seen_off        = false;
            sm->fs_auto_land_active = false;
            sm->fs_rc_ok_frames     = 0U;
            sm->fs_last_frame       = 0U;
            sm_reset_flight_flags(sm);
            thr                     = 0.0f;
        } else if (swa_kill) {
            sm->state               = FC_STATE_DISARMED;
            sm->state_enter_ms      = now_ms;
            sm->kill_req            = true;
            sm->swa_seen_off        = false;
            sm->fs_auto_land_active = false;
            sm->fs_rc_ok_frames     = 0U;
            sm->fs_last_frame       = 0U;
            sm_reset_flight_flags(sm);
            thr                     = 0.0f;
        } else if (low_thr && yaw_right) {
            sm->state               = FC_STATE_DISARMED;
            sm->state_enter_ms      = now_ms;
            sm->swa_seen_off        = false;
            sm->fs_auto_land_active = false;
            sm->fs_rc_ok_frames     = 0U;
            sm->fs_last_frame       = 0U;
            sm_reset_flight_flags(sm);
            thr                     = 0.0f;
        } else {
            if (rc_ok && (swa != 0) && swa->has_ch5 && swa->raw_on) {
                if ((sm->fs_rc_ok_frames == 0U) || (rc->frame_cnt != sm->fs_last_frame)) {
                    sm->fs_last_frame = rc->frame_cnt;
                    if (sm->fs_rc_ok_frames < 255U) {
                        sm->fs_rc_ok_frames++;
                    }
                }
            } else {
                sm->fs_rc_ok_frames = 0U;
                sm->fs_last_frame   = 0U;
            }

            if ((sm->fs_rc_ok_frames >= FAILSAFE_RECOVER_FRAMES) && (swa != 0) && swa->stable_on) {
                sm->state               = FC_STATE_ARMED;
                sm->state_enter_ms      = now_ms;
                sm->disarm_hold_start_ms = 0U;
                sm->fs_auto_land_active = false;
                sm->fs_rc_ok_frames     = 0U;
                sm->fs_last_frame       = 0U;
                sm->arm_block_reason    = ARM_BLOCK_OK;
                thr                     = rc->thr;
                sm->failsafe_start_thr  = thr;
            } else {
                uint32_t fs_limit_ms = sm->fs_auto_land_active ? ALT_LAND_MAX_MS : FAILSAFE_DESCENT_MS;
                uint32_t elapsed     = now_ms - sm->failsafe_start_ms;
                if (elapsed >= fs_limit_ms) {
                    sm->state               = FC_STATE_DISARMED;
                    sm->state_enter_ms      = now_ms;
                    sm->swa_seen_off        = false;
                    sm->fs_auto_land_active = false;
                    sm->fs_rc_ok_frames     = 0U;
                    sm->fs_last_frame       = 0U;
                    sm_reset_flight_flags(sm);
                    thr                     = 0.0f;
                } else {
                    float start_thr = sm->failsafe_start_thr;
                    if (start_thr > FAILSAFE_START_THR_MAX_NORM) {
                        start_thr = FAILSAFE_START_THR_MAX_NORM;
                    }
                    float end_thr    = (start_thr < FAILSAFE_LAND_THR_NORM) ? start_thr : FAILSAFE_LAND_THR_NORM;
                    uint32_t ramp_el = (elapsed > FAILSAFE_DESCENT_MS) ? FAILSAFE_DESCENT_MS : elapsed;
                    float drop       = (start_thr - end_thr) * ((float)ramp_el / (float)FAILSAFE_DESCENT_MS);
                    thr              = start_thr - drop;
                }
            }
        }
        if (sm->state == FC_STATE_DISARMED) {
            sm->arm_block_reason = eval_arm_block_reason(sm, rc_ok, swa, imu_stale, imu_healthy, low_thr);
        }
    } else {
        sm_reset_flight_flags(sm);
        sm->arm_block_reason = eval_arm_block_reason(sm, rc_ok, swa, imu_stale, imu_healthy, low_thr);
        thr                  = 0.0f;
    }

    if (out_thr != 0) {
        *out_thr = thr;
    }
    return sm->state;
}

void fc_compute_flight_outputs_ex(fc_sm_t *sm, uint32_t now_ms, float sm_thr,
                                  const rc_cmd_t *rc, const att_t *att,
                                  pid_t_ *pid_roll, pid_t_ *pid_pitch, pid_t_ *pid_yaw,
                                  float angle_p, float dt,
                                  float pos_roll_deg, float pos_pitch_deg,
                                  uint16_t motor_dshot[4])
{
    if ((sm == 0) || (att == 0) || (pid_roll == 0) || (pid_pitch == 0) ||
        (pid_yaw == 0) || (motor_dshot == 0)) {
        return;
    }

    if ((sm->state != FC_STATE_ARMED) && (sm->state != FC_STATE_FAILSAFE)) {
        pid_reset(pid_roll);
        pid_reset(pid_pitch);
        pid_reset(pid_yaw);
        sm_reset_flight_flags(sm);
        motor_dshot[0] = DSHOT_CMD_DISARM;
        motor_dshot[1] = DSHOT_CMD_DISARM;
        motor_dshot[2] = DSHOT_CMD_DISARM;
        motor_dshot[3] = DSHOT_CMD_DISARM;
        return;
    }

    if (((sm->state == FC_STATE_ARMED) || (sm->state == FC_STATE_FAILSAFE)) &&
        (sm_thr <= ARM_THR_MAX_NORM)) {
        pid_reset(pid_roll);
        pid_reset(pid_pitch);
        pid_reset(pid_yaw);
        sm_reset_flight_flags(sm);
        uint16_t idle_dshot = (uint16_t)(DSHOT_THROTTLE_MIN +
            (uint16_t)((MOTOR_IDLE_NORM * (float)DSHOT_THROTTLE_SPAN) + 0.5f));
        motor_dshot[0] = idle_dshot;
        motor_dshot[1] = idle_dshot;
        motor_dshot[2] = idle_dshot;
        motor_dshot[3] = idle_dshot;
        return;
    }

    float stick_roll  = 0.0f;
    float stick_pitch = 0.0f;
    float stick_yaw   = 0.0f;

    if ((sm->state == FC_STATE_ARMED) && (rc != 0) && rc->valid) {
        stick_roll  = rc->roll;
        stick_pitch = rc->pitch;
        stick_yaw   = rc->yaw;
    }

    float roll_ang_sp  = clamp_f(( stick_roll  * MAX_ANGLE_DEG) + pos_roll_deg,
                                 -MAX_ANGLE_DEG, MAX_ANGLE_DEG);
    float pitch_ang_sp = clamp_f((-stick_pitch * MAX_ANGLE_DEG) + pos_pitch_deg,
                                 -MAX_ANGLE_DEG, MAX_ANGLE_DEG);
    float roll_sp_dps  = clamp_f((roll_ang_sp  - att->roll_deg)  * angle_p, -MAX_RATE_DPS, MAX_RATE_DPS);
    float pitch_sp_dps = clamp_f((pitch_ang_sp - att->pitch_deg) * angle_p, -MAX_RATE_DPS, MAX_RATE_DPS);
    float yaw_sp_dps   = stick_yaw * MAX_RATE_DPS;

    if (sm_thr >= ITERM_GATE_OPEN_NORM) {
        if (!sm->iterm_gate_open) {
            sm->iterm_gate_open = true;
            sm->iterm_open_ms   = now_ms;
        }
    } else if (sm_thr < (ITERM_GATE_OPEN_NORM - ITERM_GATE_HYST_NORM)) {
        sm->iterm_gate_open = false;
        sm->iterm_open_ms   = 0U;
        pid_clear_i(pid_roll);
        pid_clear_i(pid_pitch);
        pid_clear_i(pid_yaw);
    }

    float i_gain = 0.0f;
    if (sm->iterm_gate_open) {
        uint32_t el = now_ms - sm->iterm_open_ms;
        i_gain = (el >= ITERM_RAMP_MS) ? 1.0f : ((float)el / (float)ITERM_RAMP_MS);
    }

    float err_r = roll_sp_dps  - att->rate_dps[0];
    float err_p = pitch_sp_dps - att->rate_dps[1];
    float err_y = yaw_sp_dps   - att->rate_dps[2];

    bool freeze_r = (sm->prev_mix_clip != MIXER_CLIP_NONE) && ((err_r * sm->prev_u_roll)  > 0.0f);
    bool freeze_p = (sm->prev_mix_clip != MIXER_CLIP_NONE) && ((err_p * sm->prev_u_pitch) > 0.0f);
    bool freeze_y = (sm->prev_mix_clip != MIXER_CLIP_NONE) && ((err_y * sm->prev_u_yaw)   > 0.0f);

    float u_roll  = pid_step_ex(pid_roll,  roll_sp_dps,  att->rate_dps[0], dt, i_gain, freeze_r);
    float u_pitch = pid_step_ex(pid_pitch, pitch_sp_dps, att->rate_dps[1], dt, i_gain, freeze_p);
    float u_yaw   = pid_step_ex(pid_yaw,   yaw_sp_dps,   att->rate_dps[2], dt, i_gain, freeze_y);

    sm->prev_u_roll  = u_roll;
    sm->prev_u_pitch = u_pitch;
    sm->prev_u_yaw   = u_yaw;

    sm->prev_mix_clip = mixer_quad_x_ex(sm_thr, -u_roll, -u_pitch, -u_yaw, 1, motor_dshot);
}

void fc_compute_flight_outputs(fc_sm_t *sm, uint32_t now_ms, float sm_thr,
                               const rc_cmd_t *rc, const att_t *att,
                               pid_t_ *pid_roll, pid_t_ *pid_pitch, pid_t_ *pid_yaw,
                               float angle_p, float dt, uint16_t motor_dshot[4])
{
    fc_compute_flight_outputs_ex(sm, now_ms, sm_thr, rc, att,
                                 pid_roll, pid_pitch, pid_yaw,
                                 angle_p, dt, 0.0f, 0.0f, motor_dshot);
}

float fc_map_throttle(float raw_thr)
{
    if (raw_thr <= ARM_THR_MAX_NORM) {
        return (raw_thr < 0.0f) ? 0.0f : raw_thr;
    }
    if (raw_thr >= 1.0f) {
        return THR_MAX_NORM;
    }

    float out;
    if (raw_thr <= 0.5f) {
        float t = (raw_thr - 0.5f) / (0.5f - ARM_THR_MAX_NORM);
        float f = (1.0f - THR_CURVE_EXPO_LO) * t + THR_CURVE_EXPO_LO * t * t * t;
        out = THR_CURVE_MID_NORM + (THR_CURVE_MID_NORM - ARM_THR_MAX_NORM) * f;
    } else {
        float t = (raw_thr - 0.5f) / 0.5f;
        float f = (1.0f - THR_CURVE_EXPO_HI) * t + THR_CURVE_EXPO_HI * t * t * t;
        out = THR_CURVE_MID_NORM + (THR_MAX_NORM - THR_CURVE_MID_NORM) * f;
    }
    return clamp_f(out, 0.0f, THR_MAX_NORM);
}

#if !defined(HOST_TEST)

static imu_raw_t   s_raw;
static att_t       s_att;
static rc_cmd_t    s_rc;
static rc_arm_sw_t s_swa;
static rc_sw2_t    s_swb;
static rc_sw2_t    s_swd;
static const rc_sw2_cfg_t s_swb_cfg = {
    .ch              = ALT_SW_CH,
    .on_us           = ALT_SW_ON_US,
    .off_us          = ALT_SW_OFF_US,
    .debounce_frames = ALT_SW_FRAMES,
    .active_high     = (ALT_SW_ACTIVE_HIGH != 0)
};
static const rc_sw2_cfg_t s_swd_cfg = {
    .ch              = LAND_SW_CH,
    .on_us           = LAND_SW_ON_US,
    .off_us          = LAND_SW_OFF_US,
    .debounce_frames = LAND_SW_FRAMES,
    .active_high     = (LAND_SW_ACTIVE_HIGH != 0)
};
#if FEATURE_ALT_EST
static alt_est_t   s_alt_est;
static bool        s_alt_active = false;
#if FEATURE_ALT_HOLD
static alt_ctrl_t  s_alt_ctrl;
#endif
#endif
#if FEATURE_POS_EST && FEATURE_GPS && FEATURE_COMPASS
static pos_est_t   s_pos_est;
static bool        s_pos_active = false;
#if FEATURE_POS_CTRL && FEATURE_ALT_HOLD
static pos_ctrl_t  s_pos_ctrl;
#endif
#endif
static ppm_frame_t s_ppm_dbg;
static pid_t_      s_pid_roll;
static pid_t_      s_pid_pitch;
static pid_t_      s_pid_yaw;
static float       s_angle_p     = ANGLE_P;
static uint32_t    s_last_led_ms = 0U;
static uint16_t    s_mot_out[4]  = {DSHOT_CMD_DISARM, DSHOT_CMD_DISARM, DSHOT_CMD_DISARM, DSHOT_CMD_DISARM};
static bool        s_imu_waiting = false;
static bool        s_has_ppm     = false;
#if FEATURE_COMPASS
static uint32_t    s_mag_last_fused_ok = 0U;
static uint32_t    s_mag_last_cal_ok   = 0U;
static uint32_t    s_mag_cal_hold_ms   = 0U;
static uint16_t    s_mag_hdg_cdeg      = 0U;
static uint16_t    s_mag_norm_mg       = 0U;
#endif

static int32_t round_i32(float v)
{
    return (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
}

#if FEATURE_ALT_EST
static void alt_est_sync_active(uint32_t now_ms)
{
    bool armed_now = (s_sm.state == FC_STATE_ARMED) || (s_sm.state == FC_STATE_FAILSAFE);
    if (armed_now && !s_alt_active) {
        s_alt_active = true;
        alt_est_start_session(&s_alt_est, now_ms);
#if FEATURE_ALT_HOLD
        s_alt_ctrl.was_armed     = false;
        s_alt_ctrl.swb_armed_off = false;
        s_alt_ctrl.swd_armed_off = false;
#endif
    } else if (!armed_now && s_alt_active) {
        s_alt_active = false;
        alt_est_reset(&s_alt_est);
    }
}
#endif

#if FEATURE_POS_EST && FEATURE_GPS && FEATURE_COMPASS
static void pos_est_sync_active(uint32_t now_ms)
{
    bool armed_now = (s_sm.state == FC_STATE_ARMED) || (s_sm.state == FC_STATE_FAILSAFE);
    if (armed_now && !s_pos_active) {
        s_pos_active = true;
        pos_est_start_session(&s_pos_est, now_ms);
#if FEATURE_POS_CTRL && FEATURE_ALT_HOLD
        pos_ctrl_init(&s_pos_ctrl);
#endif
    } else if (!armed_now && s_pos_active) {
        s_pos_active = false;
        pos_est_init(&s_pos_est);
#if FEATURE_POS_CTRL && FEATURE_ALT_HOLD
        pos_ctrl_init(&s_pos_ctrl);
#endif
    }
}
#endif

static void init_pids(void)
{
    s_pid_roll.kp  = PID_ROLL_PITCH_P;
    s_pid_roll.ki  = PID_ROLL_PITCH_I;
    s_pid_roll.kd  = PID_ROLL_PITCH_D;
    s_pid_roll.i_lim    = I_LIM_ROLLPITCH;
    s_pid_roll.out_lim  = PID_OUT_LIM;
    s_pid_roll.d_lpf_hz = PID_D_LPF_HZ;
    pid_reset(&s_pid_roll);

    s_pid_pitch.kp = PID_ROLL_PITCH_P;
    s_pid_pitch.ki = PID_ROLL_PITCH_I;
    s_pid_pitch.kd = PID_ROLL_PITCH_D;
    s_pid_pitch.i_lim    = I_LIM_ROLLPITCH;
    s_pid_pitch.out_lim  = PID_OUT_LIM;
    s_pid_pitch.d_lpf_hz = PID_D_LPF_HZ;
    pid_reset(&s_pid_pitch);

    s_pid_yaw.kp   = PID_YAW_P;
    s_pid_yaw.ki   = PID_YAW_I;
    s_pid_yaw.kd   = PID_YAW_D;
    s_pid_yaw.i_lim    = I_LIM_YAW;
    s_pid_yaw.out_lim  = PID_OUT_LIM;
    s_pid_yaw.d_lpf_hz = 0.0f;
    pid_reset(&s_pid_yaw);

    s_angle_p = ANGLE_P;
}

static void task_led(fc_state_t st, uint32_t now_ms)
{
    uint32_t half_period = 500U;
    if (st == FC_STATE_SENSOR_CHECK) {
        half_period = s_sm.mpu_ok ? 250U : 100U;
    } else if (st == FC_STATE_GYRO_CALIB) {
        half_period = 125U;
    } else if (st == FC_STATE_ARMED) {
        half_period = 0U;
    } else if (st == FC_STATE_FAILSAFE) {
        half_period = 100U;
    }

    if (half_period == 0U) {
        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
        return;
    }
    if ((now_ms - s_last_led_ms) >= half_period) {
        s_last_led_ms = now_ms;
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
}

static void handle_kill_if_requested(void)
{
    if (!s_sm.kill_req) {
        return;
    }
    s_sm.kill_req = false;
    s_mot_out[0]  = DSHOT_CMD_DISARM;
    s_mot_out[1]  = DSHOT_CMD_DISARM;
    s_mot_out[2]  = DSHOT_CMD_DISARM;
    s_mot_out[3]  = DSHOT_CMD_DISARM;
    pid_reset(&s_pid_roll);
    pid_reset(&s_pid_pitch);
    pid_reset(&s_pid_yaw);
    esc_out_kill();
}

void fc_init(void)
{
    time_init();
    diag_init();
    safety_init();
    esc_out_init();
    i2c_bus_init(&hi2c2);
    uart_link_init();
#if FEATURE_GPS
    gps_init();
#endif
    ppm_in_init();
    telemetry_init();
    attitude_reset();
    init_pids();
    rc_arm_sw_init(&s_swa);
    rc_sw2_init(&s_swb);
    rc_sw2_init(&s_swd);
#if FEATURE_ALT_EST
    alt_est_init(&s_alt_est);
    s_alt_active = false;
#if FEATURE_ALT_HOLD
    alt_ctrl_init(&s_alt_ctrl);
#endif
#endif
#if FEATURE_POS_EST && FEATURE_GPS && FEATURE_COMPASS
    pos_est_init(&s_pos_est);
    s_pos_active = false;
#if FEATURE_POS_CTRL && FEATURE_ALT_HOLD
    pos_ctrl_init(&s_pos_ctrl);
#endif
#endif

    fc_sm_init(&s_sm, millis());
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DBG_LOOP_GPIO_Port, DBG_LOOP_Pin, GPIO_PIN_RESET);

    safety_feed();
    s_sm.oled_ok = ssd1306_init();
    ui_display_init(s_sm.oled_ok);

    safety_feed();
    s_sm.mpu_ok = mpu6050_init();

#if FEATURE_BARO
    safety_feed();
    s_sm.baro_ok = ms5611_init();
#endif

#if FEATURE_COMPASS
    safety_feed();
    s_mag_last_fused_ok = 0U;
    s_mag_last_cal_ok   = 0U;
    s_mag_cal_hold_ms   = 0U;
    s_mag_hdg_cdeg      = 0U;
    s_mag_norm_mg       = 0U;
    for (uint8_t mag_try = 0U; mag_try < 3U; mag_try++) {
        if (compass_init()) {
            break;
        }
        uint32_t mag_wait_t0 = millis();
        while ((millis() - mag_wait_t0) < 20U) {
            safety_feed();
        }
    }
#endif

    i2c_bus_enable_queue(true);
    i2c_bus_sample_idle_pins();

    s_sm.state          = FC_STATE_SENSOR_CHECK;
    s_sm.state_enter_ms = millis();
    s_last_led_ms       = s_sm.state_enter_ms;
    s_imu_waiting       = false;
}

void fc_loop(void)
{
    uint32_t t0       = cycles();
    uint32_t now      = millis();
    bool     ctrl_ran = false;

    i2c_bus_poll();
    uart_link_poll();
#if FEATURE_GPS
    gps_poll(now, (s_sm.state != FC_STATE_ARMED) && (s_sm.state != FC_STATE_FAILSAFE));
#endif
#if FEATURE_BARO
    if (s_sm.baro_ok) {
        ms5611_task();
    }
#endif
#if FEATURE_COMPASS
    if (g_mag.ok != 0U) {
        compass_task(now);
    }
#endif
    task_led(s_sm.state, now);

    bool rc_ok = rc_input_get(&s_rc);
    s_has_ppm  = ppm_in_get(&s_ppm_dbg);
    rc_arm_sw_update(&s_swa, &s_rc, rc_ok, now);
    rc_sw2_update(&s_swb, &s_swb_cfg, &s_rc, rc_ok);
    rc_sw2_update(&s_swd, &s_swd_cfg, &s_rc, rc_ok);

#if FEATURE_COMPASS
    if (s_sm.state == FC_STATE_DISARMED) {
        if (g_mag_cal.state == (uint8_t)COMPASS_CAL_RUNNING) {
            if (s_swa.raw_on || (g_mag.ok == 0U)) {
                compass_cal_abort(&g_mag_cal);
            } else {
                if (g_mag.read_ok != s_mag_last_cal_ok) {
                    s_mag_last_cal_ok = g_mag.read_ok;
                    (void)compass_cal_feed(&g_mag_cal, g_mag.mx, g_mag.my, g_mag.mz);
                }
                if ((now - g_mag_cal.start_ms) >= COMPASS_CAL_DUR_MS) {
                    float ox = 0.0f, oy = 0.0f, oz = 0.0f;
                    if (compass_cal_evaluate(&g_mag_cal, &ox, &oy, &oz) &&
                        esc_out_is_zero() &&
                        compass_flash_save(ox, oy, oz)) {
                        g_mag_cal.off_x      = ox;
                        g_mag_cal.off_y      = oy;
                        g_mag_cal.off_z      = oz;
                        g_mag_cal.from_flash = 1U;
                        g_mag_cal.state      = (uint8_t)COMPASS_CAL_DONE_OK;
                        g_mag_cal.done_ms    = now;
                        attitude_invalidate_heading();
                    } else {
                        g_mag_cal.state   = (uint8_t)COMPASS_CAL_DONE_ERR;
                        g_mag_cal.done_ms = now;
                    }
                }
            }
            s_sm.arm_gesture_stage = 0U;
            s_sm.arm_hold_start_ms = 0U;
            esc_out_all_min();
        } else if ((g_mag_cal.state == (uint8_t)COMPASS_CAL_DONE_OK) ||
                   (g_mag_cal.state == (uint8_t)COMPASS_CAL_DONE_ERR)) {
            if ((now - g_mag_cal.done_ms) >= COMPASS_CAL_DONE_MS) {
                g_mag_cal.state = (uint8_t)COMPASS_CAL_IDLE;
            }
        } else {
            bool cal_gesture = (g_mag.ok != 0U) && rc_ok && (!s_swa.raw_on) &&
                               (s_rc.thr <= ARM_THR_MAX_NORM) &&
                               (s_rc.yaw >= 0.8f) && (s_rc.pitch >= 0.8f);
            if (cal_gesture) {
                if (s_mag_cal_hold_ms == 0U) {
                    s_mag_cal_hold_ms = now;
                } else if ((now - s_mag_cal_hold_ms) >= COMPASS_CAL_HOLD_MS) {
                    compass_cal_start(&g_mag_cal, now);
                    s_mag_last_cal_ok = g_mag.read_ok;
                    s_mag_cal_hold_ms = 0U;
                }
            } else {
                s_mag_cal_hold_ms = 0U;
            }
        }
    } else {
        s_mag_cal_hold_ms = 0U;
        if (g_mag_cal.state != (uint8_t)COMPASS_CAL_IDLE) {
            compass_cal_abort(&g_mag_cal);
        }
    }

    if (g_mag.read_ok != s_mag_last_fused_ok) {
        float bx_fwd = 0.0f, by_left = 0.0f, bz_up = 0.0f;
        float rt = 0.0f, pt = 0.0f;
        s_mag_last_fused_ok = g_mag.read_ok;
        attitude_get_level_trim(&rt, &pt);
        compass_to_body_cal(g_mag.mx, g_mag.my, g_mag.mz, &g_mag_cal,
                            &bx_fwd, &by_left, &bz_up);
        s_mag_norm_mg = compass_norm_cal_mgauss(bx_fwd, by_left, bz_up);
        s_mag_hdg_cdeg = compass_tilt_heading_cdeg(bx_fwd, by_left, bz_up,
                                                   s_att.roll_deg + rt,
                                                   s_att.pitch_deg + pt,
                                                   COMPASS_DECLINATION_DEG);
        bool mag_valid = (g_mag.ok != 0U) &&
                         (g_mag_cal.state != (uint8_t)COMPASS_CAL_RUNNING) &&
                         (g_mag.sample_ms != 0U) &&
                         ((now - g_mag.sample_ms) < COMPASS_STALE_MS) &&
                         compass_norm_is_healthy(s_mag_norm_mg);
        bool armed_now = (s_sm.state == FC_STATE_ARMED) || (s_sm.state == FC_STATE_FAILSAFE);
        attitude_fuse_yaw((float)s_mag_hdg_cdeg * 0.01f,
                          armed_now ? COMPASS_YAW_GAIN_ARMED : COMPASS_YAW_GAIN_DISARM,
                          mag_valid);
    }
#endif

    if (time_take_ctrl_tick() && s_sm.mpu_ok) {
        if (s_imu_waiting) {
            float dummy_thr = 0.0f;
            (void)fc_sm_step(&s_sm, now, &s_rc, rc_ok, &s_swa, true, false, &dummy_thr);
            handle_kill_if_requested();
        }
        s_imu_waiting = mpu6050_request();
    }

    if (s_sm.state == FC_STATE_SENSOR_CHECK) {
        if (s_sm.mpu_ok && ((now - s_sm.state_enter_ms) >= 1000U)) {
            attitude_calibrate_begin();
            s_sm.state          = FC_STATE_GYRO_CALIB;
            s_sm.state_enter_ms = now;
        }
        esc_out_all_min();
    } else if (s_sm.state == FC_STATE_GYRO_CALIB) {
        if (mpu6050_poll_ready(&s_raw)) {
            s_imu_waiting = false;
            bool awake = (s_raw.ax != 0) || (s_raw.ay != 0) || (s_raw.az != 0) ||
                         (s_raw.gx != 0) || (s_raw.gy != 0) || (s_raw.gz != 0);
            if (!awake) {
                if (++s_sm.imu_consec_err >= IMU_ERR_DISARM_LIMIT) {
                    s_sm.imu_consec_err = 0U;
                    i2c_bus_enable_queue(false);
                    s_sm.mpu_ok = mpu6050_init();
                    i2c_bus_enable_queue(true);
                    attitude_calibrate_begin();
                }
            } else {
                s_sm.imu_consec_err = 0U;
                if (attitude_calibrate_step(&s_raw)) {
                    s_sm.calib_done     = true;
                    s_sm.state          = FC_STATE_DISARMED;
                    s_sm.state_enter_ms = now;
                    s_sm.last_imu_ms    = now;
                    s_sm.has_imu_sample = true;
                }
            }
        }
        esc_out_all_min();
    } else {
        float cmd_thr = 0.0f;
        if (mpu6050_poll_ready(&s_raw)) {
            s_imu_waiting = false;
            bool awake = (s_raw.ax != 0) || (s_raw.ay != 0) || (s_raw.az != 0) ||
                         (s_raw.gx != 0) || (s_raw.gy != 0) || (s_raw.gz != 0);

            HAL_GPIO_WritePin(DBG_LOOP_GPIO_Port, DBG_LOOP_Pin, GPIO_PIN_SET);
            if (awake) {
                attitude_update(&s_raw, CTRL_DT, &s_att);
            }
            (void)fc_sm_step(&s_sm, now, &s_rc, rc_ok, &s_swa, true, awake, &cmd_thr);
            handle_kill_if_requested();

            if ((s_sm.state == FC_STATE_DISARMED) && (s_sm.imu_consec_err >= IMU_ERR_DISARM_LIMIT)) {
                s_sm.imu_consec_err = 0U;
                esc_out_all_min();
                i2c_bus_enable_queue(false);
                s_sm.mpu_ok = mpu6050_init();
                i2c_bus_enable_queue(true);
                if (s_sm.mpu_ok) {
                    s_sm.calib_done     = false;
                    s_sm.has_imu_sample = false;
                    attitude_calibrate_begin();
                    s_sm.state          = FC_STATE_GYRO_CALIB;
                    s_sm.state_enter_ms = millis();
                }
            } else {
                float raw_thr = cmd_thr;
                if (s_sm.state == FC_STATE_ARMED) {
                    cmd_thr = fc_map_throttle(raw_thr);
                }
#if FEATURE_ALT_EST && FEATURE_BARO
                float rt = 0.0f, pt = 0.0f;
                attitude_get_level_trim(&rt, &pt);
                alt_est_sync_active(now);
                if (s_alt_active && s_sm.baro_ok && awake) {
                    float a_up = alt_accel_up_ms2(s_raw.ax, s_raw.ay, s_raw.az,
                                                  s_att.roll_deg + rt,
                                                  s_att.pitch_deg + pt,
                                                  attitude_get_accel_g_ref(),
                                                  (IMU_ROTATE_YAW_180 != 0));
                    float baro_pa = 0.0f;
                    uint32_t baro_ms = 0U;
                    bool got_baro = ms5611_get(&baro_pa, 0, &baro_ms);
                    alt_est_step(&s_alt_est, now, CTRL_DT, a_up,
                                 got_baro, baro_pa, baro_ms, cmd_thr);
                }
#if FEATURE_ALT_HOLD
                {
                    alt_ctrl_in_t cin;
                    cin.now_ms       = now;
                    cin.dt           = CTRL_DT;
                    cin.armed        = (s_sm.state == FC_STATE_ARMED) || (s_sm.state == FC_STATE_FAILSAFE);
                    cin.failsafe     = (s_sm.state == FC_STATE_FAILSAFE);
                    cin.est_valid    = s_alt_est.est_valid && s_alt_active;
                    cin.baro_healthy = s_alt_est.baro_healthy && s_sm.baro_ok;
                    cin.high_vib     = s_alt_est.high_vib;
                    cin.swb_on       = s_swb.stable_on;
                    cin.swb_seen_off = s_swb.seen_off;
                    cin.swb_has_ch   = s_swb.has_ch;
                    cin.swd_on       = s_swd.stable_on;
                    cin.swd_seen_off = s_swd.seen_off;
                    cin.swd_has_ch   = s_swd.has_ch;
                    cin.rc_thr       = cmd_thr;
                    cin.stick_raw    = raw_thr;
                    cin.h_m          = s_alt_est.h_m;
                    cin.v_ms         = s_alt_est.v_ms;
                    cin.a_filt_ms2   = s_alt_est.a_filt_ms2;
                    cin.roll_deg     = s_att.roll_deg + rt;
                    cin.pitch_deg    = s_att.pitch_deg + pt;

                    alt_ctrl_out_t cout = alt_ctrl_step(&s_alt_ctrl, &cin);
                    bool in_flight = (s_sm.state == FC_STATE_ARMED) || (s_sm.state == FC_STATE_FAILSAFE);
                    if (cout.land_disarm && in_flight) {
                        s_sm.state               = FC_STATE_DISARMED;
                        s_sm.state_enter_ms      = now;
                        s_sm.kill_req            = true;
                        s_sm.swa_seen_off        = false;
                        s_sm.failsafe_start_thr  = 0.0f;
                        s_sm.fs_auto_land_active = false;
                        s_sm.fs_rc_ok_frames     = 0U;
                        s_sm.fs_last_frame       = 0U;
                        sm_reset_flight_flags(&s_sm);
                        s_sm.arm_block_reason    = ARM_BLOCK_SWA_CHUA_THAY_OFF;
                        cmd_thr                  = 0.0f;
                        handle_kill_if_requested();
                    } else if (s_sm.state == FC_STATE_ARMED) {
                        cmd_thr                  = cout.thr_out;
                        s_sm.failsafe_start_thr  = cmd_thr;
                        s_sm.fs_auto_land_active = false;
                    } else if (s_sm.state == FC_STATE_FAILSAFE) {
                        bool land_now = (s_alt_ctrl.mode == ALT_MODE_LAND);
                        if (s_sm.fs_auto_land_active && !land_now) {
                            s_sm.failsafe_start_ms = now;
                        }
                        s_sm.fs_auto_land_active = land_now;
                        cmd_thr                  = cout.thr_out;
                    }
                }
#endif
#endif
                float pos_roll_deg  = 0.0f;
                float pos_pitch_deg = 0.0f;
#if FEATURE_POS_EST && FEATURE_GPS && FEATURE_COMPASS
                pos_est_sync_active(now);
                if (s_pos_active && awake) {
                    float pos_rt = 0.0f, pos_pt = 0.0f;
                    attitude_get_level_trim(&pos_rt, &pos_pt);
                    float an_ms2 = 0.0f, ae_ms2 = 0.0f;
                    pos_accel_ne_ms2(s_raw.ax, s_raw.ay, s_raw.az,
                                     s_att.roll_deg + pos_rt,
                                     s_att.pitch_deg + pos_pt,
                                     s_att.heading_deg,
                                     (IMU_ROTATE_YAW_180 != 0),
                                     &an_ms2, &ae_ms2);
                    pos_gps_in_t gpos;
                    gpos.lat_e7      = g_gps.lat_e7;
                    gpos.lon_e7      = g_gps.lon_e7;
                    gpos.spd_cms     = g_gps.spd_cms;
                    gpos.crs_cdeg    = g_gps.crs_cdeg;
                    gpos.last_fix_ms = g_gps.last_fix_ms;
                    gpos.hdop_x100   = g_gps.hdop_x100;
                    gpos.fix         = g_gps.fix;
                    gpos.sats        = g_gps.sats;
                    gpos.rmc_valid   = g_gps.rmc_valid;
                    bool hvib = false;
#if FEATURE_ALT_EST
                    hvib = s_alt_est.high_vib;
#endif
                    pos_est_step(&s_pos_est, now, CTRL_DT, an_ms2, ae_ms2,
                                 s_att.heading_valid, hvib, &gpos);
#if FEATURE_POS_CTRL && FEATURE_ALT_HOLD
                    {
                        bool mag_ok_live = (g_mag.ok != 0U) &&
                                           (g_mag_cal.state != (uint8_t)COMPASS_CAL_RUNNING) &&
                                           (g_mag.sample_ms != 0U) &&
                                           ((now - g_mag.sample_ms) < COMPASS_STALE_MS) &&
                                           compass_norm_is_healthy(s_mag_norm_mg);
                        pos_ctrl_in_t pin;
                        pin.now_ms          = now;
                        pin.dt              = CTRL_DT;
                        pin.armed           = (s_sm.state == FC_STATE_ARMED) || (s_sm.state == FC_STATE_FAILSAFE);
                        pin.failsafe        = (s_sm.state == FC_STATE_FAILSAFE);
                        pin.alt_hold_active = (s_alt_ctrl.mode == ALT_MODE_HOLD) &&
                                              !s_alt_ctrl.ceiling_hold &&
                                              !s_alt_ctrl.fs_hold;
                        pin.pos_valid       = s_pos_est.pos_valid;
                        pin.mag_healthy     = mag_ok_live;
                        pin.high_vib        = hvib;
                        pin.pn_m            = s_pos_est.pn_m;
                        pin.pe_m            = s_pos_est.pe_m;
                        pin.vn_ms           = s_pos_est.vn_ms;
                        pin.ve_ms           = s_pos_est.ve_ms;
                        pin.heading_deg     = s_att.heading_deg;
                        pin.stick_roll      = ((s_sm.state == FC_STATE_ARMED) && s_rc.valid) ? s_rc.roll  : 0.0f;
                        pin.stick_pitch     = ((s_sm.state == FC_STATE_ARMED) && s_rc.valid) ? s_rc.pitch : 0.0f;

                        pos_ctrl_out_t pout = pos_ctrl_step(&s_pos_ctrl, &pin);
                        pos_roll_deg  = pout.roll_deg;
                        pos_pitch_deg = pout.pitch_deg;
                    }
#endif
                }
#endif
                fc_compute_flight_outputs_ex(&s_sm, now, cmd_thr, &s_rc, &s_att,
                                             &s_pid_roll, &s_pid_pitch, &s_pid_yaw,
                                             s_angle_p, CTRL_DT,
                                             pos_roll_deg, pos_pitch_deg, s_mot_out);
                if ((s_sm.state == FC_STATE_ARMED) || (s_sm.state == FC_STATE_FAILSAFE)) {
                    esc_out_write(s_mot_out);
                } else {
                    esc_out_all_min();
                }
            }
            HAL_GPIO_WritePin(DBG_LOOP_GPIO_Port, DBG_LOOP_Pin, GPIO_PIN_RESET);
            if (awake) {
                ctrl_ran = true;
            }
        } else {
            (void)fc_sm_step(&s_sm, now, &s_rc, rc_ok, &s_swa, false, true, &cmd_thr);
            handle_kill_if_requested();
            if ((s_sm.state != FC_STATE_ARMED) && (s_sm.state != FC_STATE_FAILSAFE)) {
                esc_out_all_min();
            }
        }
    }

    esc_out_service();
    if (ctrl_ran || esc_out_is_zero()) {
        safety_feed();
    }

#if FEATURE_GPS
    ui_display_task(s_sm.state, s_sm.mpu_ok, s_sm.baro_ok, rc_ok, &s_att,
                    gps_link_alive(&g_gps, now), g_gps.fix, g_gps.sats,
                    (g_gps.ubx_state == (uint8_t)GPS_UBX_OK_FAST));
#else
    ui_display_task(s_sm.state, s_sm.mpu_ok, s_sm.baro_ok, rc_ok, &s_att,
                    false, 0U, 0U, false);
#endif
    {
        tlm_extra_t extra;
        extra.c5               = s_swa.ch5_us;
        extra.arm_sw           = s_swa.stable_on ? 1U : 0U;
        extra.arm_block_reason = (uint8_t)s_sm.arm_block_reason;
        extra.pid_i_roll       = round_i32(s_pid_roll.i_term  * 1000.0f);
        extra.pid_i_pitch      = round_i32(s_pid_pitch.i_term * 1000.0f);
        extra.pid_out_roll     = round_i32(s_sm.prev_u_roll   * 1000.0f);
        extra.pid_out_pitch    = round_i32(s_sm.prev_u_pitch  * 1000.0f);
        telemetry_task(s_sm.state, &s_att, &s_raw, s_has_ppm ? s_ppm_dbg.ch : 0, s_mot_out, &extra);
    }
#if FEATURE_ALT_EST
    alt_est_sync_active(now);
    {
        const float ms2_to_mg = 1000.0f / ALT_GRAVITY_MS2;
        tlm_alt_t alt_tlm;
        alt_tlm.alt_cm      = round_i32(s_alt_est.h_m * 100.0f);
        alt_tlm.vz_cms      = round_i32(s_alt_est.v_ms * 100.0f);
        alt_tlm.baro_alt_cm = round_i32(s_alt_est.baro_alt_m * 100.0f);
        alt_tlm.aup_mg      = round_i32(s_alt_est.a_up_ms2 * ms2_to_mg);
        alt_tlm.bias_mg     = round_i32(s_alt_est.b_ms2 * ms2_to_mg);
        alt_tlm.baro_age_ms = s_alt_est.baro_age_ms;
        alt_tlm.outliers    = s_alt_est.outlier_cnt;
        alt_tlm.c6          = (s_has_ppm && (s_ppm_dbg.n >= 6U)) ? s_ppm_dbg.ch[5] : 0U;
        alt_tlm.c7          = (s_has_ppm && (s_ppm_dbg.n >= 7U)) ? s_ppm_dbg.ch[6] : 0U;
        alt_tlm.c8          = (s_has_ppm && (s_ppm_dbg.n >= 8U)) ? s_ppm_dbg.ch[7] : 0U;
        alt_tlm.flags        = alt_est_build_flags(&s_alt_est,
                                                   s_swb.stable_on, s_swd.stable_on,
                                                   s_swb.seen_off,  s_swd.seen_off);
#if FEATURE_ALT_HOLD && FEATURE_BARO
        bool armed_tlm          = (s_sm.state == FC_STATE_ARMED) || (s_sm.state == FC_STATE_FAILSAFE);
        alt_tlm.alt_mode        = (uint8_t)s_alt_ctrl.mode;
        alt_tlm.h_sp_cm         = round_i32(s_alt_ctrl.h_sp_m * 100.0f);
        alt_tlm.vz_sp_cms       = round_i32(s_alt_ctrl.vz_sp_ms * 100.0f);
        alt_tlm.thr_hover_dshot = dshot_norm_to_value(s_alt_ctrl.thr_hover, true);
        alt_tlm.thr_alt_dshot   = dshot_norm_to_value(s_alt_ctrl.thr_alt, armed_tlm);
#else
        alt_tlm.alt_mode        = 0U;
        alt_tlm.h_sp_cm         = 0;
        alt_tlm.vz_sp_cms       = 0;
        alt_tlm.thr_hover_dshot = DSHOT_CMD_DISARM;
        alt_tlm.thr_alt_dshot   = DSHOT_CMD_DISARM;
#endif
        telemetry_alt_task(s_sm.state, &alt_tlm);
    }
#endif
#if FEATURE_GPS
    {
        tlm_gps_t gps_tlm;
        gps_tlm.fix       = g_gps.fix;
        gps_tlm.sats      = g_gps.sats;
        gps_tlm.hdop_x100 = g_gps.hdop_x100;
        gps_tlm.lat_e7    = g_gps.lat_e7;
        gps_tlm.lon_e7    = g_gps.lon_e7;
        gps_tlm.alt_mm    = g_gps.alt_mm;
        gps_tlm.spd_cms   = g_gps.spd_cms;
        gps_tlm.crs_cdeg  = g_gps.crs_cdeg;
        gps_tlm.utc_hms   = g_gps.utc_hms;
        gps_tlm.age_ms    = gps_age_ms(&g_gps, now);
        gps_tlm.rx_bytes  = g_gps.rx_bytes;
        gps_tlm.nmea_ok   = g_gps.nmea_ok;
        gps_tlm.nmea_bad  = g_gps.nmea_bad;
        gps_tlm.has_new   = (g_gps.has_new != 0U);
        if (telemetry_gps_task(s_sm.state, &gps_tlm)) {
            g_gps.has_new = 0U;
        }
    }
#endif
#if FEATURE_COMPASS
    {
        tlm_mag_t mag_tlm;
        mag_tlm.mx       = g_mag.mx;
        mag_tlm.my       = g_mag.my;
        mag_tlm.mz       = g_mag.mz;
        mag_tlm.norm_mg  = s_mag_norm_mg;
        mag_tlm.hdg_cdeg = s_mag_hdg_cdeg;
        uint32_t age     = (g_mag.sample_ms != 0U) ? (now - g_mag.sample_ms) : 65535U;
        mag_tlm.age_ms   = (age > 65535U) ? 65535U : (uint16_t)age;
        mag_tlm.status   = g_mag.status;
        mag_tlm.ok       = g_mag.ok;
        mag_tlm.read_ok  = g_mag.read_ok;
        mag_tlm.read_err = g_mag.read_err;
        if (s_att.heading_valid) {
            int32_t yc = round_i32(s_att.heading_deg * 100.0f);
            while (yc < 0) { yc += 36000; }
            while (yc >= 36000) { yc -= 36000; }
            mag_tlm.yaw_cdeg = (uint16_t)yc;
        } else {
            mag_tlm.yaw_cdeg = 0U;
        }
        uint8_t cflags = 0U;
        if (s_att.heading_valid)                     { cflags |= 0x01U; }
        if (g_mag_cal.from_flash != 0U)              { cflags |= 0x02U; }
        if (compass_norm_is_healthy(s_mag_norm_mg))  { cflags |= 0x04U; }
        mag_tlm.cal_flags = cflags;
        telemetry_mag_task(s_sm.state, &mag_tlm);
    }
#endif
#if FEATURE_POS_EST && FEATURE_GPS && FEATURE_COMPASS
    pos_est_sync_active(now);
    {
        const float pos_ms2_to_mg = 1000.0f / ALT_GRAVITY_MS2;
        tlm_pos_t pos_tlm;
        pos_tlm.pn_cm  = round_i32(s_pos_est.pn_m * 100.0f);
        pos_tlm.pe_cm  = round_i32(s_pos_est.pe_m * 100.0f);
        pos_tlm.vn_cms = round_i32(s_pos_est.vn_ms * 100.0f);
        pos_tlm.ve_cms = round_i32(s_pos_est.ve_ms * 100.0f);
        pos_tlm.gn_cm  = round_i32(s_pos_est.gps_n_m * 100.0f);
        pos_tlm.ge_cm  = round_i32(s_pos_est.gps_e_m * 100.0f);
        pos_tlm.an_mg  = round_i32(s_pos_est.an_filt_ms2 * pos_ms2_to_mg);
        pos_tlm.ae_mg  = round_i32(s_pos_est.ae_filt_ms2 * pos_ms2_to_mg);
        pos_tlm.bn_mg  = round_i32(s_pos_est.bn_ms2 * pos_ms2_to_mg);
        pos_tlm.be_mg  = round_i32(s_pos_est.be_ms2 * pos_ms2_to_mg);
        uint8_t pflags = s_pos_est.flags;
#if FEATURE_POS_CTRL && FEATURE_ALT_HOLD
        if (s_pos_ctrl.state == POS_CTRL_HOLDING) {
            pflags |= POS_FLAG_CTRL_HOLD;
        } else if (s_pos_ctrl.state == POS_CTRL_PILOT_MOVE) {
            pflags |= POS_FLAG_CTRL_MOVE;
        }
#endif
        pos_tlm.flags  = pflags;
        telemetry_pos_task(s_sm.state, &pos_tlm);
    }
#endif
    uart_link_poll();
    diag_record_loop_us(cycles_to_us(cycles() - t0));
}

fc_state_t fc_get_state(void)
{
    return s_sm.state;
}

#endif
