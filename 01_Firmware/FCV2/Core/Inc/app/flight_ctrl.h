#ifndef APP_FLIGHT_CTRL_H_
#define APP_FLIGHT_CTRL_H_

#include <stdbool.h>
#include <stdint.h>
#include "services/rc_input.h"
#include "services/attitude.h"
#include "services/pid.h"

typedef enum {
    FC_STATE_BOOT = 0,
    FC_STATE_SENSOR_CHECK,
    FC_STATE_GYRO_CALIB,
    FC_STATE_DISARMED,
    FC_STATE_ARMED,
    FC_STATE_FAILSAFE
} fc_state_t;

typedef enum {
    ARM_BLOCK_OK = 0,
    ARM_BLOCK_SWA_OFF = 1,
    ARM_BLOCK_SWA_CHUA_THAY_OFF = 2,
    ARM_BLOCK_KHONG_RC = 3,
    ARM_BLOCK_THIEU_CH5 = 4,
    ARM_BLOCK_CHUA_CALIB = 5,
    ARM_BLOCK_GA_CAO = 6,
    ARM_BLOCK_IMU_XAU = 7,
    ARM_BLOCK_CAM_BIEN_LOI = 8
} arm_block_reason_t;

typedef struct {
    fc_state_t         state;
    bool               mpu_ok;
    bool               baro_ok;
    bool               oled_ok;
    bool               calib_done;
    uint32_t           state_enter_ms;
    uint32_t           arm_hold_start_ms;
    uint32_t           disarm_hold_start_ms;
    uint32_t           failsafe_start_ms;
    float              failsafe_start_thr;
    uint8_t            imu_consec_err;
    uint8_t            arm_gesture_stage;
    rc_flight_mode_t   flight_mode;
    bool               swa_seen_off;
    arm_block_reason_t arm_block_reason;
    uint32_t           last_imu_ms;
    bool               has_imu_sample;
    bool               kill_req;
    bool               iterm_gate_open;
    uint32_t           iterm_open_ms;
    uint8_t            prev_mix_clip;
    float              prev_u_roll;
    float              prev_u_pitch;
    float              prev_u_yaw;
    bool               fs_auto_land_active;
    uint8_t            fs_rc_ok_frames;
    uint32_t           fs_last_frame;
} fc_sm_t;

void       fc_sm_init(fc_sm_t *sm, uint32_t now_ms);
fc_state_t fc_sm_step(fc_sm_t *sm, uint32_t now_ms, const rc_cmd_t *rc,
                      bool rc_alive, const rc_arm_sw_t *swa,
                      bool imu_fresh, bool imu_healthy, float *out_thr);
void       fc_compute_flight_outputs(fc_sm_t *sm, uint32_t now_ms, float sm_thr,
                                     const rc_cmd_t *rc, const att_t *att,
                                     pid_t_ *pid_roll, pid_t_ *pid_pitch, pid_t_ *pid_yaw,
                                     float angle_p, float dt, uint16_t motor_dshot[4]);
void       fc_compute_flight_outputs_ex(fc_sm_t *sm, uint32_t now_ms, float sm_thr,
                                        const rc_cmd_t *rc, const att_t *att,
                                        pid_t_ *pid_roll, pid_t_ *pid_pitch, pid_t_ *pid_yaw,
                                        float angle_p, float dt,
                                        float pos_roll_deg, float pos_pitch_deg,
                                        uint16_t motor_dshot[4]);
float      fc_map_throttle(float raw_thr);

void       fc_init(void);
void       fc_loop(void);
fc_state_t fc_get_state(void);

#endif
