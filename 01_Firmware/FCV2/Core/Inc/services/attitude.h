#ifndef SERVICES_ATTITUDE_H_
#define SERVICES_ATTITUDE_H_

#include <stdbool.h>
#include <stdint.h>
#include "drivers/mpu6050.h"

typedef struct {
    float roll_deg;
    float pitch_deg;
    float rate_dps[3];
    float yaw_deg;
    float heading_deg;
    bool  heading_valid;
} att_t;

void attitude_calibrate_begin(void);
bool attitude_calibrate_step(const imu_raw_t *r);
void attitude_get_gyro_bias(int32_t bias_raw[3]);
float attitude_get_accel_g_ref(void);
void attitude_get_level_trim(float *roll_trim_deg, float *pitch_trim_deg);
uint16_t attitude_calibrate_progress_pct(void);
void attitude_reset(void);
void attitude_update(const imu_raw_t *r, float dt, att_t *out);
void attitude_fuse_yaw(float mag_hdg_deg, float gain, bool mag_valid);
void attitude_invalidate_heading(void);

#endif
