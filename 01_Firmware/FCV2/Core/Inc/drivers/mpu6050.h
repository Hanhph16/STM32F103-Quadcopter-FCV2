#ifndef DRIVERS_MPU6050_H_
#define DRIVERS_MPU6050_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int16_t  ax;
    int16_t  ay;
    int16_t  az;
    int16_t  temp;
    int16_t  gx;
    int16_t  gy;
    int16_t  gz;
    uint32_t t_cyc;
} imu_raw_t;

bool mpu6050_init(void);
bool mpu6050_request(void);
bool mpu6050_poll_ready(imu_raw_t *out);
void mpu6050_parse_burst(const uint8_t buf[14], uint32_t t_cyc, imu_raw_t *out);

#endif
