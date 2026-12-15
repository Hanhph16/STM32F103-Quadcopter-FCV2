#include "drivers/mpu6050.h"
#include "config/config.h"

#if !defined(HOST_TEST)
#include "platform/i2c_bus.h"
#include "platform/time.h"
#include "platform/diag.h"
#include "platform/safety.h"
#endif

#define MPU_REG_SMPLRT_DIV   0x19U
#define MPU_REG_CONFIG       0x1AU
#define MPU_REG_GYRO_CONFIG  0x1BU
#define MPU_REG_ACCEL_CONFIG 0x1CU
#define MPU_REG_ACCEL_XOUT_H 0x3BU
#define MPU_REG_PWR_MGMT_1   0x6BU
#define MPU_REG_WHO_AM_I     0x75U

void mpu6050_parse_burst(const uint8_t buf[14], uint32_t t_cyc, imu_raw_t *out)
{
    if ((buf == 0) || (out == 0)) {
        return;
    }
    out->ax    = (int16_t)(((uint16_t)buf[0]  << 8U) | buf[1]);
    out->ay    = (int16_t)(((uint16_t)buf[2]  << 8U) | buf[3]);
    out->az    = (int16_t)(((uint16_t)buf[4]  << 8U) | buf[5]);
    out->temp  = (int16_t)(((uint16_t)buf[6]  << 8U) | buf[7]);
    out->gx    = (int16_t)(((uint16_t)buf[8]  << 8U) | buf[9]);
    out->gy    = (int16_t)(((uint16_t)buf[10] << 8U) | buf[11]);
    out->gz    = (int16_t)(((uint16_t)buf[12] << 8U) | buf[13]);
    out->t_cyc = t_cyc;
}

#if !defined(HOST_TEST)

static uint8_t           s_burst_buf[14];
static volatile bool     s_inflight    = false;
static volatile bool     s_ready       = false;
static volatile uint32_t s_done_cyc    = 0U;
static volatile int      s_last_status = 0;

static void mpu_dma_done_cb(void *ctx, int status)
{
    (void)ctx;
    s_done_cyc    = cycles();
    s_last_status = status;
    s_inflight    = false;
    if (status == 0) {
        s_ready = true;
    }
}

static void wait_ms_safe(uint32_t ms)
{
    uint32_t t0 = millis();
    while ((millis() - t0) < ms) {
        safety_feed();
    }
}

bool mpu6050_init(void)
{
    uint8_t who = 0U;
    uint8_t val = 0U;

    s_inflight = false;
    s_ready    = false;

    wait_ms_safe(60U);

    if (!i2c_bus_read_sync(MPU6050_I2C_ADDR, MPU_REG_WHO_AM_I, &who, 1U, 5U)) {
        return false;
    }
    if (who != 0x68U) {
        return false;
    }

    val = 0x80U;
    (void)i2c_bus_write_sync(MPU6050_I2C_ADDR, MPU_REG_PWR_MGMT_1, &val, 1U, 5U);
    wait_ms_safe(50U);

    for (uint8_t attempt = 0U; attempt < 3U; attempt++) {
        val = 0x01U;
        if (!i2c_bus_write_sync(MPU6050_I2C_ADDR, MPU_REG_PWR_MGMT_1, &val, 1U, 5U)) {
            wait_ms_safe(15U);
            continue;
        }
        wait_ms_safe(15U);

        val = 0x00U;
        if (!i2c_bus_write_sync(MPU6050_I2C_ADDR, MPU_REG_SMPLRT_DIV, &val, 1U, 5U)) {
            continue;
        }
        val = 0x03U;
        if (!i2c_bus_write_sync(MPU6050_I2C_ADDR, MPU_REG_CONFIG, &val, 1U, 5U)) {
            continue;
        }
        val = 0x08U;
        if (!i2c_bus_write_sync(MPU6050_I2C_ADDR, MPU_REG_GYRO_CONFIG, &val, 1U, 5U)) {
            continue;
        }
        val = 0x10U;
        if (!i2c_bus_write_sync(MPU6050_I2C_ADDR, MPU_REG_ACCEL_CONFIG, &val, 1U, 5U)) {
            continue;
        }

        uint8_t pwr = 0x40U;
        uint8_t chk[14];
        imu_raw_t sample;
        if (i2c_bus_read_sync(MPU6050_I2C_ADDR, MPU_REG_PWR_MGMT_1, &pwr, 1U, 5U) &&
            ((pwr & 0x40U) == 0U) &&
            i2c_bus_read_sync(MPU6050_I2C_ADDR, MPU_REG_ACCEL_XOUT_H, chk, 14U, 5U)) {
            mpu6050_parse_burst(chk, 0U, &sample);
            if ((sample.ax != 0) || (sample.ay != 0) || (sample.az != 0) ||
                (sample.gx != 0) || (sample.gy != 0) || (sample.gz != 0)) {
                return true;
            }
        }
        wait_ms_safe(20U);
    }

    return false;
}

bool mpu6050_request(void)
{
    if (s_inflight) {
        g_diag.imu_overrun++;
        return false;
    }

    i2c_txn_t t = {
        .addr7      = MPU6050_I2C_ADDR,
        .op         = I2C_OP_READ_MEM,
        .reg        = MPU_REG_ACCEL_XOUT_H,
        .buf        = s_burst_buf,
        .len        = 14U,
        .prio       = I2C_PRIO_HIGH,
        .timeout_ms = I2C_HIGH_TIMEOUT_MS,
        .done       = mpu_dma_done_cb,
        .ctx        = NULL
    };

    if (!i2c_bus_submit(&t)) {
        g_diag.imu_overrun++;
        return false;
    }
    s_inflight = true;
    return true;
}

bool mpu6050_poll_ready(imu_raw_t *out)
{
    if (!s_ready) {
        return false;
    }
    s_ready = false;
    mpu6050_parse_burst(s_burst_buf, s_done_cyc, out);
    return true;
}

#else

bool mpu6050_init(void) { return true; }
bool mpu6050_request(void) { return true; }
bool mpu6050_poll_ready(imu_raw_t *out) { (void)out; return false; }

#endif
