#include "drivers/ms5611.h"
#include "config/config.h"
#include <string.h>

#if !defined(HOST_TEST)
#include "platform/i2c_bus.h"
#include "platform/time.h"
#include "platform/safety.h"
#else
extern uint32_t millis(void);
#endif

#define MS5611_CMD_RESET     0x1EU
#define MS5611_CMD_CONV_D1   0x48U
#define MS5611_CMD_CONV_D2   0x58U
#define MS5611_CMD_ADC_READ  0x00U
#define MS5611_CMD_PROM_BASE 0xA0U
#define MS5611_CONV_WAIT_MS  10U

uint8_t ms5611_crc4(const uint16_t prom[8])
{
    if (prom == 0) {
        return 0U;
    }
    uint16_t copy[8];
    for (uint8_t i = 0U; i < 8U; i++) {
        copy[i] = prom[i];
    }

    uint16_t n_rem = 0U;
    copy[7] = (uint16_t)(copy[7] & 0xFF00U);

    for (uint8_t cnt = 0U; cnt < 16U; cnt++) {
        if ((cnt & 1U) == 1U) {
            n_rem ^= (uint16_t)(copy[cnt >> 1U] & 0x00FFU);
        } else {
            n_rem ^= (uint16_t)(copy[cnt >> 1U] >> 8U);
        }
        for (uint8_t n_bit = 8U; n_bit > 0U; n_bit--) {
            if ((n_rem & 0x8000U) != 0U) {
                n_rem = (uint16_t)((n_rem << 1U) ^ 0x3000U);
            } else {
                n_rem = (uint16_t)(n_rem << 1U);
            }
        }
    }
    return (uint8_t)((n_rem >> 12U) & 0x000FU);
}

void ms5611_compute(const uint16_t prom[8], uint32_t d1, uint32_t d2,
                    float *pressure_pa, float *temp_c)
{
    if (prom == 0) {
        return;
    }
    int64_t dt_val = (int64_t)d2 - ((int64_t)prom[5] << 8);
    int64_t temp   = 2000 + ((dt_val * (int64_t)prom[6]) >> 23);

    int64_t off  = ((int64_t)prom[2] << 16) + ((dt_val * (int64_t)prom[4]) >> 7);
    int64_t sens = ((int64_t)prom[1] << 15) + ((dt_val * (int64_t)prom[3]) >> 8);

    if (temp < 2000) {
        int64_t t2     = (dt_val * dt_val) >> 31;
        int64_t d_low  = temp - 2000;
        int64_t off2   = (5 * d_low * d_low) >> 1;
        int64_t sens2  = (5 * d_low * d_low) >> 2;
        if (temp < -1500) {
            int64_t d_vlow = temp + 1500;
            off2  += 7 * d_vlow * d_vlow;
            sens2 += (11 * d_vlow * d_vlow) >> 1;
        }
        temp -= t2;
        off  -= off2;
        sens -= sens2;
    }

    int64_t p = ((((int64_t)d1 * sens) >> 21) - off) >> 15;

    if (temp_c != 0) {
        *temp_c = (float)temp * 0.01f;
    }
    if (pressure_pa != 0) {
        *pressure_pa = (float)p;
    }
}

typedef enum {
    MS_ST_IDLE = 0,
    MS_ST_CMD_WAIT_TXN,
    MS_ST_CONV_WAIT_TIME,
    MS_ST_ADC_WAIT_TXN
} ms_state_t;

static uint16_t   s_prom[8];
static bool       s_inited      = false;
static ms_state_t s_st          = MS_ST_IDLE;
static bool       s_reading_d2  = true;
static uint8_t    s_d1_streak   = 0U;
static uint32_t   s_conv_t0_ms  = 0U;
static uint32_t   s_next_try_ms = 0U;
static uint32_t   s_d1          = 0U;
static uint32_t   s_d2          = 0U;
static bool       s_have_d1     = false;
static bool       s_have_d2     = false;
static bool       s_valid       = false;
static float      s_press_pa    = 0.0f;
static float      s_temp_c      = 0.0f;
static uint32_t   s_sample_ms   = 0U;

#if !defined(HOST_TEST)

static uint8_t      s_cmd_byte = 0U;
static uint8_t      s_adc_buf[3];
static volatile int s_txn_done = 0;

static void ms_txn_cb(void *ctx, int status)
{
    (void)ctx;
    s_txn_done = (status == 0) ? 1 : -1;
}

bool ms5611_init(void)
{
    s_inited     = false;
    s_valid      = false;
    s_have_d1    = false;
    s_have_d2    = false;
    s_st         = MS_ST_IDLE;
    s_reading_d2 = true;
    s_d1_streak  = 0U;

    s_cmd_byte = MS5611_CMD_RESET;
    s_txn_done = 0;
    i2c_bus_enable_queue(true);
    i2c_txn_t t = {
        .addr7      = MS5611_I2C_ADDR,
        .op         = I2C_OP_WRITE_RAW,
        .reg        = 0U,
        .buf        = &s_cmd_byte,
        .len        = 1U,
        .prio       = I2C_PRIO_LOW,
        .timeout_ms = 10U,
        .done       = ms_txn_cb,
        .ctx        = NULL
    };
    bool submitted = i2c_bus_submit(&t);
    uint32_t t0 = millis();
    while (submitted && (s_txn_done == 0) && ((millis() - t0) < 20U)) {
        i2c_bus_poll();
        safety_feed();
    }
    while (!i2c_bus_is_idle() && ((millis() - t0) < 25U)) {
        i2c_bus_poll();
        safety_feed();
    }
    i2c_bus_enable_queue(false);
    if (!submitted || (s_txn_done != 1)) {
        return false;
    }

    t0 = millis();
    while ((millis() - t0) < 4U) {
        safety_feed();
    }

    for (uint8_t i = 0U; i < 8U; i++) {
        uint8_t rx[2] = {0U, 0U};
        uint8_t reg   = (uint8_t)(MS5611_CMD_PROM_BASE + (i * 2U));
        safety_feed();
        if (!i2c_bus_read_sync(MS5611_I2C_ADDR, reg, rx, 2U, 10U)) {
            return false;
        }
        s_prom[i] = (uint16_t)(((uint16_t)rx[0] << 8U) | rx[1]);
    }

    if ((s_prom[1] == 0U) || (s_prom[1] == 0xFFFFU)) {
        return false;
    }
    if (ms5611_crc4(s_prom) != (uint8_t)(s_prom[7] & 0x000FU)) {
        return false;
    }

    s_inited = true;
    return true;
}

void ms5611_task(void)
{
    if (!s_inited) {
        return;
    }

    uint32_t now = millis();

    if (s_st == MS_ST_IDLE) {
        if ((int32_t)(now - s_next_try_ms) < 0) {
            return;
        }
        s_cmd_byte = s_reading_d2 ? MS5611_CMD_CONV_D2 : MS5611_CMD_CONV_D1;
        s_txn_done = 0;
        i2c_txn_t t = {
            .addr7      = MS5611_I2C_ADDR,
            .op         = I2C_OP_WRITE_RAW,
            .reg        = 0U,
            .buf        = &s_cmd_byte,
            .len        = 1U,
            .prio       = I2C_PRIO_LOW,
            .timeout_ms = I2C_LOW_TIMEOUT_MS,
            .done       = ms_txn_cb,
            .ctx        = NULL
        };
        if (i2c_bus_submit(&t)) {
            s_st = MS_ST_CMD_WAIT_TXN;
        }
    } else if (s_st == MS_ST_CMD_WAIT_TXN) {
        if (s_txn_done == 1) {
            s_conv_t0_ms = now;
            s_st = MS_ST_CONV_WAIT_TIME;
        } else if (s_txn_done < 0) {
            s_next_try_ms = now + 50U;
            s_st = MS_ST_IDLE;
        }
    } else if (s_st == MS_ST_CONV_WAIT_TIME) {
        if ((now - s_conv_t0_ms) >= MS5611_CONV_WAIT_MS) {
            s_txn_done = 0;
            i2c_txn_t t = {
                .addr7      = MS5611_I2C_ADDR,
                .op         = I2C_OP_READ_MEM,
                .reg        = MS5611_CMD_ADC_READ,
                .buf        = s_adc_buf,
                .len        = 3U,
                .prio       = I2C_PRIO_LOW,
                .timeout_ms = I2C_LOW_TIMEOUT_MS,
                .done       = ms_txn_cb,
                .ctx        = NULL
            };
            if (i2c_bus_submit(&t)) {
                s_st = MS_ST_ADC_WAIT_TXN;
            }
        }
    } else if (s_st == MS_ST_ADC_WAIT_TXN) {
        if (s_txn_done == 1) {
            uint32_t raw24 = ((uint32_t)s_adc_buf[0] << 16U) |
                             ((uint32_t)s_adc_buf[1] << 8U)  |
                             (uint32_t)s_adc_buf[2];
            bool got_d1 = !s_reading_d2;
            if (s_reading_d2) {
                s_d2        = raw24;
                s_have_d2   = true;
                s_reading_d2 = false;
                s_d1_streak  = 0U;
            } else {
                s_d1        = raw24;
                s_have_d1   = true;
                s_d1_streak++;
                if (s_d1_streak >= MS5611_D1_PER_D2) {
                    s_reading_d2 = true;
                }
            }
            if (s_have_d1 && s_have_d2) {
                if (got_d1 || !s_valid) {
                    ms5611_compute(s_prom, s_d1, s_d2, &s_press_pa, &s_temp_c);
                    s_sample_ms = now;
                    s_valid     = true;
                }
            }
            s_st = MS_ST_IDLE;
        } else if (s_txn_done < 0) {
            s_next_try_ms = now + 50U;
            s_st = MS_ST_IDLE;
        }
    }
}

bool ms5611_get(float *pressure_pa, float *temp_c, uint32_t *t_ms)
{
    if (!s_valid) {
        return false;
    }
    if (pressure_pa != 0) { *pressure_pa = s_press_pa; }
    if (temp_c != 0)      { *temp_c      = s_temp_c; }
    if (t_ms != 0)        { *t_ms        = s_sample_ms; }
    return true;
}

#else

bool ms5611_init(void) { return false; }
void ms5611_task(void) { }
bool ms5611_get(float *pressure_pa, float *temp_c, uint32_t *t_ms)
{
    (void)pressure_pa; (void)temp_c; (void)t_ms;
    return false;
}

#endif
