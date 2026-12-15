#include "drivers/compass.h"
#include "services/fast_math.h"
#include "config/config.h"
#include <math.h>
#include <string.h>

#if !defined(HOST_TEST)
#include "stm32f1xx_hal.h"
#include "platform/i2c_bus.h"
#include "platform/time.h"
#include "platform/safety.h"
#else
extern uint32_t millis(void);
#endif

#define QMC_REG_CHIP_ID     0x00U
#define QMC_REG_DATA_X_L    0x01U
#define QMC_REG_STATUS      0x09U
#define QMC_REG_CTRL1       0x0AU
#define QMC_REG_CTRL2       0x0BU
#define QMC_REG_XYZ_SIGN    0x29U

#define QMC_SOFT_RESET_CMD    0x80U
#define QMC_STATUS_DRDY       0x01U
#define QMC_STATUS_OVL        0x02U
#define QMC_SYNC_TIMEOUT_MS   10U
#define RAD_TO_CDEG           5729.57795f
#define DEG_TO_RAD_F          0.0174532925f
#define COMPASS_FLASH_MAGIC   0x4D414731U
#define COMPASS_FLASH_VER     1U

compass_data_t g_mag;
compass_cal_t  g_mag_cal;

typedef struct {
    uint32_t magic;
    uint32_t version;
    float    off_x;
    float    off_y;
    float    off_z;
    uint32_t crc32;
} compass_flash_rec_t;

void compass_parse_qmc_xyz(const uint8_t raw[6], int16_t *mx, int16_t *my, int16_t *mz)
{
    if (raw == 0) {
        return;
    }
    uint16_t ux = (uint16_t)raw[0] | ((uint16_t)raw[1] << 8U);
    uint16_t uy = (uint16_t)raw[2] | ((uint16_t)raw[3] << 8U);
    uint16_t uz = (uint16_t)raw[4] | ((uint16_t)raw[5] << 8U);
    if (mx != 0) { *mx = (int16_t)ux; }
    if (my != 0) { *my = (int16_t)uy; }
    if (mz != 0) { *mz = (int16_t)uz; }
}

static void map_raw_float_to_body(float fx, float fy, float fz,
                                  float *bx_fwd, float *by_left, float *bz_up)
{
#if COMPASS_BODY_SWAP_XY
    float rx = fy;
    float ry = fx;
#else
    float rx = fx;
    float ry = fy;
#endif
    if (bx_fwd  != 0) { *bx_fwd  = rx * (float)COMPASS_BODY_X_SIGN; }
    if (by_left != 0) { *by_left = ry * (float)COMPASS_BODY_Y_SIGN; }
    if (bz_up   != 0) { *bz_up   = fz * (float)COMPASS_BODY_Z_SIGN; }
}

void compass_to_body(int16_t mx, int16_t my, int16_t mz,
                     float *bx_fwd, float *by_left, float *bz_up)
{
    map_raw_float_to_body((float)mx, (float)my, (float)mz, bx_fwd, by_left, bz_up);
}

void compass_to_body_cal(int16_t mx, int16_t my, int16_t mz,
                         const compass_cal_t *cal,
                         float *bx_fwd, float *by_left, float *bz_up)
{
    float fx = (float)mx - ((cal != 0) ? cal->off_x : 0.0f);
    float fy = (float)my - ((cal != 0) ? cal->off_y : 0.0f);
    float fz = (float)mz - ((cal != 0) ? cal->off_z : 0.0f);
    map_raw_float_to_body(fx, fy, fz, bx_fwd, by_left, bz_up);
}

static uint16_t wrap_round_cdeg(float cdeg)
{
    while (cdeg < 0.0f) {
        cdeg += 36000.0f;
    }
    while (cdeg >= 36000.0f) {
        cdeg -= 36000.0f;
    }
    int32_t out = (int32_t)(cdeg + 0.5f);
    if ((out < 0) || (out >= 36000)) {
        out = 0;
    }
    return (uint16_t)out;
}

uint16_t compass_heading_cdeg(float bx_fwd, float by_left)
{
    if ((bx_fwd == 0.0f) && (by_left == 0.0f)) {
        return 0U;
    }
    return wrap_round_cdeg(fast_atan2f(by_left, bx_fwd) * RAD_TO_CDEG);
}

uint16_t compass_tilt_heading_cdeg(float bx_fwd, float by_left, float bz_up,
                                   float roll_deg, float pitch_deg, float decl_deg)
{
    float r  = roll_deg  * DEG_TO_RAD_F;
    float p  = pitch_deg * DEG_TO_RAD_F;
    float sr = 0.0f, cr = 1.0f, sp = 0.0f, cp = 1.0f;
    fast_sincosf(r, &sr, &cr);
    fast_sincosf(p, &sp, &cp);

    float y1 = by_left * cr - bz_up * sr;
    float z1 = by_left * sr + bz_up * cr;
    float xh = bx_fwd  * cp - z1    * sp;
    float yh = y1;
    if ((xh == 0.0f) && (yh == 0.0f)) {
        return 0U;
    }
    return wrap_round_cdeg((fast_atan2f(yh, xh) * RAD_TO_CDEG) + (decl_deg * 100.0f));
}

uint16_t compass_norm_cal_mgauss(float bx_fwd, float by_left, float bz_up)
{
    if ((bx_fwd == 0.0f) && (by_left == 0.0f) && (bz_up == 0.0f)) {
        return 0U;
    }
    float mag_lsb = sqrtf(bx_fwd * bx_fwd + by_left * by_left + bz_up * bz_up);
    float mg      = (mag_lsb / COMPASS_LSB_PER_GAUSS) * 1000.0f;
    if (mg <= 0.0f) {
        return 0U;
    }
    if (mg >= 65535.0f) {
        return 65535U;
    }
    return (uint16_t)(mg + 0.5f);
}

uint16_t compass_norm_mgauss(int16_t mx, int16_t my, int16_t mz)
{
    return compass_norm_cal_mgauss((float)mx, (float)my, (float)mz);
}

bool compass_norm_is_healthy(uint16_t norm_mg)
{
    return (norm_mg >= COMPASS_NORM_MIN_MG) && (norm_mg <= COMPASS_NORM_MAX_MG);
}

uint32_t compass_cal_crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFU;
    if (data == 0) {
        return 0U;
    }
    for (uint32_t i = 0U; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            uint32_t mask = (uint32_t)(-(int32_t)(crc & 1U));
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

void compass_cal_init_defaults(compass_cal_t *cal)
{
    if (cal == 0) {
        return;
    }
    memset(cal, 0, sizeof(*cal));
    cal->off_x      = COMPASS_DEFAULT_OFF_X;
    cal->off_y      = COMPASS_DEFAULT_OFF_Y;
    cal->off_z      = COMPASS_DEFAULT_OFF_Z;
    cal->from_flash = 0U;
    cal->state      = (uint8_t)COMPASS_CAL_IDLE;
}

void compass_cal_start(compass_cal_t *cal, uint32_t now_ms)
{
    if (cal == 0) {
        return;
    }
    cal->state      = (uint8_t)COMPASS_CAL_RUNNING;
    cal->sample_cnt = 0U;
    cal->min_x      = 32767;
    cal->max_x      = -32768;
    cal->min_y      = 32767;
    cal->max_y      = -32768;
    cal->min_z      = 32767;
    cal->max_z      = -32768;
    cal->prev_x     = 0;
    cal->prev_y     = 0;
    cal->prev_z     = 0;
    cal->has_prev   = 0U;
    cal->start_ms   = now_ms;
    cal->done_ms    = 0U;
}

void compass_cal_abort(compass_cal_t *cal)
{
    if (cal == 0) {
        return;
    }
    cal->state      = (uint8_t)COMPASS_CAL_IDLE;
    cal->sample_cnt = 0U;
    cal->has_prev   = 0U;
}

static int32_t abs_diff_i16(int16_t a, int16_t b)
{
    int32_t d = (int32_t)a - (int32_t)b;
    return (d < 0) ? -d : d;
}

bool compass_cal_feed(compass_cal_t *cal, int16_t mx, int16_t my, int16_t mz)
{
    if ((cal == 0) || (cal->state != (uint8_t)COMPASS_CAL_RUNNING)) {
        return false;
    }
    if (cal->has_prev != 0U) {
        bool spike = (abs_diff_i16(mx, cal->prev_x) > COMPASS_CAL_SPIKE_LSB) ||
                     (abs_diff_i16(my, cal->prev_y) > COMPASS_CAL_SPIKE_LSB) ||
                     (abs_diff_i16(mz, cal->prev_z) > COMPASS_CAL_SPIKE_LSB);
        cal->prev_x = mx;
        cal->prev_y = my;
        cal->prev_z = mz;
        if (spike) {
            return false;
        }
    } else {
        cal->prev_x   = mx;
        cal->prev_y   = my;
        cal->prev_z   = mz;
        cal->has_prev = 1U;
    }

    if (mx < cal->min_x) { cal->min_x = mx; }
    if (mx > cal->max_x) { cal->max_x = mx; }
    if (my < cal->min_y) { cal->min_y = my; }
    if (my > cal->max_y) { cal->max_y = my; }
    if (mz < cal->min_z) { cal->min_z = mz; }
    if (mz > cal->max_z) { cal->max_z = mz; }

    if (cal->sample_cnt < 65535U) {
        cal->sample_cnt++;
    }
    return true;
}

bool compass_cal_evaluate(const compass_cal_t *cal,
                          float *out_ox, float *out_oy, float *out_oz)
{
    if ((cal == 0) || (cal->sample_cnt < COMPASS_CAL_MIN_SAMPLES)) {
        return false;
    }
    int32_t sx = (int32_t)cal->max_x - (int32_t)cal->min_x;
    int32_t sy = (int32_t)cal->max_y - (int32_t)cal->min_y;
    int32_t sz = (int32_t)cal->max_z - (int32_t)cal->min_z;
    if ((sx < COMPASS_CAL_MIN_SPAN) || (sx > COMPASS_CAL_MAX_SPAN) ||
        (sy < COMPASS_CAL_MIN_SPAN) || (sy > COMPASS_CAL_MAX_SPAN) ||
        (sz < COMPASS_CAL_MIN_SPAN) || (sz > COMPASS_CAL_MAX_SPAN)) {
        return false;
    }
    if (out_ox != 0) { *out_ox = 0.5f * ((float)cal->min_x + (float)cal->max_x); }
    if (out_oy != 0) { *out_oy = 0.5f * ((float)cal->min_y + (float)cal->max_y); }
    if (out_oz != 0) { *out_oz = 0.5f * ((float)cal->min_z + (float)cal->max_z); }
    return true;
}

#if !defined(HOST_TEST)

typedef enum {
    MAG_ST_IDLE = 0,
    MAG_ST_WAIT_STATUS,
    MAG_ST_WAIT_DATA,
    MAG_ST_RECFG_SIGN,
    MAG_ST_RECFG_CTRL2,
    MAG_ST_RECFG_CTRL1
} mag_state_t;

static mag_state_t  s_st          = MAG_ST_IDLE;
static uint8_t      s_status_buf[3];
static uint8_t      s_rx_buf[6];
static uint8_t      s_tx_val      = 0U;
static volatile int s_txn_done    = 0;
static uint32_t     s_last_ms     = 0U;
static uint32_t     s_next_try_ms = 0U;
static uint8_t      s_consec_err  = 0U;

static void mag_txn_cb(void *ctx, int status)
{
    (void)ctx;
    s_txn_done = (status == 0) ? 1 : -1;
}

static void mag_on_i2c_err(uint32_t now_ms)
{
    g_mag.read_err++;
    if (++s_consec_err >= COMPASS_CONSEC_ERR_MAX) {
        g_mag.ok = 0U;
    }
    s_next_try_ms = now_ms + COMPASS_ERR_BACKOFF_MS;
    s_st          = MAG_ST_IDLE;
}

static bool submit_write_reg(uint8_t reg, uint8_t val)
{
    s_tx_val   = val;
    s_txn_done = 0;
    i2c_txn_t t = {
        .addr7      = QMC5883P_I2C_ADDR,
        .op         = I2C_OP_WRITE_MEM,
        .reg        = reg,
        .buf        = &s_tx_val,
        .len        = 1U,
        .prio       = I2C_PRIO_LOW,
        .timeout_ms = I2C_LOW_TIMEOUT_MS,
        .done       = mag_txn_cb,
        .ctx        = NULL
    };
    return i2c_bus_submit(&t);
}

bool compass_flash_load(compass_cal_t *cal)
{
    compass_cal_init_defaults(cal);
    if (cal == 0) {
        return false;
    }
    compass_flash_rec_t rec;
    memcpy(&rec, (const void *)(uintptr_t)COMPASS_FLASH_PAGE_ADDR, sizeof(rec));
    if ((rec.magic != COMPASS_FLASH_MAGIC) || (rec.version != COMPASS_FLASH_VER)) {
        return false;
    }
    uint32_t expected = compass_cal_crc32((const uint8_t *)&rec, 20U);
    if (rec.crc32 != expected) {
        return false;
    }
    if (!(rec.off_x > -15000.0f && rec.off_x < 15000.0f) ||
        !(rec.off_y > -15000.0f && rec.off_y < 15000.0f) ||
        !(rec.off_z > -15000.0f && rec.off_z < 15000.0f)) {
        return false;
    }
    cal->off_x      = rec.off_x;
    cal->off_y      = rec.off_y;
    cal->off_z      = rec.off_z;
    cal->from_flash = 1U;
    return true;
}

bool compass_flash_save(float ox, float oy, float oz)
{
    extern uint32_t _sidata;
    extern uint32_t _sdata;
    extern uint32_t _edata;
    uint32_t fw_end = (uint32_t)(uintptr_t)&_sidata +
                      ((uint32_t)(uintptr_t)&_edata - (uint32_t)(uintptr_t)&_sdata);
    if (fw_end >= COMPASS_FLASH_PAGE_ADDR) {
        return false;
    }

    compass_flash_rec_t rec;
    rec.magic   = COMPASS_FLASH_MAGIC;
    rec.version = COMPASS_FLASH_VER;
    rec.off_x   = ox;
    rec.off_y   = oy;
    rec.off_z   = oz;
    rec.crc32   = compass_cal_crc32((const uint8_t *)&rec, 20U);

    safety_feed();
    if (HAL_FLASH_Unlock() != HAL_OK) {
        return false;
    }

    FLASH_EraseInitTypeDef er;
    memset(&er, 0, sizeof(er));
    er.TypeErase   = FLASH_TYPEERASE_PAGES;
    er.PageAddress = COMPASS_FLASH_PAGE_ADDR;
    er.NbPages     = 1U;
    uint32_t page_err = 0U;
    bool ok = (HAL_FLASHEx_Erase(&er, &page_err) == HAL_OK) && (page_err == 0xFFFFFFFFU);

    if (ok) {
        uint32_t words[6];
        memcpy(words, &rec, sizeof(rec));
        for (uint32_t i = 0U; i < 6U; i++) {
            uint32_t addr = COMPASS_FLASH_PAGE_ADDR + (i * 4U);
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, words[i]) != HAL_OK) {
                ok = false;
                break;
            }
        }
    }

    (void)HAL_FLASH_Lock();
    safety_feed();

    if (!ok) {
        return false;
    }

    compass_flash_rec_t rb;
    memcpy(&rb, (const void *)(uintptr_t)COMPASS_FLASH_PAGE_ADDR, sizeof(rb));
    return (memcmp(&rb, &rec, sizeof(rec)) == 0);
}

bool compass_init(void)
{
    memset(&g_mag, 0, sizeof(g_mag));
    (void)compass_flash_load(&g_mag_cal);
    s_st            = MAG_ST_IDLE;
    s_status_buf[0] = 0U;
    s_status_buf[1] = 0U;
    s_status_buf[2] = 0U;
    s_tx_val        = 0U;
    s_txn_done      = 0;
    s_last_ms       = 0U;
    s_next_try_ms   = 0U;
    s_consec_err    = 0U;

    g_mag.addr7 = QMC5883P_I2C_ADDR;

    uint8_t id = 0U;
    safety_feed();
    if (!i2c_bus_read_sync(QMC5883P_I2C_ADDR, QMC_REG_CHIP_ID, &id, 1U, QMC_SYNC_TIMEOUT_MS)) {
        return false;
    }
    g_mag.chip_id = id;
    if (id != COMPASS_QMC_CHIP_ID) {
        return false;
    }

    uint8_t val = QMC_SOFT_RESET_CMD;
    safety_feed();
    if (!i2c_bus_write_sync(QMC5883P_I2C_ADDR, QMC_REG_CTRL2, &val, 1U, QMC_SYNC_TIMEOUT_MS)) {
        return false;
    }

    uint32_t t0 = millis();
    while ((millis() - t0) < 25U) {
        safety_feed();
    }

    val = COMPASS_QMC_XYZ_SIGN;
    safety_feed();
    if (!i2c_bus_write_sync(QMC5883P_I2C_ADDR, QMC_REG_XYZ_SIGN, &val, 1U, QMC_SYNC_TIMEOUT_MS)) {
        return false;
    }

    val = COMPASS_QMC_CTRL2;
    safety_feed();
    if (!i2c_bus_write_sync(QMC5883P_I2C_ADDR, QMC_REG_CTRL2, &val, 1U, QMC_SYNC_TIMEOUT_MS)) {
        return false;
    }

    val = COMPASS_QMC_CTRL1;
    safety_feed();
    if (!i2c_bus_write_sync(QMC5883P_I2C_ADDR, QMC_REG_CTRL1, &val, 1U, QMC_SYNC_TIMEOUT_MS)) {
        return false;
    }

    uint8_t rb[2] = {0U, 0U};
    safety_feed();
    if (!i2c_bus_read_sync(QMC5883P_I2C_ADDR, QMC_REG_CTRL1, rb, 2U, QMC_SYNC_TIMEOUT_MS)) {
        return false;
    }
    g_mag.ctrl1_rb = rb[0];
    g_mag.ctrl2_rb = rb[1];
    if (rb[0] != COMPASS_QMC_CTRL1) {
        return false;
    }

    g_mag.ok = 1U;
    return true;
}

void compass_task(uint32_t now_ms)
{
    if (g_mag.ok == 0U) {
        return;
    }

    if (s_st == MAG_ST_IDLE) {
        if ((int32_t)(now_ms - s_next_try_ms) < 0) {
            return;
        }
        if ((now_ms - s_last_ms) < COMPASS_READ_MS) {
            return;
        }
        s_txn_done = 0;
        i2c_txn_t t = {
            .addr7      = QMC5883P_I2C_ADDR,
            .op         = I2C_OP_READ_MEM,
            .reg        = QMC_REG_STATUS,
            .buf        = s_status_buf,
            .len        = 3U,
            .prio       = I2C_PRIO_LOW,
            .timeout_ms = I2C_LOW_TIMEOUT_MS,
            .done       = mag_txn_cb,
            .ctx        = NULL
        };
        if (i2c_bus_submit(&t)) {
            s_st = MAG_ST_WAIT_STATUS;
        }
    } else if (s_st == MAG_ST_WAIT_STATUS) {
        if (s_txn_done < 0) {
            mag_on_i2c_err(now_ms);
        } else if (s_txn_done == 1) {
            uint8_t st = s_status_buf[0];
            uint8_t c1 = s_status_buf[1];
            uint8_t c2 = s_status_buf[2];
            g_mag.status   = st;
            g_mag.ctrl1_rb = c1;
            g_mag.ctrl2_rb = c2;
            if (c1 != COMPASS_QMC_CTRL1) {
                g_mag.recfg_cnt++;
                if (g_mag.recfg_cnt > COMPASS_RECFG_MAX) {
                    g_mag.ok = 0U;
                    s_st     = MAG_ST_IDLE;
                } else if (submit_write_reg(QMC_REG_XYZ_SIGN, COMPASS_QMC_XYZ_SIGN)) {
                    s_st = MAG_ST_RECFG_SIGN;
                } else {
                    s_next_try_ms = now_ms + COMPASS_ERR_BACKOFF_MS;
                    s_st          = MAG_ST_IDLE;
                }
            } else if ((st & QMC_STATUS_OVL) != 0U) {
                g_mag.ovl_cnt++;
                s_last_ms = now_ms;
                s_st      = MAG_ST_IDLE;
            } else if ((st & QMC_STATUS_DRDY) != 0U) {
                s_txn_done = 0;
                i2c_txn_t t = {
                    .addr7      = QMC5883P_I2C_ADDR,
                    .op         = I2C_OP_READ_MEM,
                    .reg        = QMC_REG_DATA_X_L,
                    .buf        = s_rx_buf,
                    .len        = 6U,
                    .prio       = I2C_PRIO_LOW,
                    .timeout_ms = I2C_LOW_TIMEOUT_MS,
                    .done       = mag_txn_cb,
                    .ctx        = NULL
                };
                if (i2c_bus_submit(&t)) {
                    s_st = MAG_ST_WAIT_DATA;
                } else {
                    s_st = MAG_ST_IDLE;
                }
            } else {
                s_last_ms = now_ms;
                s_st      = MAG_ST_IDLE;
            }
        }
    } else if (s_st == MAG_ST_WAIT_DATA) {
        if (s_txn_done < 0) {
            mag_on_i2c_err(now_ms);
        } else if (s_txn_done == 1) {
            int16_t nx = 0, ny = 0, nz = 0;
            s_consec_err = 0U;
            compass_parse_qmc_xyz(s_rx_buf, &nx, &ny, &nz);
            g_mag.mx        = nx;
            g_mag.my        = ny;
            g_mag.mz        = nz;
            g_mag.sample_ms = now_ms;
            g_mag.read_ok++;
            s_last_ms = now_ms;
            s_st      = MAG_ST_IDLE;
        }
    } else if (s_st == MAG_ST_RECFG_SIGN) {
        if (s_txn_done < 0) {
            mag_on_i2c_err(now_ms);
        } else if (s_txn_done == 1) {
            if (submit_write_reg(QMC_REG_CTRL2, COMPASS_QMC_CTRL2)) {
                s_st = MAG_ST_RECFG_CTRL2;
            } else {
                s_next_try_ms = now_ms + COMPASS_ERR_BACKOFF_MS;
                s_st          = MAG_ST_IDLE;
            }
        }
    } else if (s_st == MAG_ST_RECFG_CTRL2) {
        if (s_txn_done < 0) {
            mag_on_i2c_err(now_ms);
        } else if (s_txn_done == 1) {
            if (submit_write_reg(QMC_REG_CTRL1, COMPASS_QMC_CTRL1)) {
                s_st = MAG_ST_RECFG_CTRL1;
            } else {
                s_next_try_ms = now_ms + COMPASS_ERR_BACKOFF_MS;
                s_st          = MAG_ST_IDLE;
            }
        }
    } else if (s_st == MAG_ST_RECFG_CTRL1) {
        if (s_txn_done < 0) {
            mag_on_i2c_err(now_ms);
        } else if (s_txn_done == 1) {
            s_last_ms     = now_ms;
            s_next_try_ms = now_ms + COMPASS_READ_MS;
            s_st          = MAG_ST_IDLE;
        }
    }
}

#else

bool compass_flash_load(compass_cal_t *cal)
{
    compass_cal_init_defaults(cal);
    return false;
}

bool compass_flash_save(float ox, float oy, float oz)
{
    (void)ox;
    (void)oy;
    (void)oz;
    return true;
}

bool compass_init(void)
{
    compass_cal_init_defaults(&g_mag_cal);
    return false;
}

void compass_task(uint32_t now_ms)
{
    (void)now_ms;
}

#endif
