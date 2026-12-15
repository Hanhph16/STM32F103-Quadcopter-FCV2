#ifndef DRIVERS_COMPASS_H_
#define DRIVERS_COMPASS_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int16_t  mx;
    int16_t  my;
    int16_t  mz;
    uint8_t  status;
    uint8_t  ok;
    uint8_t  chip_id;
    uint8_t  ctrl1_rb;
    uint8_t  ctrl2_rb;
    uint8_t  addr7;
    uint32_t sample_ms;
    uint32_t read_ok;
    uint32_t read_err;
    uint32_t ovl_cnt;
    uint32_t recfg_cnt;
} compass_data_t;

typedef enum {
    COMPASS_CAL_IDLE = 0,
    COMPASS_CAL_RUNNING = 1,
    COMPASS_CAL_DONE_OK = 2,
    COMPASS_CAL_DONE_ERR = 3
} compass_cal_state_t;

typedef struct {
    float    off_x;
    float    off_y;
    float    off_z;
    uint8_t  from_flash;
    uint8_t  state;
    uint16_t sample_cnt;
    int16_t  min_x;
    int16_t  max_x;
    int16_t  min_y;
    int16_t  max_y;
    int16_t  min_z;
    int16_t  max_z;
    int16_t  prev_x;
    int16_t  prev_y;
    int16_t  prev_z;
    uint8_t  has_prev;
    uint8_t  reserved[3];
    uint32_t start_ms;
    uint32_t done_ms;
} compass_cal_t;

extern compass_data_t g_mag;
extern compass_cal_t  g_mag_cal;

bool     compass_init(void);
void     compass_task(uint32_t now_ms);

void     compass_parse_qmc_xyz(const uint8_t raw[6], int16_t *mx, int16_t *my, int16_t *mz);
void     compass_to_body(int16_t mx, int16_t my, int16_t mz,
                         float *bx_fwd, float *by_left, float *bz_up);
void     compass_to_body_cal(int16_t mx, int16_t my, int16_t mz,
                             const compass_cal_t *cal,
                             float *bx_fwd, float *by_left, float *bz_up);
uint16_t compass_heading_cdeg(float bx_fwd, float by_left);
uint16_t compass_tilt_heading_cdeg(float bx_fwd, float by_left, float bz_up,
                                   float roll_deg, float pitch_deg, float decl_deg);
uint16_t compass_norm_mgauss(int16_t mx, int16_t my, int16_t mz);
uint16_t compass_norm_cal_mgauss(float bx_fwd, float by_left, float bz_up);
bool     compass_norm_is_healthy(uint16_t norm_mg);

void     compass_cal_init_defaults(compass_cal_t *cal);
void     compass_cal_start(compass_cal_t *cal, uint32_t now_ms);
void     compass_cal_abort(compass_cal_t *cal);
bool     compass_cal_feed(compass_cal_t *cal, int16_t mx, int16_t my, int16_t mz);
bool     compass_cal_evaluate(const compass_cal_t *cal,
                              float *out_ox, float *out_oy, float *out_oz);
uint32_t compass_cal_crc32(const uint8_t *data, uint32_t len);
bool     compass_flash_load(compass_cal_t *cal);
bool     compass_flash_save(float ox, float oy, float oz);

#endif
