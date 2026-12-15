#ifndef APP_TELEMETRY_H_
#define APP_TELEMETRY_H_

#include <stdint.h>
#include <stdbool.h>
#include "app/flight_ctrl.h"
#include "services/attitude.h"
#include "drivers/mpu6050.h"

typedef struct {
    uint16_t c5;
    uint8_t  arm_sw;
    uint8_t  arm_block_reason;
    int32_t  pid_i_roll;
    int32_t  pid_i_pitch;
    int32_t  pid_out_roll;
    int32_t  pid_out_pitch;
} tlm_extra_t;

typedef struct {
    int32_t  alt_cm;
    int32_t  vz_cms;
    int32_t  baro_alt_cm;
    int32_t  aup_mg;
    int32_t  bias_mg;
    uint16_t baro_age_ms;
    uint16_t outliers;
    uint16_t c6;
    uint16_t c7;
    uint16_t c8;
    uint8_t  flags;
    uint8_t  alt_mode;
    int32_t  h_sp_cm;
    int32_t  vz_sp_cms;
    uint16_t thr_hover_dshot;
    uint16_t thr_alt_dshot;
} tlm_alt_t;

typedef struct {
    uint8_t  fix;
    uint8_t  sats;
    uint16_t hdop_x100;
    int32_t  lat_e7;
    int32_t  lon_e7;
    int32_t  alt_mm;
    int32_t  spd_cms;
    int32_t  crs_cdeg;
    uint32_t utc_hms;
    uint16_t age_ms;
    uint32_t rx_bytes;
    uint32_t nmea_ok;
    uint32_t nmea_bad;
    bool     has_new;
} tlm_gps_t;

typedef struct {
    int16_t  mx;
    int16_t  my;
    int16_t  mz;
    uint16_t norm_mg;
    uint16_t hdg_cdeg;
    uint16_t age_ms;
    uint8_t  status;
    uint8_t  ok;
    uint32_t read_ok;
    uint32_t read_err;
    uint16_t yaw_cdeg;
    uint8_t  cal_flags;
} tlm_mag_t;

typedef struct {
    int32_t  pn_cm;
    int32_t  pe_cm;
    int32_t  vn_cms;
    int32_t  ve_cms;
    int32_t  gn_cm;
    int32_t  ge_cm;
    int32_t  an_mg;
    int32_t  ae_mg;
    int32_t  bn_mg;
    int32_t  be_mg;
    uint8_t  flags;
} tlm_pos_t;

void     telemetry_init(void);
void     telemetry_task(fc_state_t state, const att_t *att, const imu_raw_t *raw,
                        const uint16_t rc_ch[4], const uint16_t motor_dshot[4],
                        const tlm_extra_t *extra);
void     telemetry_alt_task(fc_state_t state, const tlm_alt_t *alt);
bool     telemetry_gps_task(fc_state_t state, const tlm_gps_t *gps);
void     telemetry_mag_task(fc_state_t state, const tlm_mag_t *mag);
void     telemetry_pos_task(fc_state_t state, const tlm_pos_t *pos);
bool     telemetry_uart_should_send(fc_state_t state);

uint8_t  tlm_xor_checksum(const char *buf, uint16_t start, uint16_t end);
uint16_t tlm_format_fc(char *buf, uint16_t cap,
                        uint32_t seq, uint32_t t_ms, uint32_t state,
                        int32_t roll_cdeg, int32_t pitch_cdeg,
                        int16_t gx, int16_t gy, int16_t gz,
                        int16_t ax, int16_t ay, int16_t az,
                        int32_t press_pa, int32_t temp_cdeg,
                        uint16_t c1, uint16_t c2, uint16_t c3, uint16_t c4,
                        uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4,
                        uint32_t loop_us, uint32_t i2c_err,
                        uint16_t c5, uint8_t arm_sw, uint8_t arm_block_reason,
                        int32_t pid_i_roll, int32_t pid_i_pitch,
                        int32_t pid_out_roll, int32_t pid_out_pitch,
                        uint32_t uart_sent, uint32_t uart_drop);
uint16_t tlm_format_alt(char *buf, uint16_t cap,
                        uint32_t seq, uint32_t t_ms, uint32_t state,
                        int32_t alt_cm, int32_t vz_cms, int32_t baro_alt_cm,
                        int32_t aup_mg, int32_t bias_mg,
                        uint16_t baro_age_ms, uint16_t outliers,
                        uint16_t c6, uint16_t c7, uint16_t c8,
                        uint8_t flags, uint8_t alt_mode,
                        int32_t h_sp_cm, int32_t vz_sp_cms,
                        uint16_t thr_hover_us, uint16_t thr_alt_us);
uint16_t tlm_format_gps(char *buf, uint16_t cap,
                        uint32_t seq, uint32_t t_ms, uint32_t state,
                        uint8_t fix, uint8_t sats, uint16_t hdop_x100,
                        int32_t lat_e7, int32_t lon_e7, int32_t alt_mm,
                        int32_t spd_cms, int32_t crs_cdeg, uint32_t utc_hms,
                        uint16_t age_ms, uint32_t rx_bytes,
                        uint32_t nmea_ok, uint32_t nmea_bad);
uint16_t tlm_format_mag(char *buf, uint16_t cap,
                        uint32_t seq, uint32_t t_ms, uint32_t state,
                        int16_t mx, int16_t my, int16_t mz,
                        uint16_t norm_mg, uint16_t hdg_cdeg, uint16_t age_ms,
                        uint8_t status, uint8_t ok,
                        uint32_t read_ok, uint32_t read_err,
                        uint16_t yaw_cdeg, uint8_t cal_flags);
uint16_t tlm_format_pos(char *buf, uint16_t cap,
                        uint32_t seq, uint32_t t_ms, uint32_t state,
                        int32_t pn_cm, int32_t pe_cm,
                        int32_t vn_cms, int32_t ve_cms,
                        int32_t gn_cm, int32_t ge_cm,
                        int32_t an_mg, int32_t ae_mg,
                        int32_t bn_mg, int32_t be_mg,
                        uint8_t flags);

#endif
