#ifndef SERVICES_POS_ESTIMATOR_H_
#define SERVICES_POS_ESTIMATOR_H_

#include <stdbool.h>
#include <stdint.h>

#define POS_FLAG_ORIGIN    (1U << 0U)
#define POS_FLAG_GPS_OK    (1U << 1U)
#define POS_FLAG_HDG_OK    (1U << 2U)
#define POS_FLAG_VALID     (1U << 3U)
#define POS_FLAG_HIGH_VIB  (1U << 4U)
#define POS_FLAG_GLITCH    (1U << 5U)
#define POS_FLAG_CTRL_HOLD (1U << 6U)
#define POS_FLAG_CTRL_MOVE (1U << 7U)

typedef struct {
    int32_t  lat_e7;
    int32_t  lon_e7;
    int32_t  spd_cms;
    int32_t  crs_cdeg;
    uint32_t last_fix_ms;
    uint16_t hdop_x100;
    uint8_t  fix;
    uint8_t  sats;
    uint8_t  rmc_valid;
    uint8_t  _pad[3];
} pos_gps_in_t;

typedef struct {
    int32_t  origin_lat_e7;
    int32_t  origin_lon_e7;
    float    lon_scale;
    float    pn_m;
    float    pe_m;
    float    vn_ms;
    float    ve_ms;
    float    bn_ms2;
    float    be_ms2;
    float    gps_n_m;
    float    gps_e_m;
    float    an_filt_ms2;
    float    ae_filt_ms2;
    float    an_lpf1;
    float    ae_lpf1;
    uint32_t last_gps_ms;
    uint8_t  glitch_cnt;
    uint8_t  flags;
    bool     origin_set;
    bool     gps_healthy;
    bool     pos_valid;
    bool     session_active;
    bool     lpf_inited;
    uint8_t  _pad;
} pos_est_t;

void pos_accel_ne_ms2(int16_t ax, int16_t ay, int16_t az,
                      float roll_grav_deg, float pitch_grav_deg,
                      float heading_deg, bool rotate_yaw_180,
                      float *a_north_ms2, float *a_east_ms2);
void pos_gps_to_ne(int32_t lat_e7, int32_t lon_e7,
                   int32_t origin_lat_e7, int32_t origin_lon_e7,
                   float lon_scale, float *n_m, float *e_m);
void pos_gps_vel_ne(int32_t spd_cms, int32_t crs_cdeg,
                    float *vn_ms, float *ve_ms);

void pos_est_init(pos_est_t *e);
void pos_est_start_session(pos_est_t *e, uint32_t now_ms);
void pos_est_step(pos_est_t *e, uint32_t now_ms, float dt,
                  float a_north_ms2, float a_east_ms2,
                  bool heading_valid, bool high_vib,
                  const pos_gps_in_t *gps);

#endif
