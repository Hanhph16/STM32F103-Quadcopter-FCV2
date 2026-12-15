#ifndef SERVICES_ALT_ESTIMATOR_H_
#define SERVICES_ALT_ESTIMATOR_H_

#include <stdbool.h>
#include <stdint.h>

#define ALT_FLAG_BARO_HEALTHY  (1U << 0)
#define ALT_FLAG_EST_VALID     (1U << 1)
#define ALT_FLAG_GROUND_READY  (1U << 2)
#define ALT_FLAG_SWB_ON        (1U << 3)
#define ALT_FLAG_SWD_ON        (1U << 4)
#define ALT_FLAG_SWB_SEEN_OFF  (1U << 5)
#define ALT_FLAG_SWD_SEEN_OFF  (1U << 6)
#define ALT_FLAG_HIGH_VIB      (1U << 7)

typedef struct {
    float    h_m;
    float    v_ms;
    float    b_ms2;

    float    p00;
    float    p01;
    float    p02;
    float    p11;
    float    p12;
    float    p22;

    float    a_lpf1;
    float    a_lpf2;
    float    a_hp_ref;
    float    vib_ms2;
    bool     high_vib;

    float    baro_alt_m;
    float    a_up_ms2;
    float    a_filt_ms2;
    uint16_t baro_age_ms;
    uint16_t outlier_cnt;
    uint8_t  consec_outliers;

    bool     baro_healthy;
    bool     est_valid;
    bool     ground_ready;
    bool     air_cushion_guard;

    float    ground_pa;
    float    gnd_base_pa;
    float    gnd_delta_sum;
    uint16_t gnd_cnt;
    uint32_t session_start_ms;
    bool     session_active;

    uint32_t last_baro_ms;
    bool     has_last_baro;
} alt_est_t;

float   alt_baro_pa_to_m(float press_pa, float ground_pa);
float   alt_accel_up_ms2(int16_t ax, int16_t ay, int16_t az,
                         float roll_grav_deg, float pitch_grav_deg,
                         float g_ref, bool rotate_yaw_180);

void    alt_est_init(alt_est_t *e);
void    alt_est_reset(alt_est_t *e);
void    alt_est_start_session(alt_est_t *e, uint32_t now_ms);
void    alt_est_step(alt_est_t *e, uint32_t now_ms, float dt,
                     float a_up_ms2,
                     bool baro_ok, float baro_press_pa, uint32_t baro_sample_ms,
                     float thr_norm);
uint8_t alt_est_build_flags(const alt_est_t *e,
                            bool swb_on, bool swd_on,
                            bool swb_seen_off, bool swd_seen_off);

#endif
