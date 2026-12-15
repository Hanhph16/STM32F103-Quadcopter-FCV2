#ifndef SERVICES_POS_CTRL_H_
#define SERVICES_POS_CTRL_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    POS_CTRL_OFF        = 0U,
    POS_CTRL_HOLDING    = 1U,
    POS_CTRL_PILOT_MOVE = 2U
} pos_ctrl_state_t;

typedef struct {
    uint32_t now_ms;
    float    dt;
    bool     armed;
    bool     failsafe;
    bool     alt_hold_active;
    bool     pos_valid;
    bool     mag_healthy;
    bool     high_vib;

    float    pn_m;
    float    pe_m;
    float    vn_ms;
    float    ve_ms;
    float    heading_deg;
    float    stick_roll;
    float    stick_pitch;
} pos_ctrl_in_t;

typedef struct {
    float            roll_deg;
    float            pitch_deg;
    pos_ctrl_state_t state;
} pos_ctrl_out_t;

typedef struct {
    pos_ctrl_state_t state;
    bool             reanchor_pending;
    uint8_t          div_cnt;
    uint32_t         reanchor_start_ms;
    float            sp_n_m;
    float            sp_e_m;
    float            vel_i_n;
    float            vel_i_e;
    float            prev_vn_ms;
    float            prev_ve_ms;
    float            vel_d_n;
    float            vel_d_e;
    bool             d_inited;
    float            target_roll_deg;
    float            target_pitch_deg;
    float            roll_deg;
    float            pitch_deg;
} pos_ctrl_t;

void pos_ctrl_init(pos_ctrl_t *c);
void pos_ctrl_ne_to_body_deg(float an_ms2, float ae_ms2,
                             float heading_deg, float max_tilt_deg,
                             float *roll_deg, float *pitch_deg);
pos_ctrl_out_t pos_ctrl_step(pos_ctrl_t *c, const pos_ctrl_in_t *in);

#ifdef __cplusplus
}
#endif

#endif
