#include "services/pos_ctrl.h"
#include "services/fast_math.h"
#include "config/config.h"

#include <math.h>
#include <string.h>

#define POSC_DEG2RAD_F 0.0174532925f
#define POSC_RAD2DEG_F 57.2957795f

static void clamp_vec2(float *x, float *y, float max_len)
{
    float len_sq = (*x) * (*x) + (*y) * (*y);
    float lim_sq = max_len * max_len;
    if ((max_len > 0.0f) && (len_sq > lim_sq)) {
        float scale = max_len / sqrtf(len_sq);
        *x *= scale;
        *y *= scale;
    }
}

static float slew_toward(float cur, float target, float max_step)
{
    float diff = target - cur;
    if (diff > max_step) { return cur + max_step; }
    if (diff < -max_step) { return cur - max_step; }
    return target;
}

void pos_ctrl_init(pos_ctrl_t *c)
{
    if (c == 0) {
        return;
    }
    (void)memset(c, 0, sizeof(*c));
    c->state = POS_CTRL_OFF;
}

void pos_ctrl_ne_to_body_deg(float an_ms2, float ae_ms2,
                             float heading_deg, float max_tilt_deg,
                             float *roll_deg, float *pitch_deg)
{
    float spsi = 0.0f, cpsi = 1.0f;
    fast_sincosf(heading_deg * POSC_DEG2RAD_F, &spsi, &cpsi);

    float a_fwd   =  an_ms2 * cpsi + ae_ms2 * spsi;
    float a_right = -an_ms2 * spsi + ae_ms2 * cpsi;

    float p_rad = -fast_atan2f(a_fwd, ALT_GRAVITY_MS2);
    float r_rad =  fast_atan2f(a_right * fast_cosf(p_rad), ALT_GRAVITY_MS2);
    float r     = r_rad * POSC_RAD2DEG_F;
    float p     = p_rad * POSC_RAD2DEG_F;
    clamp_vec2(&r, &p, max_tilt_deg);

    if (roll_deg  != 0) { *roll_deg  = r; }
    if (pitch_deg != 0) { *pitch_deg = p; }
}

pos_ctrl_out_t pos_ctrl_step(pos_ctrl_t *c, const pos_ctrl_in_t *in)
{
    pos_ctrl_out_t out = { 0.0f, 0.0f, POS_CTRL_OFF };
    if ((c == 0) || (in == 0)) {
        return out;
    }

    float dt = ((in->dt > 0.0005f) && (in->dt < 0.1f)) ? in->dt : CTRL_DT;
    bool gate_ok = in->armed && !in->failsafe &&
                   in->alt_hold_active && in->pos_valid && in->mag_healthy;

    if (!gate_ok) {
        c->state            = POS_CTRL_OFF;
        c->reanchor_pending = false;
        c->div_cnt          = 0U;
        c->vel_i_n          = 0.0f;
        c->vel_i_e          = 0.0f;
        c->vel_d_n          = 0.0f;
        c->vel_d_e          = 0.0f;
        c->d_inited         = false;
        c->target_roll_deg  = 0.0f;
        c->target_pitch_deg = 0.0f;
    } else {
        bool pilot_moving = (fabsf(in->stick_roll)  > POS_CTRL_STICK_DB) ||
                            (fabsf(in->stick_pitch) > POS_CTRL_STICK_DB);
        if (pilot_moving) {
            float decay = 1.0f - (0.5f * dt);
            if (decay < 0.0f) { decay = 0.0f; }
            c->state             = POS_CTRL_PILOT_MOVE;
            c->reanchor_pending  = true;
            c->reanchor_start_ms = in->now_ms;
            c->div_cnt           = 0U;
            c->sp_n_m            = in->pn_m;
            c->sp_e_m            = in->pe_m;
            c->vel_i_n          *= decay;
            c->vel_i_e          *= decay;
            c->vel_d_n           = 0.0f;
            c->vel_d_e           = 0.0f;
            c->d_inited          = false;
            c->target_roll_deg   = 0.0f;
            c->target_pitch_deg  = 0.0f;
        } else {
            pos_ctrl_state_t prev_state = c->state;
            if (prev_state == POS_CTRL_OFF) {
                c->state            = POS_CTRL_HOLDING;
                c->reanchor_pending = false;
                c->sp_n_m           = in->pn_m;
                c->sp_e_m           = in->pe_m;
                c->vel_i_n          = 0.0f;
                c->vel_i_e          = 0.0f;
                c->vel_d_n          = 0.0f;
                c->vel_d_e          = 0.0f;
                c->d_inited         = false;
                c->div_cnt          = (uint8_t)(POS_CTRL_DIV - 1U);
            } else if (prev_state == POS_CTRL_PILOT_MOVE) {
                c->state            = POS_CTRL_HOLDING;
                c->reanchor_pending = false;
                c->sp_n_m           = in->pn_m + (in->vn_ms * POS_CTRL_DECEL_TIME_S);
                c->sp_e_m           = in->pe_m + (in->ve_ms * POS_CTRL_DECEL_TIME_S);
                c->div_cnt          = (uint8_t)(POS_CTRL_DIV - 1U);
            }

            if (c->reanchor_pending) {
                c->sp_n_m = in->pn_m;
                c->sp_e_m = in->pe_m;
                float v2 = in->vn_ms * in->vn_ms + in->ve_ms * in->ve_ms;
                if (((in->now_ms - c->reanchor_start_ms) >= POS_CTRL_REANCHOR_MS) ||
                    (v2 <= (POS_CTRL_REANCHOR_VEL_MS * POS_CTRL_REANCHOR_VEL_MS))) {
                    c->reanchor_pending = false;
                }
            }

            if (c->div_cnt < 255U) {
                c->div_cnt++;
            }
            if (c->div_cnt >= (uint8_t)POS_CTRL_DIV) {
                float dt_pos = (float)c->div_cnt * dt;
                c->div_cnt = 0U;

                float err_n = c->sp_n_m - in->pn_m;
                float err_e = c->sp_e_m - in->pe_m;

                float vx_sp = POS_CTRL_POS_P * err_n;
                float vy_sp = POS_CTRL_POS_P * err_e;
                clamp_vec2(&vx_sp, &vy_sp, POS_CTRL_MAX_VEL_MS);

                {
                    float v_len   = sqrtf(vx_sp * vx_sp + vy_sp * vy_sp);
                    float v_scale = (POS_CTRL_MAX_VEL_MS > 0.0f) ? (v_len / POS_CTRL_MAX_VEL_MS) : 0.0f;
                    if (v_scale > 1.0f) { v_scale = 1.0f; }
                    float expo_f  = 1.0f - (POS_CTRL_POS_EXPO * (1.0f - (v_scale * v_scale)));
                    vx_sp *= expo_f;
                    vy_sp *= expo_f;
                }

                float ev_n = vx_sp - in->vn_ms;
                float ev_e = vy_sp - in->ve_ms;

                if (!c->d_inited) {
                    c->prev_vn_ms = in->vn_ms;
                    c->prev_ve_ms = in->ve_ms;
                    c->vel_d_n    = 0.0f;
                    c->vel_d_e    = 0.0f;
                    c->d_inited   = true;
                } else {
                    float dvn     = -(in->vn_ms - c->prev_vn_ms) / dt_pos;
                    float dve     = -(in->ve_ms - c->prev_ve_ms) / dt_pos;
                    c->prev_vn_ms = in->vn_ms;
                    c->prev_ve_ms = in->ve_ms;
                    float wc_dt   = 6.2831853f * POS_CTRL_VEL_D_LPF_HZ * dt_pos;
                    float alpha_d = (wc_dt > 0.0f) ? (wc_dt / (1.0f + wc_dt)) : 0.0f;
                    c->vel_d_n   += alpha_d * (dvn - c->vel_d_n);
                    c->vel_d_e   += alpha_d * (dve - c->vel_d_e);
                }
                float d_gain = in->high_vib ? (POS_CTRL_VEL_D * 0.5f) : POS_CTRL_VEL_D;
                float ax_d   = d_gain * c->vel_d_n;
                float ay_d   = d_gain * c->vel_d_e;
                clamp_vec2(&ax_d, &ay_d, POS_CTRL_VEL_D_MAX_MS2);

                float ax_p   = POS_CTRL_VEL_P * ev_n;
                float ay_p   = POS_CTRL_VEL_P * ev_e;
                float ax_pre = ax_p + c->vel_i_n + ax_d;
                float ay_pre = ay_p + c->vel_i_e + ay_d;

                float max_rad = POS_CTRL_MAX_TILT_DEG * POSC_DEG2RAD_F;
                float a_max   = ALT_GRAVITY_MS2 * (fast_sinf(max_rad) / fast_cosf(max_rad));
                float ax_cl   = ax_pre;
                float ay_cl   = ay_pre;
                clamp_vec2(&ax_cl, &ay_cl, a_max);

                bool  sat_acc = ((ax_pre * ax_pre + ay_pre * ay_pre) >= (a_max * a_max));
                bool  pushing = ((ax_pre * ev_n + ay_pre * ev_e) > 0.0f);
                bool  in_zone = (fabsf(err_n) < POS_CTRL_I_POS_GATE_M) &&
                                (fabsf(err_e) < POS_CTRL_I_POS_GATE_M) &&
                                (fabsf(ev_n)  < POS_CTRL_I_VEL_GATE_MS) &&
                                (fabsf(ev_e)  < POS_CTRL_I_VEL_GATE_MS);

                float bc_n = ax_cl - ax_pre;
                float bc_e = ay_cl - ay_pre;
                if ((bc_n * c->vel_i_n) > 0.0f) { bc_n = 0.0f; }
                if ((bc_e * c->vel_i_e) > 0.0f) { bc_e = 0.0f; }

                if (in_zone && !(sat_acc && pushing)) {
                    float i_gain = in->high_vib
                                   ? (POS_CTRL_VEL_I * POS_CTRL_VEL_I_VIB_SCALE)
                                   : POS_CTRL_VEL_I;
                    c->vel_i_n += i_gain * ev_n * dt_pos;
                    c->vel_i_e += i_gain * ev_e * dt_pos;
                }
                c->vel_i_n += POS_CTRL_VEL_I_KT * bc_n * dt_pos;
                c->vel_i_e += POS_CTRL_VEL_I_KT * bc_e * dt_pos;
                clamp_vec2(&c->vel_i_n, &c->vel_i_e, POS_CTRL_ACC_I_MAX_MS2);

                float ax_cmd = ax_p + c->vel_i_n + ax_d;
                float ay_cmd = ay_p + c->vel_i_e + ay_d;
                pos_ctrl_ne_to_body_deg(ax_cmd, ay_cmd,
                                        in->heading_deg, POS_CTRL_MAX_TILT_DEG,
                                        &c->target_roll_deg, &c->target_pitch_deg);
            }
        }
    }

    float max_step = POS_CTRL_TILT_SLEW_DEG_S * dt;
    c->roll_deg    = slew_toward(c->roll_deg,  c->target_roll_deg,  max_step);
    c->pitch_deg   = slew_toward(c->pitch_deg, c->target_pitch_deg, max_step);

    out.roll_deg  = c->roll_deg;
    out.pitch_deg = c->pitch_deg;
    out.state     = c->state;
    return out;
}
