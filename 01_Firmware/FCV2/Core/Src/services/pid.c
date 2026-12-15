#include "services/pid.h"
#include "config/config.h"

static float clampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

void pid_reset(pid_t_ *p)
{
    if (p == 0) {
        return;
    }
    p->i_term    = 0.0f;
    p->prev_meas = 0.0f;
    p->has_prev  = 0;
    p->d_filt    = 0.0f;
}

void pid_clear_i(pid_t_ *p)
{
    if (p == 0) {
        return;
    }
    p->i_term = 0.0f;
}

float pid_step_ex(pid_t_ *p, float setpoint, float meas, float dt,
                  float i_gain, bool i_freeze)
{
    if ((p == 0) || (dt <= 0.0f)) {
        return 0.0f;
    }

    float scale = dt * (float)CTRL_HZ;
    float err   = setpoint - meas;

    float p_term = p->kp * err;

    if (!i_freeze && (i_gain > 0.0f)) {
        p->i_term += p->ki * err * scale * i_gain;
    }
    if (p->i_lim > 0.0f) {
        p->i_term = clampf(p->i_term, -p->i_lim, p->i_lim);
    } else {
        p->i_term = 0.0f;
    }

    float d_term = 0.0f;
    if (p->has_prev) {
        float d_raw = -p->kd * ((meas - p->prev_meas) / scale);
        if (p->d_lpf_hz > 0.0f) {
            float wc_dt = 6.2831853f * p->d_lpf_hz * dt;
            float alpha = wc_dt / (1.0f + wc_dt);
            p->d_filt += alpha * (d_raw - p->d_filt);
            d_term = p->d_filt;
        } else {
            d_term = d_raw;
        }
    } else {
        p->has_prev = 1;
    }
    p->prev_meas = meas;

    float out = p_term + p->i_term + d_term;
    if (p->out_lim > 0.0f) {
        out = clampf(out, -p->out_lim, p->out_lim);
    }
    return out;
}

float pid_step(pid_t_ *p, float setpoint, float meas, float dt)
{
    return pid_step_ex(p, setpoint, meas, dt, 1.0f, false);
}
