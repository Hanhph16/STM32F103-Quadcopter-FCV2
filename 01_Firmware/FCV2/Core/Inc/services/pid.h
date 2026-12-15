#ifndef SERVICES_PID_H_
#define SERVICES_PID_H_

#include <stdbool.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float i_lim;
    float out_lim;
    float i_term;
    float prev_meas;
    int   has_prev;
    float d_lpf_hz;
    float d_filt;
} pid_t_;

void  pid_reset(pid_t_ *p);
void  pid_clear_i(pid_t_ *p);
float pid_step(pid_t_ *p, float setpoint, float meas, float dt);
float pid_step_ex(pid_t_ *p, float setpoint, float meas, float dt,
                  float i_gain, bool i_freeze);

#endif
