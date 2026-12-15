#include "services/mixer.h"
#include "config/config.h"

uint8_t mixer_quad_x_ex(float thr, float roll, float pitch, float yaw,
                        int armed, uint16_t out_dshot[4])
{
    if (out_dshot == 0) {
        return MIXER_CLIP_NONE;
    }
    if (!armed) {
        out_dshot[0] = DSHOT_CMD_DISARM;
        out_dshot[1] = DSHOT_CMD_DISARM;
        out_dshot[2] = DSHOT_CMD_DISARM;
        out_dshot[3] = DSHOT_CMD_DISARM;
        return MIXER_CLIP_NONE;
    }

    float base_thr = thr;
    if (base_thr < 0.0f) {
        base_thr = 0.0f;
    } else if (base_thr > THR_MAX_NORM) {
        base_thr = THR_MAX_NORM;
    }

    float m[4];
    m[0] = base_thr - pitch - roll + yaw;
    m[1] = base_thr - pitch + roll - yaw;
    m[2] = base_thr + pitch + roll + yaw;
    m[3] = base_thr + pitch - roll - yaw;

    uint8_t clip_flags = MIXER_CLIP_NONE;

    float max_m = m[0];
    for (uint8_t i = 1U; i < 4U; i++) {
        if (m[i] > max_m) {
            max_m = m[i];
        }
    }
    if (max_m > 1.0f) {
        float excess = max_m - 1.0f;
        clip_flags |= MIXER_CLIP_HIGH;
        for (uint8_t i = 0U; i < 4U; i++) {
            m[i] -= excess;
        }
    }

    for (uint8_t i = 0U; i < 4U; i++) {
        if (m[i] < MOTOR_IDLE_NORM) {
            m[i] = MOTOR_IDLE_NORM;
            clip_flags |= MIXER_CLIP_LOW;
        }
        if (m[i] > 1.0f) {
            m[i] = 1.0f;
            clip_flags |= MIXER_CLIP_HIGH;
        }
        out_dshot[i] = (uint16_t)(DSHOT_THROTTLE_MIN + (uint16_t)((m[i] * (float)DSHOT_THROTTLE_SPAN) + 0.5f));
    }
    return clip_flags;
}

void mixer_quad_x(float thr, float roll, float pitch, float yaw,
                  int armed, uint16_t out_dshot[4])
{
    (void)mixer_quad_x_ex(thr, roll, pitch, yaw, armed, out_dshot);
}
