#include "services/fast_math.h"
#include <stdint.h>

#define FM_PI          3.14159265f
#define FM_HALF_PI     1.57079633f
#define FM_TWO_PI_HI   6.28318548f
#define FM_TWO_PI_LO   (-1.74845553e-7f)
#define FM_INV_TWO_PI  0.15915494f

void fast_sincosf(float rad, float *out_s, float *out_c)
{
    int32_t k = (int32_t)((rad * FM_INV_TWO_PI) + ((rad >= 0.0f) ? 0.5f : -0.5f));
    float x = (rad - ((float)k * FM_TWO_PI_HI)) - ((float)k * FM_TWO_PI_LO);
    float cs = 1.0f;
    if (x > FM_HALF_PI) {
        x  = FM_PI - x;
        cs = -1.0f;
    } else if (x < -FM_HALF_PI) {
        x  = -FM_PI - x;
        cs = -1.0f;
    }

    float x2 = x * x;
    if (out_s != 0) {
        *out_s = x * (1.0f + x2 * (-1.66666667e-1f +
                       x2 * (8.33333333e-3f +
                       x2 * (-1.98412698e-4f +
                       x2 * 2.75573192e-6f))));
    }
    if (out_c != 0) {
        float c = 1.0f + x2 * (-0.5f +
                    x2 * (4.16666667e-2f +
                    x2 * (-1.38888889e-3f +
                    x2 * (2.48015873e-5f +
                    x2 * (-2.75573192e-7f)))));
        *out_c = cs * c;
    }
}

float fast_sinf(float rad)
{
    float s = 0.0f;
    fast_sincosf(rad, &s, 0);
    return s;
}

float fast_cosf(float rad)
{
    float c = 1.0f;
    fast_sincosf(rad, 0, &c);
    return c;
}

float fast_atan2f(float y, float x)
{
    if ((x == 0.0f) && (y == 0.0f)) {
        return 0.0f;
    }
    float ax = (x < 0.0f) ? -x : x;
    float ay = (y < 0.0f) ? -y : y;
    float mx = (ax > ay) ? ax : ay;
    float mn = (ax > ay) ? ay : ax;
    float a  = mn / mx;
    float s  = a * a;
    float r  = a * (0.9998660f +
               s * (-0.3302995f +
               s * (0.1801410f +
               s * (-0.0851330f +
               s * 0.0208351f))));
    if (ay > ax) { r = FM_HALF_PI - r; }
    if (x < 0.0f) { r = FM_PI - r; }
    if (y < 0.0f) { r = -r; }
    return r;
}
