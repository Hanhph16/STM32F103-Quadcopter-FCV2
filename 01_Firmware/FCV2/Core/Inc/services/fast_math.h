#ifndef SERVICES_FAST_MATH_H_
#define SERVICES_FAST_MATH_H_

void  fast_sincosf(float rad, float *out_s, float *out_c);
float fast_sinf(float rad);
float fast_cosf(float rad);
float fast_atan2f(float y, float x);

#endif
