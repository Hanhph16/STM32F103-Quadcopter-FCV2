#ifndef SERVICES_MIXER_H_
#define SERVICES_MIXER_H_

#include <stdint.h>

#define MIXER_CLIP_NONE 0x00U
#define MIXER_CLIP_HIGH 0x01U
#define MIXER_CLIP_LOW  0x02U

uint8_t mixer_quad_x_ex(float thr, float roll, float pitch, float yaw,
                        int armed, uint16_t out_dshot[4]);
void    mixer_quad_x(float thr, float roll, float pitch, float yaw,
                     int armed, uint16_t out_dshot[4]);

#endif
