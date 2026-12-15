#ifndef SERVICES_RC_INPUT_H_
#define SERVICES_RC_INPUT_H_

#include <stdbool.h>
#include <stdint.h>
#include "drivers/ppm_in.h"

typedef enum {
    RC_MODE_ANGLE = 0
} rc_flight_mode_t;

typedef struct {
    float            roll;
    float            pitch;
    float            yaw;
    float            thr;
    uint16_t         aux[4];
    uint8_t          ch_count;
    uint32_t         frame_cnt;
    rc_flight_mode_t mode;
    bool             valid;
} rc_cmd_t;

typedef struct {
    bool     raw_on;
    bool     stable_on;
    bool     has_ch5;
    bool     rc_valid;
    bool     off_kill;
    uint16_t ch5_us;
    uint8_t  off_frame_cnt;
    uint32_t on_since_ms;
    uint32_t last_frame_cnt;
    bool     has_last_frame;
} rc_arm_sw_t;

typedef struct {
    uint8_t  ch;
    uint16_t on_us;
    uint16_t off_us;
    uint8_t  debounce_frames;
    bool     active_high;
} rc_sw2_cfg_t;

typedef struct {
    bool     raw_on;
    bool     stable_on;
    bool     seen_off;
    bool     has_ch;
    uint16_t ch_us;
    uint8_t  cnt;
    uint8_t  off_streak;
    uint32_t last_frame_cnt;
    bool     has_last_frame;
} rc_sw2_t;

bool rc_input_from_ppm(const ppm_frame_t *f, uint32_t now_ms, rc_cmd_t *out);
bool rc_input_get(rc_cmd_t *out);
void rc_arm_sw_init(rc_arm_sw_t *sw);
void rc_arm_sw_update(rc_arm_sw_t *sw, const rc_cmd_t *rc, bool rc_alive, uint32_t now_ms);
void rc_sw2_init(rc_sw2_t *sw);
void rc_sw2_update(rc_sw2_t *sw, const rc_sw2_cfg_t *cfg, const rc_cmd_t *rc, bool rc_alive);

#endif
