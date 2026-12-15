#ifndef APP_UI_DISPLAY_H_
#define APP_UI_DISPLAY_H_

#include <stdbool.h>
#include <stdint.h>
#include "app/flight_ctrl.h"
#include "services/attitude.h"

void ui_display_init(bool oled_ok);
void ui_display_task(fc_state_t state, bool mpu_ok, bool baro_ok, bool ppm_ok, const att_t *att,
                     bool gps_alive, uint8_t gps_fix, uint8_t gps_sats, bool gps_5hz);
bool ui_display_is_active(void);

#endif
