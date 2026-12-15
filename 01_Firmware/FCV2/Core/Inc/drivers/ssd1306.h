#ifndef DRIVERS_SSD1306_H_
#define DRIVERS_SSD1306_H_

#include <stdbool.h>
#include <stdint.h>

bool ssd1306_init(void);
void ssd1306_clear(void);
void ssd1306_text(uint8_t x, uint8_t line, const char *s);
bool ssd1306_flush_step(void);
void ssd1306_display_off(void);
void ssd1306_display_on(void);
bool ssd1306_is_off(void);

#endif
