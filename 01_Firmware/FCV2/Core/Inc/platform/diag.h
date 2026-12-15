#ifndef PLATFORM_DIAG_H_
#define PLATFORM_DIAG_H_

#include <stdint.h>

typedef struct {
    uint32_t loop_us;
    uint32_t loop_max_us;
    uint32_t i2c_err;
    uint32_t i2c_recover_cnt;
    uint32_t rc_frames;
    uint32_t rc_lost_cnt;
    uint32_t imu_overrun;
    uint32_t oled_txns;
    uint32_t stack_free;
    uint32_t build_flags;
    uint32_t uart_sent;
    uint32_t uart_drop;
} diag_t;

typedef struct {
    char    *buf;
    uint16_t cap;
    uint16_t len;
} fmt_buf_t;

extern diag_t g_diag;

void diag_init(void);
void diag_record_loop_us(uint32_t us);
void diag_reset_max(void);

void fmt_init(fmt_buf_t *f, char *buf, uint16_t cap);
void fmt_char(fmt_buf_t *f, char c);
void fmt_str(fmt_buf_t *f, const char *s);
void fmt_u32(fmt_buf_t *f, uint32_t v);
void fmt_i32(fmt_buf_t *f, int32_t v);
void fmt_hex2(fmt_buf_t *f, uint8_t v);
void fmt_fixed100(fmt_buf_t *f, float val);

#endif
