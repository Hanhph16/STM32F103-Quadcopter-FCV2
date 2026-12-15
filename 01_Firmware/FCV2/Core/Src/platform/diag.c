#include "platform/diag.h"
#include "config/config.h"

diag_t g_diag;

void diag_init(void)
{
    g_diag.loop_us         = 0U;
    g_diag.loop_max_us     = 0U;
    g_diag.i2c_err         = 0U;
    g_diag.i2c_recover_cnt = 0U;
    g_diag.rc_frames       = 0U;
    g_diag.rc_lost_cnt     = 0U;
    g_diag.imu_overrun     = 0U;
    g_diag.oled_txns       = 0U;
    g_diag.stack_free      = 0U;
    g_diag.build_flags     = (uint32_t)(
        ((FEATURE_BARO & 1U)         << 1) |
        ((FEATURE_COMPASS & 1U)      << 2) |
        ((FEATURE_ALT_HOLD & 1U)     << 3) |
        ((OLED_SETUP_ONLY & 1U)      << 4) |
        ((FC_DEBUG_FREEZE_IWDG & 1U) << 5)
    );
    g_diag.uart_sent       = 0U;
    g_diag.uart_drop       = 0U;
}

void diag_record_loop_us(uint32_t us)
{
    g_diag.loop_us = us;
    if (us > g_diag.loop_max_us) {
        g_diag.loop_max_us = us;
    }
}

void diag_reset_max(void)
{
    g_diag.loop_max_us = 0U;
}

void fmt_init(fmt_buf_t *f, char *buf, uint16_t cap)
{
    f->buf = buf;
    f->cap = cap;
    f->len = 0U;
    if ((buf != 0) && (cap > 0U)) {
        buf[0] = '\0';
    }
}

void fmt_char(fmt_buf_t *f, char c)
{
    if ((f->buf != 0) && ((uint16_t)(f->len + 1U) < f->cap)) {
        f->buf[f->len++] = c;
        f->buf[f->len]   = '\0';
    }
}

void fmt_str(fmt_buf_t *f, const char *s)
{
    if (s == 0) {
        return;
    }
    while (*s != '\0') {
        fmt_char(f, *s++);
    }
}

void fmt_u32(fmt_buf_t *f, uint32_t v)
{
    char tmp[10];
    uint8_t n = 0U;
    if (v == 0U) {
        fmt_char(f, '0');
        return;
    }
    while (v > 0U) {
        tmp[n++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (n > 0U) {
        fmt_char(f, tmp[--n]);
    }
}

void fmt_i32(fmt_buf_t *f, int32_t v)
{
    uint32_t uv;
    if (v < 0) {
        fmt_char(f, '-');
        uv = (uint32_t)(-(v + 1)) + 1U;
    } else {
        uv = (uint32_t)v;
    }
    fmt_u32(f, uv);
}

void fmt_hex2(fmt_buf_t *f, uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    fmt_char(f, hex[(v >> 4U) & 0x0FU]);
    fmt_char(f, hex[v & 0x0FU]);
}

void fmt_fixed100(fmt_buf_t *f, float val)
{
    int32_t scaled;
    uint32_t abs_s;
    if (val >= 0.0f) {
        scaled = (int32_t)(val * 100.0f + 0.5f);
    } else {
        scaled = (int32_t)(val * 100.0f - 0.5f);
    }
    if (scaled < 0) {
        fmt_char(f, '-');
        abs_s = (uint32_t)(-(scaled + 1)) + 1U;
    } else {
        abs_s = (uint32_t)scaled;
    }
    fmt_u32(f, abs_s / 100U);
    fmt_char(f, '.');
    uint32_t frac = abs_s % 100U;
    fmt_char(f, (char)('0' + (frac / 10U)));
    fmt_char(f, (char)('0' + (frac % 10U)));
}
