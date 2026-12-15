#include "app/ui_display.h"
#include "config/config.h"
#include "drivers/ssd1306.h"
#include "platform/diag.h"
#include "services/attitude.h"
#if FEATURE_COMPASS
#include "drivers/compass.h"
#endif

#if !defined(HOST_TEST)
#include "platform/time.h"
#else
extern uint32_t millis(void);
#endif

static bool     s_oled_ok      = false;
static bool     s_active       = false;
static bool     s_ready_shown  = false;
static uint32_t s_ready_ms     = 0U;
static uint32_t s_last_draw_ms = 0U;
static bool     s_flushing     = false;

void ui_display_init(bool oled_ok)
{
    s_oled_ok      = oled_ok;
    s_active       = oled_ok;
    s_ready_shown  = false;
    s_ready_ms     = 0U;
    s_last_draw_ms = 0U;
    s_flushing     = false;
}

static void fmt_angle_line(char *buf, uint16_t cap, const char *label, float deg)
{
    fmt_buf_t f;
    fmt_init(&f, buf, cap);
    fmt_str(&f, label);
    int32_t scaled = (deg >= 0.0f) ? (int32_t)(deg * 100.0f + 0.5f)
                                   : (int32_t)(deg * 100.0f - 0.5f);
    if (scaled >= 0) {
        fmt_char(&f, '+');
        fmt_fixed100(&f, (deg < 0.0f) ? 0.0f : deg);
    } else {
        fmt_fixed100(&f, deg);
    }
    fmt_str(&f, " DEG");
}

static void fmt_gps_line(char *buf, uint16_t cap, bool gps_alive, uint8_t gps_fix, uint8_t gps_sats, bool gps_5hz)
{
    fmt_buf_t f;
    fmt_init(&f, buf, cap);
    if (!gps_alive) {
        fmt_str(&f, "GPS: CHO TIN HIEU");
        return;
    }
    uint8_t s = (gps_sats > 99U) ? 99U : gps_sats;
    fmt_str(&f, "GPS SAT ");
    fmt_char(&f, (char)('0' + (s / 10U)));
    fmt_char(&f, (char)('0' + (s % 10U)));
    fmt_str(&f, (gps_fix >= 1U) ? " 3D FIX" : " NO FIX");
    fmt_str(&f, gps_5hz ? " 5HZ" : " 1HZ");
}

#if FEATURE_COMPASS
static void draw_fmt_u32(uint8_t line, const char *prefix, uint32_t val, const char *suffix)
{
    char buf[24];
    fmt_buf_t f;
    fmt_init(&f, buf, (uint16_t)sizeof(buf));
    fmt_str(&f, prefix);
    fmt_u32(&f, val);
    if (suffix != 0) {
        fmt_str(&f, suffix);
    }
    ssd1306_text(0U, line, buf);
}

static void fmt_mag_line(char *buf, uint16_t cap, const att_t *att)
{
    fmt_buf_t f;
    fmt_init(&f, buf, cap);
    if (g_mag.ok == 0U) {
        fmt_str(&f, "MAG  : KHONG CO");
        return;
    }
    if (g_mag.sample_ms == 0U) {
        fmt_str(&f, "MAG  : CHO DU LIEU");
        return;
    }
    uint16_t deg = 0U;
    if ((att != 0) && att->heading_valid) {
        int32_t d = (int32_t)(att->heading_deg + 0.5f);
        while (d < 0) { d += 360; }
        while (d >= 360) { d -= 360; }
        deg = (uint16_t)d;
    } else {
        float bx_fwd = 0.0f, by_left = 0.0f, bz_up = 0.0f;
        float r_deg = (att != 0) ? att->roll_deg  : 0.0f;
        float p_deg = (att != 0) ? att->pitch_deg : 0.0f;
        compass_to_body_cal(g_mag.mx, g_mag.my, g_mag.mz, &g_mag_cal, &bx_fwd, &by_left, &bz_up);
        deg = (uint16_t)(compass_tilt_heading_cdeg(bx_fwd, by_left, bz_up, r_deg, p_deg,
                                                   COMPASS_DECLINATION_DEG) / 100U);
    }
    fmt_str(&f, "MAG  : ");
    fmt_u32(&f, deg);
    fmt_str(&f, " DEG");
}

static uint32_t clamp_span_999(int16_t mn, int16_t mx)
{
    int32_t sp = (int32_t)mx - (int32_t)mn;
    if (sp < 0) { return 0U; }
    if (sp > 999) { return 999U; }
    return (uint32_t)sp;
}

static int32_t round_cal_i32(float v)
{
    return (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
}
#endif

static void render_screen(fc_state_t state, bool mpu_ok, bool baro_ok, bool ppm_ok, const att_t *att,
                          bool gps_alive, uint8_t gps_fix, uint8_t gps_sats, bool gps_5hz)
{
    char buf[24];
    fmt_buf_t f;
    ssd1306_clear();

    if (state == FC_STATE_BOOT) {
        ssd1306_text(0U, 0U, "FC F103 KHOI DONG");
        ssd1306_text(0U, 2U, FW_VERSION_STR);
        ssd1306_text(0U, 4U, "DANG KIEM TRA...");
    } else if (state == FC_STATE_SENSOR_CHECK) {
        ssd1306_text(0U, 0U, "KIEM TRA CAM BIEN");
        ssd1306_text(0U, 2U, mpu_ok  ? "MPU  0X68: OK"  : "MPU  0X68: LOI!");
        ssd1306_text(0U, 3U, baro_ok ? "MS   0X77: OK"  : "MS   0X77: LOI");
        ssd1306_text(0U, 4U, ppm_ok  ? "PPM  IN  : CO"  : "PPM  IN  : KHONG");
        if (!mpu_ok) {
            ssd1306_text(0U, 6U, "LOI MPU - KHOA ARM");
        } else {
            ssd1306_text(0U, 5U, gps_alive ? "GPS  A10 : OK" : "GPS  A10 : CHO");
#if FEATURE_COMPASS
            ssd1306_text(0U, 6U, (g_mag.ok != 0U) ? "MAG  0X2C: OK" : "MAG  0X2C: KHONG");
#endif
        }
    } else if (state == FC_STATE_GYRO_CALIB) {
        uint16_t pct = attitude_calibrate_progress_pct();
        ssd1306_text(0U, 0U, "GIU YEN KHUNG");
        draw_fmt_u32(2U, "TIEN DO: ", pct, "%");
        if (pct >= 100U) {
            int32_t bias[3];
            attitude_get_gyro_bias(bias);
            fmt_init(&f, buf, (uint16_t)sizeof(buf));
            fmt_str(&f, "OFF:");
            fmt_i32(&f, bias[0]);
            fmt_char(&f, ',');
            fmt_i32(&f, bias[1]);
            fmt_char(&f, ',');
            fmt_i32(&f, bias[2]);
            ssd1306_text(0U, 4U, buf);
        }
    } else {
#if FEATURE_COMPASS
        if (g_mag_cal.state == (uint8_t)COMPASS_CAL_RUNNING) {
            uint32_t now_cal = millis();
            uint32_t elapsed = now_cal - g_mag_cal.start_ms;
            uint32_t rem_s   = (elapsed < COMPASS_CAL_DUR_MS)
                                   ? ((COMPASS_CAL_DUR_MS - elapsed + 999U) / 1000U)
                                   : 0U;
            ssd1306_text(0U, 0U, "CALIB LA BAN 3D");
            ssd1306_text(0U, 1U, "XOAY DEU 360+NGHIENG");
            draw_fmt_u32(3U, "CON LAI: ", rem_s, " S");

            fmt_init(&f, buf, (uint16_t)sizeof(buf));
            fmt_str(&f, "X:");
            fmt_u32(&f, clamp_span_999(g_mag_cal.min_x, g_mag_cal.max_x));
            fmt_str(&f, " Y:");
            fmt_u32(&f, clamp_span_999(g_mag_cal.min_y, g_mag_cal.max_y));
            fmt_str(&f, " Z:");
            fmt_u32(&f, clamp_span_999(g_mag_cal.min_z, g_mag_cal.max_z));
            ssd1306_text(0U, 4U, buf);
            ssd1306_text(0U, 6U, "SWA ON DE HUY");
            return;
        }
        if (g_mag_cal.state == (uint8_t)COMPASS_CAL_DONE_OK) {
            ssd1306_text(0U, 0U, "CALIB LA BAN: OK!");
            ssd1306_text(0U, 2U, "DA LUU VAO FLASH");
            fmt_init(&f, buf, (uint16_t)sizeof(buf));
            fmt_str(&f, "X:");
            fmt_i32(&f, round_cal_i32(g_mag_cal.off_x));
            fmt_str(&f, " Y:");
            fmt_i32(&f, round_cal_i32(g_mag_cal.off_y));
            ssd1306_text(0U, 4U, buf);
            fmt_init(&f, buf, (uint16_t)sizeof(buf));
            fmt_str(&f, "Z:");
            fmt_i32(&f, round_cal_i32(g_mag_cal.off_z));
            ssd1306_text(0U, 5U, buf);
            return;
        }
        if (g_mag_cal.state == (uint8_t)COMPASS_CAL_DONE_ERR) {
            ssd1306_text(0U, 0U, "CALIB LA BAN: LOI");
            ssd1306_text(0U, 2U, "XOAY CHUA DU 3 TRUC");
            ssd1306_text(0U, 4U, "GIU LAI OFFSET CU");
            return;
        }
#endif
        float pitch_deg = (att != 0) ? att->pitch_deg : 0.0f;
        float roll_deg  = (att != 0) ? att->roll_deg  : 0.0f;
        ssd1306_text(0U, 0U, "    SAN SANG    ");
        fmt_angle_line(buf, (uint16_t)sizeof(buf), "PITCH: ", pitch_deg);
        ssd1306_text(0U, 2U, buf);
        fmt_angle_line(buf, (uint16_t)sizeof(buf), "ROLL : ", roll_deg);
        ssd1306_text(0U, 3U, buf);
#if FEATURE_COMPASS
        fmt_mag_line(buf, (uint16_t)sizeof(buf), att);
        ssd1306_text(0U, 4U, buf);
#endif
        fmt_gps_line(buf, (uint16_t)sizeof(buf), gps_alive, gps_fix, gps_sats, gps_5hz);
        ssd1306_text(0U, 6U, buf);
    }
}

void ui_display_task(fc_state_t state, bool mpu_ok, bool baro_ok, bool ppm_ok, const att_t *att,
                     bool gps_alive, uint8_t gps_fix, uint8_t gps_sats, bool gps_5hz)
{
    if (!s_oled_ok) {
        return;
    }

    if (state >= FC_STATE_ARMED) {
        if (s_active || !ssd1306_is_off()) {
            ssd1306_display_off();
        }
        s_active   = false;
        s_flushing = false;
        return;
    }

    uint32_t now        = millis();
    bool     force_draw = false;

    if (!s_active) {
        if ((state == FC_STATE_DISARMED) && (OLED_DISARMED_KEEP_ON != 0)) {
            ssd1306_display_on();
            s_active      = !ssd1306_is_off();
            s_ready_shown = false;
            s_flushing    = false;
            force_draw    = s_active;
        }
        if (!s_active) {
            return;
        }
    }

    if ((state == FC_STATE_DISARMED) && (!s_ready_shown || force_draw)) {
        s_ready_shown  = true;
        s_ready_ms     = now;
        s_last_draw_ms = now;
        render_screen(state, mpu_ok, baro_ok, ppm_ok, att,
                      gps_alive, gps_fix, gps_sats, gps_5hz);
        s_flushing = true;
    }

#if !OLED_DISARMED_KEEP_ON
    if (s_ready_shown && ((now - s_ready_ms) >= OLED_READY_HOLD_MS)) {
        ssd1306_display_off();
        s_active   = false;
        s_flushing = false;
        return;
    }
#endif

    uint32_t refresh_ms = ((state == FC_STATE_DISARMED) && (OLED_DISARMED_KEEP_ON != 0))
                              ? OLED_DISARMED_REFRESH_MS
                              : 200U;
    if (!s_flushing && ((now - s_last_draw_ms) >= refresh_ms)) {
        s_last_draw_ms = now;
        render_screen(state, mpu_ok, baro_ok, ppm_ok, att,
                      gps_alive, gps_fix, gps_sats, gps_5hz);
        s_flushing = true;
    }

    if (s_flushing) {
        if (ssd1306_flush_step()) {
            s_flushing = false;
        }
    }
}

bool ui_display_is_active(void)
{
    return s_active;
}
