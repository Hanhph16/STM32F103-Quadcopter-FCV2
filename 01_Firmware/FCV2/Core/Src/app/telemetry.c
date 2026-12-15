#include "app/telemetry.h"
#include "config/config.h"
#include "platform/diag.h"

#if !defined(HOST_TEST)
#include "platform/time.h"
#include "platform/uart_link.h"
#include "platform/i2c_bus.h"
#include "drivers/ms5611.h"
#else
extern uint32_t millis(void);
extern int host_telem_send(const char *s, uint16_t len);
#endif

#define TLM_INTERVAL_MS     20U
#define TLM_ALT_INTERVAL_MS (1000U / ALT_TELEM_HZ)
#define TLM_MAG_INTERVAL_MS (1000U / MAG_TELEM_HZ)
#define TLM_POS_INTERVAL_MS (1000U / POS_TELEM_HZ)

static uint32_t s_seq_fc         = 0U;
static uint32_t s_last_tx_ms     = 0U;
static uint32_t s_seq_alt        = 0U;
static uint32_t s_last_alt_tx_ms = 0U;
static uint32_t s_seq_gps        = 0U;
static uint32_t s_last_gps_tx_ms = 0U;
static bool     s_gps_has_tx     = false;
static uint32_t s_seq_mag        = 0U;
static uint32_t s_last_mag_tx_ms = 0U;
static uint32_t s_seq_pos        = 0U;
static uint32_t s_last_pos_tx_ms = 0U;

static void append_xor_eol(fmt_buf_t *f, const char *buf)
{
    uint8_t xor_val = tlm_xor_checksum(buf, 1U, f->len);
    fmt_char(f, '*');
    static const char hex[] = "0123456789ABCDEF";
    fmt_char(f, hex[(xor_val >> 4U) & 0x0FU]);
    fmt_char(f, hex[xor_val & 0x0FU]);
    fmt_char(f, '\n');
}

static void put_u32_c(fmt_buf_t *f, uint32_t v)
{
    fmt_u32(f, v);
    fmt_char(f, ',');
}

static void put_i32_c(fmt_buf_t *f, int32_t v)
{
    fmt_i32(f, v);
    fmt_char(f, ',');
}

static void put_i32_arr_c(fmt_buf_t *f, const int32_t *a, uint8_t n)
{
    for (uint8_t i = 0U; i < n; i++) {
        put_i32_c(f, a[i]);
    }
}

static void put_u32_arr_c(fmt_buf_t *f, const uint32_t *a, uint8_t n)
{
    for (uint8_t i = 0U; i < n; i++) {
        put_u32_c(f, a[i]);
    }
}

static void fmt_begin(fmt_buf_t *f, char *buf, uint16_t cap, const char *hdr,
                      uint32_t seq, uint32_t t_ms, uint32_t state)
{
    uint32_t hdr_vals[3];
    hdr_vals[0] = seq;
    hdr_vals[1] = t_ms;
    hdr_vals[2] = state;
    fmt_init(f, buf, cap);
    fmt_str(f, hdr);
    put_u32_arr_c(f, hdr_vals, 3U);
}

static uint16_t fmt_end_u32(fmt_buf_t *f, const char *buf, uint32_t last_u)
{
    fmt_u32(f, last_u);
    append_xor_eol(f, buf);
    return f->len;
}

uint8_t tlm_xor_checksum(const char *buf, uint16_t start, uint16_t end)
{
    uint8_t xor_val = 0U;
    for (uint16_t i = start; i < end; i++) {
        xor_val ^= (uint8_t)buf[i];
    }
    return xor_val;
}

uint16_t tlm_format_fc(char *buf, uint16_t cap,
                        uint32_t seq, uint32_t t_ms, uint32_t state,
                        int32_t roll_cdeg, int32_t pitch_cdeg,
                        int16_t gx, int16_t gy, int16_t gz,
                        int16_t ax, int16_t ay, int16_t az,
                        int32_t press_pa, int32_t temp_cdeg,
                        uint16_t c1, uint16_t c2, uint16_t c3, uint16_t c4,
                        uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4,
                        uint32_t loop_us, uint32_t i2c_err,
                        uint16_t c5, uint8_t arm_sw, uint8_t arm_block_reason,
                        int32_t pid_i_roll, int32_t pid_i_pitch,
                        int32_t pid_out_roll, int32_t pid_out_pitch,
                        uint32_t uart_sent, uint32_t uart_drop)
{
    fmt_buf_t f;
    int32_t   i_vals[10];
    uint32_t  u_vals[13];
    int32_t   pid_vals[4];
    fmt_begin(&f, buf, cap, "$FC,", seq, t_ms, state);
    i_vals[0] = roll_cdeg;      i_vals[1] = pitch_cdeg;
    i_vals[2] = (int32_t)gx;    i_vals[3] = (int32_t)gy;    i_vals[4] = (int32_t)gz;
    i_vals[5] = (int32_t)ax;    i_vals[6] = (int32_t)ay;    i_vals[7] = (int32_t)az;
    i_vals[8] = press_pa;       i_vals[9] = temp_cdeg;
    u_vals[0] = c1;             u_vals[1] = c2;             u_vals[2] = c3;             u_vals[3] = c4;
    u_vals[4] = m1;             u_vals[5] = m2;             u_vals[6] = m3;             u_vals[7] = m4;
    u_vals[8] = loop_us;        u_vals[9] = i2c_err;        u_vals[10] = c5;
    u_vals[11] = arm_sw;        u_vals[12] = arm_block_reason;
    pid_vals[0] = pid_i_roll;   pid_vals[1] = pid_i_pitch;
    pid_vals[2] = pid_out_roll; pid_vals[3] = pid_out_pitch;
    put_i32_arr_c(&f, i_vals, 10U);
    put_u32_arr_c(&f, u_vals, 13U);
    put_i32_arr_c(&f, pid_vals, 4U);
    put_u32_c(&f, uart_sent);
    return fmt_end_u32(&f, buf, uart_drop);
}

uint16_t tlm_format_alt(char *buf, uint16_t cap,
                        uint32_t seq, uint32_t t_ms, uint32_t state,
                        int32_t alt_cm, int32_t vz_cms, int32_t baro_alt_cm,
                        int32_t aup_mg, int32_t bias_mg,
                        uint16_t baro_age_ms, uint16_t outliers,
                        uint16_t c6, uint16_t c7, uint16_t c8,
                        uint8_t flags, uint8_t alt_mode,
                        int32_t h_sp_cm, int32_t vz_sp_cms,
                        uint16_t thr_hover_us, uint16_t thr_alt_us)
{
    fmt_buf_t f;
    int32_t   i1[5];
    uint32_t  u1[7];
    int32_t   i2[2];
    fmt_begin(&f, buf, cap, "$ALT,", seq, t_ms, state);
    i1[0] = alt_cm; i1[1] = vz_cms; i1[2] = baro_alt_cm; i1[3] = aup_mg; i1[4] = bias_mg;
    u1[0] = baro_age_ms; u1[1] = outliers; u1[2] = c6; u1[3] = c7; u1[4] = c8; u1[5] = flags; u1[6] = alt_mode;
    i2[0] = h_sp_cm; i2[1] = vz_sp_cms;
    put_i32_arr_c(&f, i1, 5U);
    put_u32_arr_c(&f, u1, 7U);
    put_i32_arr_c(&f, i2, 2U);
    put_u32_c(&f, thr_hover_us);
    return fmt_end_u32(&f, buf, thr_alt_us);
}

uint16_t tlm_format_gps(char *buf, uint16_t cap,
                        uint32_t seq, uint32_t t_ms, uint32_t state,
                        uint8_t fix, uint8_t sats, uint16_t hdop_x100,
                        int32_t lat_e7, int32_t lon_e7, int32_t alt_mm,
                        int32_t spd_cms, int32_t crs_cdeg, uint32_t utc_hms,
                        uint16_t age_ms, uint32_t rx_bytes,
                        uint32_t nmea_ok, uint32_t nmea_bad)
{
    fmt_buf_t f;
    uint32_t  u1[3];
    int32_t   i1[5];
    uint32_t  u2[4];
    fmt_begin(&f, buf, cap, "$GPS,", seq, t_ms, state);
    u1[0] = fix; u1[1] = sats; u1[2] = hdop_x100;
    i1[0] = lat_e7; i1[1] = lon_e7; i1[2] = alt_mm; i1[3] = spd_cms; i1[4] = crs_cdeg;
    u2[0] = utc_hms; u2[1] = age_ms; u2[2] = rx_bytes; u2[3] = nmea_ok;
    put_u32_arr_c(&f, u1, 3U);
    put_i32_arr_c(&f, i1, 5U);
    put_u32_arr_c(&f, u2, 4U);
    return fmt_end_u32(&f, buf, nmea_bad);
}

uint16_t tlm_format_mag(char *buf, uint16_t cap,
                        uint32_t seq, uint32_t t_ms, uint32_t state,
                        int16_t mx, int16_t my, int16_t mz,
                        uint16_t norm_mg, uint16_t hdg_cdeg, uint16_t age_ms,
                        uint8_t status, uint8_t ok,
                        uint32_t read_ok, uint32_t read_err,
                        uint16_t yaw_cdeg, uint8_t cal_flags)
{
    fmt_buf_t f;
    int32_t   i1[3];
    uint32_t  u1[8];
    fmt_begin(&f, buf, cap, "$MAG,", seq, t_ms, state);
    i1[0] = (int32_t)mx; i1[1] = (int32_t)my; i1[2] = (int32_t)mz;
    u1[0] = norm_mg; u1[1] = hdg_cdeg; u1[2] = age_ms; u1[3] = status;
    u1[4] = ok;      u1[5] = read_ok;  u1[6] = read_err; u1[7] = yaw_cdeg;
    put_i32_arr_c(&f, i1, 3U);
    put_u32_arr_c(&f, u1, 8U);
    return fmt_end_u32(&f, buf, cal_flags);
}

uint16_t tlm_format_pos(char *buf, uint16_t cap,
                        uint32_t seq, uint32_t t_ms, uint32_t state,
                        int32_t pn_cm, int32_t pe_cm,
                        int32_t vn_cms, int32_t ve_cms,
                        int32_t gn_cm, int32_t ge_cm,
                        int32_t an_mg, int32_t ae_mg,
                        int32_t bn_mg, int32_t be_mg,
                        uint8_t flags)
{
    fmt_buf_t f;
    int32_t   i1[10];
    fmt_begin(&f, buf, cap, "$POS,", seq, t_ms, state);
    i1[0] = pn_cm; i1[1] = pe_cm; i1[2] = vn_cms; i1[3] = ve_cms; i1[4] = gn_cm;
    i1[5] = ge_cm; i1[6] = an_mg; i1[7] = ae_mg;  i1[8] = bn_mg;  i1[9] = be_mg;
    put_i32_arr_c(&f, i1, 10U);
    return fmt_end_u32(&f, buf, flags);
}

bool telemetry_uart_should_send(fc_state_t state)
{
#if !TLM_UART_ENABLE
    (void)state;
    return false;
#elif TLM_UART_ONLY_WHEN_ARMED
    return (state == FC_STATE_ARMED) || (state == FC_STATE_FAILSAFE);
#else
    (void)state;
    return true;
#endif
}

void telemetry_init(void)
{
    s_last_tx_ms     = 0U;
    s_seq_fc         = 0U;
    s_last_alt_tx_ms = 0U;
    s_seq_alt        = 0U;
    s_last_gps_tx_ms = 0U;
    s_seq_gps        = 0U;
    s_gps_has_tx     = false;
    s_last_mag_tx_ms = 0U;
    s_seq_mag        = 0U;
    s_last_pos_tx_ms = 0U;
    s_seq_pos        = 0U;
}

static int32_t round_to_i32(float v)
{
    return (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
}

void telemetry_task(fc_state_t state, const att_t *att, const imu_raw_t *raw,
                    const uint16_t rc_ch[4], const uint16_t motor_dshot[4],
                    const tlm_extra_t *extra)
{
    if (!telemetry_uart_should_send(state)) {
        return;
    }

    uint32_t now = millis();
    if ((now - s_last_tx_ms) < TLM_INTERVAL_MS) {
        return;
    }
    if ((now - s_last_tx_ms) >= (2U * TLM_INTERVAL_MS)) {
        s_last_tx_ms = now;
    } else {
        s_last_tx_ms += TLM_INTERVAL_MS;
    }

    int32_t press_pa  = 0;
    int32_t temp_cdeg = 0;
#if !defined(HOST_TEST) && FEATURE_BARO
    {
        float p = 0.0f, t = 0.0f;
        uint32_t tb = 0U;
        if (ms5611_get(&p, &t, &tb)) {
            press_pa  = round_to_i32(p);
            temp_cdeg = round_to_i32(t * 100.0f);
        }
    }
#endif

    uint32_t seq = s_seq_fc++;
    char line[256];
    uint16_t len = tlm_format_fc(line, (uint16_t)sizeof(line),
        seq, now, (uint32_t)state,
        (att != 0) ? round_to_i32(att->roll_deg  * 100.0f) : 0,
        (att != 0) ? round_to_i32(att->pitch_deg * 100.0f) : 0,
        (raw != 0) ? raw->gx : 0, (raw != 0) ? raw->gy : 0, (raw != 0) ? raw->gz : 0,
        (raw != 0) ? raw->ax : 0, (raw != 0) ? raw->ay : 0, (raw != 0) ? raw->az : 0,
        press_pa, temp_cdeg,
        (rc_ch != 0)    ? rc_ch[0]    : 0U, (rc_ch != 0)    ? rc_ch[1]    : 0U,
        (rc_ch != 0)    ? rc_ch[2]    : 0U, (rc_ch != 0)    ? rc_ch[3]    : 0U,
        (motor_dshot != 0) ? motor_dshot[0] : 0U, (motor_dshot != 0) ? motor_dshot[1] : 0U,
        (motor_dshot != 0) ? motor_dshot[2] : 0U, (motor_dshot != 0) ? motor_dshot[3] : 0U,
        g_diag.loop_us, g_diag.i2c_err,
        (extra != 0) ? extra->c5               : 0U,
        (extra != 0) ? extra->arm_sw           : 0U,
        (extra != 0) ? extra->arm_block_reason : 0U,
        (extra != 0) ? extra->pid_i_roll       : 0,
        (extra != 0) ? extra->pid_i_pitch      : 0,
        (extra != 0) ? extra->pid_out_roll     : 0,
        (extra != 0) ? extra->pid_out_pitch    : 0,
        g_diag.uart_sent, g_diag.uart_drop);

#if !defined(HOST_TEST)
    (void)uart_link_send((const uint8_t *)line, len);
#else
    (void)host_telem_send(line, len);
#endif
}

void telemetry_alt_task(fc_state_t state, const tlm_alt_t *alt)
{
#if !FEATURE_ALT_EST
    (void)state;
    (void)alt;
    return;
#else
    if (!telemetry_uart_should_send(state) || (alt == 0)) {
        return;
    }

    uint32_t now = millis();
    if ((now - s_last_alt_tx_ms) < TLM_ALT_INTERVAL_MS) {
        return;
    }
    if ((now - s_last_alt_tx_ms) >= (2U * TLM_ALT_INTERVAL_MS)) {
        s_last_alt_tx_ms = now;
    } else {
        s_last_alt_tx_ms += TLM_ALT_INTERVAL_MS;
    }

    uint32_t seq = s_seq_alt++;
    char line[192];
    uint16_t len = tlm_format_alt(line, (uint16_t)sizeof(line),
        seq, now, (uint32_t)state,
        alt->alt_cm, alt->vz_cms, alt->baro_alt_cm,
        alt->aup_mg, alt->bias_mg,
        alt->baro_age_ms, alt->outliers,
        alt->c6, alt->c7, alt->c8,
        alt->flags, alt->alt_mode,
        alt->h_sp_cm, alt->vz_sp_cms,
        alt->thr_hover_dshot, alt->thr_alt_dshot);

#if !defined(HOST_TEST)
    (void)uart_link_send((const uint8_t *)line, len);
#else
    (void)host_telem_send(line, len);
#endif
#endif
}

bool telemetry_gps_task(fc_state_t state, const tlm_gps_t *gps)
{
#if !FEATURE_GPS
    (void)state;
    (void)gps;
    return false;
#else
    if (!telemetry_uart_should_send(state) || (gps == 0)) {
        return false;
    }

    uint32_t now     = millis();
    uint32_t min_gap = GPS_TELEM_MIN_GAP_MS;
    bool     due     = !s_gps_has_tx ||
                       (gps->has_new && ((now - s_last_gps_tx_ms) >= min_gap)) ||
                       ((now - s_last_gps_tx_ms) >= GPS_TELEM_HEARTBEAT_MS);
    if (!due) {
        return false;
    }

    s_gps_has_tx     = true;
    s_last_gps_tx_ms = now;

    uint32_t seq = s_seq_gps++;
    char line[192];
    uint16_t len = tlm_format_gps(line, (uint16_t)sizeof(line),
        seq, now, (uint32_t)state,
        gps->fix, gps->sats, gps->hdop_x100,
        gps->lat_e7, gps->lon_e7, gps->alt_mm,
        gps->spd_cms, gps->crs_cdeg, gps->utc_hms,
        gps->age_ms, gps->rx_bytes, gps->nmea_ok, gps->nmea_bad);

#if !defined(HOST_TEST)
    (void)uart_link_send((const uint8_t *)line, len);
#else
    (void)host_telem_send(line, len);
#endif
    return true;
#endif
}

void telemetry_mag_task(fc_state_t state, const tlm_mag_t *mag)
{
#if !FEATURE_COMPASS
    (void)state;
    (void)mag;
    return;
#else
    if (!telemetry_uart_should_send(state) || (mag == 0)) {
        return;
    }

    uint32_t now = millis();
    if ((now - s_last_mag_tx_ms) < TLM_MAG_INTERVAL_MS) {
        return;
    }
    if ((now - s_last_mag_tx_ms) >= (2U * TLM_MAG_INTERVAL_MS)) {
        s_last_mag_tx_ms = now;
    } else {
        s_last_mag_tx_ms += TLM_MAG_INTERVAL_MS;
    }

    uint32_t seq = s_seq_mag++;
    char line[144];
    uint16_t len = tlm_format_mag(line, (uint16_t)sizeof(line),
        seq, now, (uint32_t)state,
        mag->mx, mag->my, mag->mz,
        mag->norm_mg, mag->hdg_cdeg, mag->age_ms,
        mag->status, mag->ok, mag->read_ok, mag->read_err,
        mag->yaw_cdeg, mag->cal_flags);

#if !defined(HOST_TEST)
    (void)uart_link_send((const uint8_t *)line, len);
#else
    (void)host_telem_send(line, len);
#endif
#endif
}

void telemetry_pos_task(fc_state_t state, const tlm_pos_t *pos)
{
#if !FEATURE_POS_EST
    (void)state;
    (void)pos;
    return;
#else
    if (!telemetry_uart_should_send(state) || (pos == 0)) {
        return;
    }

    uint32_t now = millis();
    if ((now - s_last_pos_tx_ms) < TLM_POS_INTERVAL_MS) {
        return;
    }
    if ((now - s_last_pos_tx_ms) >= (2U * TLM_POS_INTERVAL_MS)) {
        s_last_pos_tx_ms = now;
    } else {
        s_last_pos_tx_ms += TLM_POS_INTERVAL_MS;
    }

    uint32_t seq = s_seq_pos++;
    char line[160];
    uint16_t len = tlm_format_pos(line, (uint16_t)sizeof(line),
        seq, now, (uint32_t)state,
        pos->pn_cm, pos->pe_cm,
        pos->vn_cms, pos->ve_cms,
        pos->gn_cm, pos->ge_cm,
        pos->an_mg, pos->ae_mg,
        pos->bn_mg, pos->be_mg,
        pos->flags);

#if !defined(HOST_TEST)
    (void)uart_link_send((const uint8_t *)line, len);
#else
    (void)host_telem_send(line, len);
#endif
#endif
}
