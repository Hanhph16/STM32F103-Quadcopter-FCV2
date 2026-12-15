#include "drivers/gps_nmea.h"
#include "config/config.h"
#include <string.h>

#if !defined(HOST_TEST)
#include "usart.h"
#endif

#define GPS_LINE_MAX       96U
#define GPS_POLL_MAX_BYTES 64U

gps_data_t g_gps;

static char     s_line[GPS_LINE_MAX];
static uint16_t s_line_len = 0U;
static bool     s_in_line  = false;
static bool     s_line_ovf = false;

static int hex_nibble(char c)
{
    if ((c >= '0') && (c <= '9')) { return (int)(c - '0'); }
    if ((c >= 'A') && (c <= 'F')) { return (int)(c - 'A' + 10); }
    if ((c >= 'a') && (c <= 'f')) { return (int)(c - 'a' + 10); }
    return -1;
}

static bool parse_u32(const char *s, uint32_t *out)
{
    if ((s == 0) || (*s < '0') || (*s > '9')) {
        return false;
    }
    uint32_t v = 0U;
    while ((*s >= '0') && (*s <= '9')) {
        v = v * 10U + (uint32_t)(*s - '0');
        s++;
    }
    *out = v;
    return (*s == '\0');
}

static bool parse_ufixed(const char *s, uint8_t decimals, uint32_t *out)
{
    if ((s == 0) || (*s == '\0')) {
        return false;
    }
    uint32_t int_part = 0U;
    bool has_digit = false;
    while ((*s >= '0') && (*s <= '9')) {
        int_part = int_part * 10U + (uint32_t)(*s - '0');
        has_digit = true;
        s++;
    }
    uint32_t frac = 0U;
    uint8_t  rem  = decimals;
    if (*s == '.') {
        s++;
        while ((*s >= '0') && (*s <= '9')) {
            has_digit = true;
            if (rem > 0U) {
                frac = frac * 10U + (uint32_t)(*s - '0');
                rem--;
            }
            s++;
        }
    }
    if (!has_digit || (*s != '\0')) {
        return false;
    }
    while (rem > 0U) {
        frac *= 10U;
        rem--;
    }
    uint32_t scale = 1U;
    for (uint8_t i = 0U; i < decimals; i++) {
        scale *= 10U;
    }
    *out = int_part * scale + frac;
    return true;
}

static bool parse_ifixed(const char *s, uint8_t decimals, int32_t *out)
{
    if ((s == 0) || (*s == '\0')) {
        return false;
    }
    bool neg = false;
    if (*s == '-') {
        neg = true;
        s++;
    } else if (*s == '+') {
        s++;
    }
    uint32_t mag = 0U;
    if (!parse_ufixed(s, decimals, &mag)) {
        return false;
    }
    *out = neg ? -(int32_t)mag : (int32_t)mag;
    return true;
}

static bool parse_nmea_coord(const char *val, const char *hemi, bool is_lon, int32_t *out_e7)
{
    if ((val == 0) || (hemi == 0) || (*val == '\0') || (*hemi == '\0')) {
        return false;
    }
    char h = hemi[0];
    if (is_lon) {
        if ((h != 'E') && (h != 'W')) { return false; }
    } else {
        if ((h != 'N') && (h != 'S')) { return false; }
    }

    uint32_t int_part = 0U;
    uint8_t  digits   = 0U;
    while ((*val >= '0') && (*val <= '9')) {
        int_part = int_part * 10U + (uint32_t)(*val - '0');
        digits++;
        val++;
    }
    if (digits < 3U) {
        return false;
    }

    uint32_t frac5 = 0U;
    uint8_t  rem   = 5U;
    if (*val == '.') {
        val++;
        while ((*val >= '0') && (*val <= '9')) {
            if (rem > 0U) {
                frac5 = frac5 * 10U + (uint32_t)(*val - '0');
                rem--;
            }
            val++;
        }
    }
    if (*val != '\0') {
        return false;
    }
    while (rem > 0U) {
        frac5 *= 10U;
        rem--;
    }

    uint32_t deg     = int_part / 100U;
    uint32_t min_int = int_part % 100U;
    if ((min_int >= 60U) || (deg > (is_lon ? 180U : 90U))) {
        return false;
    }
    uint32_t min_e5      = min_int * 100000U + frac5;
    uint32_t deg_frac_e7 = (min_e5 * 100U + 30U) / 60U;
    int32_t  signed_e7   = (int32_t)(deg * 10000000U + deg_frac_e7);
    if ((h == 'S') || (h == 'W')) {
        signed_e7 = -signed_e7;
    }
    *out_e7 = signed_e7;
    return true;
}

static bool parse_utc_hms(const char *s, uint32_t *out_hms)
{
    uint32_t val = 0U;
    if (!parse_ufixed(s, 0U, &val)) {
        return false;
    }
    *out_hms = val;
    return true;
}

static uint8_t split_nmea_fields(char *line, uint16_t star_pos, char *flds[], uint8_t max_flds)
{
    line[star_pos] = '\0';
    uint8_t cnt = 0U;
    flds[cnt++] = line;
    for (uint16_t i = 0U; (i < star_pos) && (cnt < max_flds); i++) {
        if (line[i] == ',') {
            line[i] = '\0';
            flds[cnt++] = &line[i + 1U];
        }
    }
    return cnt;
}

static void handle_gga(gps_data_t *g, char *flds[], uint8_t n, uint32_t now_ms)
{
    if (n < 10U) {
        return;
    }
    uint32_t hms = 0U;
    if (parse_utc_hms(flds[1], &hms)) {
        g->utc_hms = hms;
    }

    uint32_t fix_q = 0U;
    if (parse_u32(flds[6], &fix_q) && (fix_q <= 255U)) {
        g->fix = (uint8_t)fix_q;
    } else {
        g->fix = 0U;
    }

    uint32_t sats = 0U;
    if (parse_u32(flds[7], &sats) && (sats <= 99U)) {
        g->sats = (uint8_t)sats;
    } else {
        g->sats = 0U;
    }

    uint32_t hdop = 0U;
    if (parse_ufixed(flds[8], 2U, &hdop)) {
        g->hdop_x100 = (hdop > 65535U) ? 65535U : (uint16_t)hdop;
    } else {
        g->hdop_x100 = 9999U;
    }

    if (g->fix >= 1U) {
        int32_t lat_e7 = 0, lon_e7 = 0, alt_mm = 0;
        if (parse_nmea_coord(flds[2], flds[3], false, &lat_e7) &&
            parse_nmea_coord(flds[4], flds[5], true,  &lon_e7)) {
            g->lat_e7      = lat_e7;
            g->lon_e7      = lon_e7;
            g->last_fix_ms = now_ms;
        }
        if (parse_ifixed(flds[9], 3U, &alt_mm)) {
            g->alt_mm = alt_mm;
        }
    }
    g->has_new = 1U;
}

static void handle_rmc(gps_data_t *g, char *flds[], uint8_t n, uint32_t now_ms)
{
    if (n < 9U) {
        return;
    }
    uint32_t hms = 0U;
    if (parse_utc_hms(flds[1], &hms)) {
        g->utc_hms = hms;
    }

    g->rmc_valid = (flds[2][0] == 'A') ? 1U : 0U;
    if (g->rmc_valid != 0U) {
        int32_t lat_e7 = 0, lon_e7 = 0;
        if (parse_nmea_coord(flds[3], flds[4], false, &lat_e7) &&
            parse_nmea_coord(flds[5], flds[6], true,  &lon_e7)) {
            g->lat_e7      = lat_e7;
            g->lon_e7      = lon_e7;
            g->last_fix_ms = now_ms;
        }

        uint32_t knots_x100 = 0U;
        if (parse_ufixed(flds[7], 2U, &knots_x100)) {
            if (knots_x100 > 60000U) { knots_x100 = 60000U; }
            g->spd_cms = (int32_t)((knots_x100 * 51444UL + 50000UL) / 100000UL);
        }

        uint32_t crs_cdeg = 0U;
        if (parse_ufixed(flds[8], 2U, &crs_cdeg)) {
            g->crs_cdeg = (int32_t)crs_cdeg;
        } else {
            g->crs_cdeg = 0;
        }
    } else {
        g->spd_cms = 0;
    }
    g->has_new = 1U;
}

static void process_line(gps_data_t *g, uint16_t len, uint32_t now_ms)
{
    if ((len < 6U) || (s_line[0] != '$') || (s_line[len - 3U] != '*')) {
        g->nmea_bad++;
        return;
    }

    uint16_t star_pos = (uint16_t)(len - 3U);
    int hi = hex_nibble(s_line[star_pos + 1U]);
    int lo = hex_nibble(s_line[star_pos + 2U]);
    if ((hi < 0) || (lo < 0)) {
        g->nmea_bad++;
        return;
    }

    uint8_t rx_csum = (uint8_t)((hi << 4) | lo);
    uint8_t calc    = 0U;
    for (uint16_t i = 1U; i < star_pos; i++) {
        calc ^= (uint8_t)s_line[i];
    }
    if (calc != rx_csum) {
        g->nmea_bad++;
        return;
    }

    g->nmea_ok++;
    g->last_rx_ms = now_ms;

    if (star_pos >= 6U) {
        char *flds[20];
        uint8_t nf = split_nmea_fields(s_line, star_pos, flds, 20U);
        const char *tag = flds[0];
        if ((tag[3] == 'G') && (tag[4] == 'G') && (tag[5] == 'A')) {
            handle_gga(g, flds, nf, now_ms);
        } else if ((tag[3] == 'R') && (tag[4] == 'M') && (tag[5] == 'C')) {
            handle_rmc(g, flds, nf, now_ms);
        }
    }
}

void gps_data_reset(gps_data_t *g)
{
    if (g != 0) {
        memset(g, 0, sizeof(*g));
        g->hdop_x100    = 9999U;
        g->baud         = GPS_BAUD_FAST;
        g->ubx_state    = (uint8_t)GPS_UBX_IDLE;
        g->ubx_attempts = 0U;
    }
    s_line_len = 0U;
    s_in_line  = false;
    s_line_ovf = false;
}

void gps_feed_byte(gps_data_t *g, uint8_t b, uint32_t now_ms)
{
    if ((g == 0) || (b == '\r')) {
        return;
    }

    if (b == '\n') {
        if (!s_in_line && (s_line_len == 0U) && !s_line_ovf) {
            return;
        }
        if (s_line_ovf || !s_in_line) {
            g->nmea_bad++;
        } else {
            s_line[s_line_len] = '\0';
            process_line(g, s_line_len, now_ms);
        }
        s_line_len = 0U;
        s_in_line  = false;
        s_line_ovf = false;
        return;
    }

    if (b == '$') {
        if (s_in_line || (s_line_len > 0U) || s_line_ovf) {
            g->nmea_bad++;
        }
        s_line[0]  = '$';
        s_line_len = 1U;
        s_in_line  = true;
        s_line_ovf = false;
        return;
    }

    if (!s_in_line || s_line_ovf) {
        return;
    }

    if ((b < 0x20U) || (b > 0x7EU) || (s_line_len >= (uint16_t)(GPS_LINE_MAX - 1U))) {
        s_line_ovf = true;
        return;
    }
    s_line[s_line_len++] = (char)b;
}

uint16_t gps_age_ms(const gps_data_t *g, uint32_t now_ms)
{
    if ((g == 0) || (g->nmea_ok == 0U)) {
        return 65535U;
    }
    uint32_t age = now_ms - g->last_rx_ms;
    return (age > 65535U) ? 65535U : (uint16_t)age;
}

bool gps_link_alive(const gps_data_t *g, uint32_t now_ms)
{
    if ((g == 0) || (g->nmea_ok == 0U)) {
        return false;
    }
    return ((now_ms - g->last_rx_ms) <= GPS_TIMEOUT_MS);
}

uint16_t gps_ubx_build(uint8_t *out, uint16_t cap, uint8_t cls, uint8_t id,
                       const uint8_t *payload, uint16_t len)
{
    uint16_t total = (uint16_t)(8U + len);
    if ((out == 0) || (cap < total) || ((len > 0U) && (payload == 0))) {
        return 0U;
    }

    out[0] = 0xB5U;
    out[1] = 0x62U;
    out[2] = cls;
    out[3] = id;
    out[4] = (uint8_t)(len & 0xFFU);
    out[5] = (uint8_t)((len >> 8U) & 0xFFU);
    for (uint16_t i = 0U; i < len; i++) {
        out[6U + i] = payload[i];
    }

    uint8_t cka = 0U;
    uint8_t ckb = 0U;
    for (uint16_t i = 2U; i < (uint16_t)(6U + len); i++) {
        cka = (uint8_t)(cka + out[i]);
        ckb = (uint8_t)(ckb + cka);
    }
    out[6U + len] = cka;
    out[7U + len] = ckb;
    return total;
}

uint16_t gps_ubx_build_cfg_prt(uint8_t *out, uint16_t cap, uint32_t baud)
{
    uint8_t p[20];
    memset(p, 0, sizeof(p));
    p[0]  = 0x01U;
    p[4]  = 0xD0U;
    p[5]  = 0x08U;
    p[8]  = (uint8_t)(baud & 0xFFU);
    p[9]  = (uint8_t)((baud >> 8U) & 0xFFU);
    p[10] = (uint8_t)((baud >> 16U) & 0xFFU);
    p[11] = (uint8_t)((baud >> 24U) & 0xFFU);
    p[12] = 0x03U;
    p[14] = 0x02U;
    return gps_ubx_build(out, cap, 0x06U, 0x00U, p, (uint16_t)sizeof(p));
}

uint16_t gps_ubx_build_cfg_msg(uint8_t *out, uint16_t cap, uint8_t nmea_id, uint8_t uart1_rate)
{
    uint8_t p[8] = { 0xF0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U };
    p[1] = nmea_id;
    p[3] = uart1_rate;
    return gps_ubx_build(out, cap, 0x06U, 0x01U, p, (uint16_t)sizeof(p));
}

uint16_t gps_ubx_build_cfg_rate(uint8_t *out, uint16_t cap, uint16_t meas_ms)
{
    uint8_t p[6] = { 0U, 0U, 0x01U, 0x00U, 0x01U, 0x00U };
    p[0] = (uint8_t)(meas_ms & 0xFFU);
    p[1] = (uint8_t)((meas_ms >> 8U) & 0xFFU);
    return gps_ubx_build(out, cap, 0x06U, 0x08U, p, (uint16_t)sizeof(p));
}

#if !defined(HOST_TEST)

static volatile uint8_t  s_rx_ring[GPS_DMA_RX_BUF_SZ];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;

#if GPS_UBX_CONFIG_ENABLE
static uint8_t  s_ubx_tx[32];
static uint8_t  s_ubx_tx_len  = 0U;
static uint8_t  s_ubx_tx_idx  = 0U;
static uint8_t  s_ubx_wait_tc = 0U;
static uint8_t  s_tx_step     = 0U;
static uint32_t s_ubx_gap_t0  = 0U;
static uint32_t s_verify_ok0  = 0U;
static uint32_t s_verify_t0   = 0U;
static uint32_t s_wait_t0     = 0U;
#endif

void gps_uart1_rx_irq(void)
{
    uint32_t sr = USART1->SR;
    if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U) {
        uint8_t b = (uint8_t)(USART1->DR & 0xFFU);
        if (((sr & USART_SR_RXNE) != 0U) &&
            ((sr & (USART_SR_FE | USART_SR_NE | USART_SR_PE)) == 0U)) {
            uint16_t next = (uint16_t)((s_rx_head + 1U) % GPS_DMA_RX_BUF_SZ);
            if (next != s_rx_tail) {
                s_rx_ring[s_rx_head] = b;
                s_rx_head = next;
            }
        }
    }
}

#if GPS_UBX_CONFIG_ENABLE
static void set_uart2_tx_baud(uint32_t baud)
{
    huart2.Init.BaudRate = baud;
    huart2.Init.Mode     = UART_MODE_TX;
    (void)HAL_UART_Init(&huart2);
    __HAL_UART_CLEAR_OREFLAG(&huart2);
}

static void queue_ubx_tx(uint16_t len)
{
    s_ubx_tx_len  = (uint8_t)len;
    s_ubx_tx_idx  = 0U;
    s_ubx_wait_tc = 0U;
}

static void queue_cfg_fast_step(uint8_t step)
{
    static const uint8_t k_msg_ids[6] = { 1U, 2U, 3U, 5U, 0U, 4U };
    static const uint8_t k_rates[6]   = { 0U, 0U, 0U, 0U, 1U, 1U };
    uint16_t len = 0U;
    if (step < 6U) {
        len = gps_ubx_build_cfg_msg(s_ubx_tx, (uint16_t)sizeof(s_ubx_tx),
                                    k_msg_ids[step], k_rates[step]);
    } else {
        uint16_t meas_ms = (GPS_UPDATE_HZ > 0U) ? (uint16_t)(1000U / GPS_UPDATE_HZ) : 200U;
        len = gps_ubx_build_cfg_rate(s_ubx_tx, (uint16_t)sizeof(s_ubx_tx), meas_ms);
    }
    queue_ubx_tx(len);
}

static bool tx_step_poll(uint32_t now_ms)
{
    if (s_ubx_tx_idx < s_ubx_tx_len) {
        if ((USART2->SR & USART_SR_TXE) != 0U) {
            USART2->DR = s_ubx_tx[s_ubx_tx_idx++];
            if (s_ubx_tx_idx >= s_ubx_tx_len) {
                s_ubx_wait_tc = 1U;
                s_ubx_gap_t0  = now_ms;
            }
        }
        return false;
    }
    if (s_ubx_wait_tc == 1U) {
        if (((USART2->SR & USART_SR_TC) != 0U) || ((now_ms - s_ubx_gap_t0) >= 60U)) {
            s_ubx_wait_tc = 2U;
            s_ubx_gap_t0  = now_ms;
        }
        return false;
    }
    if (s_ubx_wait_tc == 2U) {
        if ((now_ms - s_ubx_gap_t0) >= GPS_UBX_PKT_GAP_MS) {
            s_ubx_wait_tc = 0U;
            return true;
        }
        return false;
    }
    return true;
}

static void gps_ubx_step(uint32_t now_ms, bool allow_ubx_cfg)
{
    if (!allow_ubx_cfg) {
        if ((g_gps.ubx_state == GPS_UBX_TX_9600) || (g_gps.ubx_state == GPS_UBX_TX_FAST)) {
            s_ubx_tx_len    = 0U;
            s_ubx_tx_idx    = 0U;
            s_ubx_wait_tc   = 0U;
            s_wait_t0       = now_ms;
            g_gps.ubx_state = (uint8_t)GPS_UBX_WAIT_RETRY;
        }
        return;
    }

    switch ((gps_ubx_state_t)g_gps.ubx_state) {
        case GPS_UBX_IDLE:
            if (now_ms >= GPS_UBX_BOOT_DELAY_MS) {
                g_gps.ubx_attempts = 1U;
                s_tx_step          = 0U;
                if (g_gps.nmea_ok >= 3U) {
                    set_uart2_tx_baud(GPS_BAUD_FAST);
                    queue_cfg_fast_step(0U);
                    g_gps.ubx_state = (uint8_t)GPS_UBX_TX_FAST;
                } else {
                    set_uart2_tx_baud(GPS_BAUD_INIT);
                    queue_ubx_tx(gps_ubx_build_cfg_prt(s_ubx_tx, (uint16_t)sizeof(s_ubx_tx), GPS_BAUD_FAST));
                    g_gps.ubx_state = (uint8_t)GPS_UBX_TX_9600;
                }
            }
            break;

        case GPS_UBX_TX_9600:
            if (tx_step_poll(now_ms)) {
                s_tx_step++;
                if (s_tx_step < 2U) {
                    queue_ubx_tx(gps_ubx_build_cfg_prt(s_ubx_tx, (uint16_t)sizeof(s_ubx_tx), GPS_BAUD_FAST));
                } else {
                    set_uart2_tx_baud(GPS_BAUD_FAST);
                    s_line_len      = 0U;
                    s_in_line       = false;
                    s_line_ovf      = false;
                    s_tx_step       = 0U;
                    queue_cfg_fast_step(0U);
                    g_gps.ubx_state = (uint8_t)GPS_UBX_TX_FAST;
                }
            }
            break;

        case GPS_UBX_TX_FAST:
            if (tx_step_poll(now_ms)) {
                s_tx_step++;
                if (s_tx_step < 7U) {
                    queue_cfg_fast_step(s_tx_step);
                } else {
                    s_verify_ok0    = g_gps.nmea_ok;
                    s_verify_t0     = now_ms;
                    g_gps.ubx_state = (uint8_t)GPS_UBX_VERIFY_FAST;
                }
            }
            break;

        case GPS_UBX_VERIFY_FAST:
            if ((g_gps.nmea_ok - s_verify_ok0) >= 3U) {
                g_gps.ubx_state = (uint8_t)GPS_UBX_OK_FAST;
            } else if ((now_ms - s_verify_t0) >= GPS_UBX_VERIFY_MS) {
                s_wait_t0       = now_ms;
                g_gps.ubx_state = (uint8_t)GPS_UBX_WAIT_RETRY;
            }
            break;

        case GPS_UBX_WAIT_RETRY:
            if ((now_ms - s_wait_t0) >= GPS_UBX_RETRY_MS) {
                if (g_gps.ubx_attempts < 255U) {
                    g_gps.ubx_attempts++;
                }
                s_tx_step = 0U;
                if (gps_link_alive(&g_gps, now_ms)) {
                    set_uart2_tx_baud(GPS_BAUD_FAST);
                    queue_cfg_fast_step(0U);
                    g_gps.ubx_state = (uint8_t)GPS_UBX_TX_FAST;
                } else {
                    set_uart2_tx_baud(GPS_BAUD_INIT);
                    queue_ubx_tx(gps_ubx_build_cfg_prt(s_ubx_tx, (uint16_t)sizeof(s_ubx_tx), GPS_BAUD_FAST));
                    g_gps.ubx_state = (uint8_t)GPS_UBX_TX_9600;
                }
            }
            break;

        case GPS_UBX_OK_FAST:
            if (!gps_link_alive(&g_gps, now_ms)) {
                s_wait_t0       = now_ms;
                g_gps.ubx_state = (uint8_t)GPS_UBX_WAIT_RETRY;
            }
            break;

        default:
            break;
    }
}
#endif

void gps_init(void)
{
    gps_data_reset(&g_gps);
    s_rx_head = 0U;
    s_rx_tail = 0U;
#if GPS_UBX_CONFIG_ENABLE
    s_ubx_tx_len  = 0U;
    s_ubx_tx_idx  = 0U;
    s_ubx_wait_tc = 0U;
    s_tx_step     = 0U;
    s_ubx_gap_t0  = 0U;
    s_verify_ok0  = 0U;
    s_verify_t0   = 0U;
    s_wait_t0     = 0U;
#endif
#if FEATURE_GPS
    set_uart2_tx_baud(GPS_BAUD_INIT);
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    (void)USART1->DR;
    ATOMIC_SET_BIT(USART1->CR1, USART_CR1_RXNEIE);
#endif
}

void gps_poll(uint32_t now_ms, bool allow_ubx_cfg)
{
#if !FEATURE_GPS
    (void)now_ms;
    (void)allow_ubx_cfg;
    return;
#else
    uint16_t done = 0U;
    while ((s_rx_tail != s_rx_head) && (done < GPS_POLL_MAX_BYTES)) {
        uint8_t b = s_rx_ring[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1U) % GPS_DMA_RX_BUF_SZ);
        g_gps.rx_bytes++;
        gps_feed_byte(&g_gps, b, now_ms);
        done++;
    }

#if GPS_UBX_CONFIG_ENABLE
    gps_ubx_step(now_ms, allow_ubx_cfg);
#else
    (void)allow_ubx_cfg;
#endif
#endif
}

#else

void gps_uart1_rx_irq(void)
{
}

void gps_init(void)
{
    gps_data_reset(&g_gps);
}

void gps_poll(uint32_t now_ms, bool allow_ubx_cfg)
{
    (void)now_ms;
    (void)allow_ubx_cfg;
}

#endif
