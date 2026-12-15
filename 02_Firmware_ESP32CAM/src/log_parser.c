#include "log_parser.h"
#include <string.h>

static int hex_nibble(char c)
{
    if ((c >= '0') && (c <= '9')) { return (int)(c - '0'); }
    if ((c >= 'A') && (c <= 'F')) { return (int)(c - 'A' + 10); }
    if ((c >= 'a') && (c <= 'f')) { return (int)(c - 'a' + 10); }
    return -1;
}

static bool parse_u32_field(const char *s, uint32_t *out, const char **next)
{
    if ((s == 0) || (*s < '0') || (*s > '9')) {
        return false;
    }
    uint32_t v = 0U;
    while ((*s >= '0') && (*s <= '9')) {
        v = v * 10U + (uint32_t)(*s - '0');
        s++;
    }
    if (*s != ',') {
        return false;
    }
    *out  = v;
    *next = s + 1;
    return true;
}

static bool validate_line(const char *line, uint16_t len, bool *is_fc,
                          uint32_t *seq_out, uint32_t *tms_out)
{
    if (len < 8U) {
        return false;
    }

    bool fc_prefix  = (strncmp(line, "$FC,", 4) == 0);
    bool gps_prefix = (strncmp(line, "$GPS,", 5) == 0);
    bool alt_prefix = (strncmp(line, "$ALT,", 5) == 0);
    bool mag_prefix = (strncmp(line, "$MAG,", 5) == 0);
    bool pos_prefix = (strncmp(line, "$POS,", 5) == 0);
    if (!fc_prefix && !gps_prefix && !alt_prefix && !mag_prefix && !pos_prefix) {
        return false;
    }
    if ((alt_prefix || mag_prefix || pos_prefix) && (len < 10U)) {
        return false;
    }

    uint16_t star_pos = (uint16_t)(len - 3U);
    if (line[star_pos] != '*') {
        return false;
    }
    for (uint16_t i = 1U; i < star_pos; i++) {
        if (line[i] == '*') {
            return false;
        }
    }

    int hi = hex_nibble(line[star_pos + 1U]);
    int lo = hex_nibble(line[star_pos + 2U]);
    if ((hi < 0) || (lo < 0)) {
        return false;
    }
    uint8_t rx_csum = (uint8_t)((hi << 4) | lo);

    uint8_t calc = 0U;
    for (uint16_t i = 1U; i < star_pos; i++) {
        calc ^= (uint8_t)line[i];
    }
    if (calc != rx_csum) {
        return false;
    }

    *is_fc = fc_prefix;
    if (fc_prefix) {
        const char *p_tms = 0;
        const char *p_rem = 0;
        if (!parse_u32_field(line + 4, seq_out, &p_tms)) {
            return false;
        }
        if (!parse_u32_field(p_tms, tms_out, &p_rem)) {
            return false;
        }
    }
    return true;
}

void log_parser_init(log_parser_t *p)
{
    if (p == 0) {
        return;
    }
    memset(p, 0, sizeof(*p));
}

log_parse_res_t log_parser_feed(log_parser_t *p, uint8_t byte,
                                const char **out_line, uint16_t *out_len,
                                bool *out_rotate)
{
    if (out_line != 0)   { *out_line   = 0; }
    if (out_len != 0)    { *out_len    = 0U; }
    if (out_rotate != 0) { *out_rotate = false; }
    if (p == 0) {
        return LOG_PARSE_NONE;
    }

    if (byte == '\r') {
        return LOG_PARSE_NONE;
    }

    if (byte == '\n') {
        if (!p->in_frame && (p->len == 0U) && !p->overflow) {
            return LOG_PARSE_NONE;
        }
        if (p->overflow || !p->in_frame) {
            p->len      = 0U;
            p->in_frame = false;
            p->overflow = false;
            p->bad++;
            return LOG_PARSE_BAD;
        }

        uint16_t raw_len = p->len;
        p->line[raw_len] = '\0';
        p->len           = 0U;
        p->in_frame      = false;
        p->overflow      = false;

        bool     is_fc = false;
        uint32_t seq   = 0U;
        uint32_t t_ms  = 0U;
        if (!validate_line(p->line, raw_len, &is_fc, &seq, &t_ms)) {
            p->bad++;
            return LOG_PARSE_BAD;
        }

        if (is_fc) {
            if (p->has_fc_prev) {
                if (t_ms < p->prev_fc_tms) {
                    p->restarts++;
                    if (out_rotate != 0) {
                        *out_rotate = true;
                    }
                } else if (seq > (p->prev_fc_seq + 1U)) {
                    p->seq_gap += (seq - p->prev_fc_seq - 1U);
                }
            }
            p->prev_fc_seq = seq;
            p->prev_fc_tms = t_ms;
            p->has_fc_prev = true;
        }

        p->line[raw_len]      = '\n';
        p->line[raw_len + 1U] = '\0';
        p->good++;
        if (out_line != 0) { *out_line = p->line; }
        if (out_len != 0)  { *out_len  = (uint16_t)(raw_len + 1U); }
        return LOG_PARSE_VALID;
    }

    if (byte == '$') {
        if (p->in_frame || (p->len > 0U) || p->overflow) {
            p->bad++;
        }
        p->line[0]  = '$';
        p->len      = 1U;
        p->in_frame = true;
        p->overflow = false;
        return LOG_PARSE_NONE;
    }

    if ((byte < 0x20U) || (byte > 0x7EU)) {
        p->overflow = true;
        p->in_frame = false;
        return LOG_PARSE_NONE;
    }

    if (!p->in_frame) {
        p->overflow = true;
        return LOG_PARSE_NONE;
    }

    if (p->overflow) {
        return LOG_PARSE_NONE;
    }

    if (p->len < (uint16_t)(LOG_LINE_MAX - 2U)) {
        p->line[p->len++] = (char)byte;
    } else {
        p->overflow = true;
    }
    return LOG_PARSE_NONE;
}
