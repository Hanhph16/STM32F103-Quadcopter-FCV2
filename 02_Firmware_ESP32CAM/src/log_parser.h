#ifndef LOG_PARSER_H_
#define LOG_PARSER_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LOG_LINE_MAX 300U

typedef enum {
    LOG_PARSE_NONE = 0,
    LOG_PARSE_VALID,
    LOG_PARSE_BAD
} log_parse_res_t;

typedef struct {
    char     line[LOG_LINE_MAX];
    uint16_t len;
    bool     in_frame;
    bool     overflow;
    bool     has_fc_prev;
    uint32_t prev_fc_seq;
    uint32_t prev_fc_tms;
    uint32_t good;
    uint32_t bad;
    uint32_t seq_gap;
    uint32_t restarts;
} log_parser_t;

void            log_parser_init(log_parser_t *p);
log_parse_res_t log_parser_feed(log_parser_t *p, uint8_t byte,
                                const char **out_line, uint16_t *out_len,
                                bool *out_rotate);

#ifdef __cplusplus
}
#endif

#endif
