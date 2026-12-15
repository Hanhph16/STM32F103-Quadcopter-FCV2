#ifndef DRIVERS_GPS_NMEA_H_
#define DRIVERS_GPS_NMEA_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    GPS_UBX_IDLE = 0,
    GPS_UBX_TX_9600,
    GPS_UBX_TX_FAST,
    GPS_UBX_VERIFY_FAST,
    GPS_UBX_OK_FAST,
    GPS_UBX_WAIT_RETRY
} gps_ubx_state_t;

typedef struct {
    int32_t  lat_e7;
    int32_t  lon_e7;
    int32_t  alt_mm;
    int32_t  spd_cms;
    int32_t  crs_cdeg;
    uint32_t utc_hms;
    uint32_t last_rx_ms;
    uint32_t last_fix_ms;
    uint32_t rx_bytes;
    uint32_t nmea_ok;
    uint32_t nmea_bad;
    uint16_t hdop_x100;
    uint8_t  fix;
    uint8_t  sats;
    uint8_t  rmc_valid;
    uint8_t  has_new;
    uint32_t baud;
    uint8_t  ubx_state;
    uint8_t  ubx_attempts;
    uint16_t _pad;
} gps_data_t;

extern gps_data_t g_gps;

void     gps_data_reset(gps_data_t *g);
void     gps_feed_byte(gps_data_t *g, uint8_t b, uint32_t now_ms);
uint16_t gps_age_ms(const gps_data_t *g, uint32_t now_ms);
bool     gps_link_alive(const gps_data_t *g, uint32_t now_ms);

uint16_t gps_ubx_build(uint8_t *out, uint16_t cap, uint8_t cls, uint8_t id,
                       const uint8_t *payload, uint16_t len);
uint16_t gps_ubx_build_cfg_prt(uint8_t *out, uint16_t cap, uint32_t baud);
uint16_t gps_ubx_build_cfg_msg(uint8_t *out, uint16_t cap, uint8_t nmea_id, uint8_t uart1_rate);
uint16_t gps_ubx_build_cfg_rate(uint8_t *out, uint16_t cap, uint16_t meas_ms);

void     gps_init(void);
void     gps_poll(uint32_t now_ms, bool allow_ubx_cfg);
void     gps_uart1_rx_irq(void);

#endif
