#ifndef PLATFORM_I2C_BUS_H_
#define PLATFORM_I2C_BUS_H_

#include <stdbool.h>
#include <stdint.h>

#if !defined(HOST_TEST)
#include "main.h"
#endif

typedef enum {
    I2C_OP_READ_MEM = 0,
    I2C_OP_WRITE_MEM,
    I2C_OP_WRITE_RAW,
    I2C_OP_PROBE
} i2c_op_t;

typedef enum {
    I2C_PRIO_HIGH = 0,
    I2C_PRIO_LOW
} i2c_prio_t;

typedef void (*i2c_done_cb_t)(void *ctx, int status);

typedef struct {
    uint8_t       addr7;
    i2c_op_t      op;
    uint8_t       reg;
    uint8_t      *buf;
    uint16_t      len;
    i2c_prio_t    prio;
    uint32_t      timeout_ms;
    i2c_done_cb_t done;
    void         *ctx;
} i2c_txn_t;

typedef struct {
    uint32_t err_cnt;
    uint32_t recover_cnt;
    uint8_t  last_addr7;
    uint8_t  last_op;
    uint8_t  last_reg;
    uint8_t  last_hal_st;
    uint32_t last_err_code;
    uint8_t  idle_scl;
    uint8_t  idle_sda;
} i2c_diag_t;

extern i2c_diag_t g_i2c_diag;

#if !defined(HOST_TEST)
void     i2c_bus_init(I2C_HandleTypeDef *h);
void     i2c_bus_enable_queue(bool en);
bool     i2c_bus_is_idle(void);
bool     i2c_bus_read_sync(uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len, uint32_t timeout_ms);
bool     i2c_bus_write_sync(uint8_t addr7, uint8_t reg, const uint8_t *buf, uint16_t len, uint32_t timeout_ms);
void     i2c_bus_sample_idle_pins(void);
#endif

void     i2c_bus_reset_state(void);
bool     i2c_bus_submit(const i2c_txn_t *t);
void     i2c_bus_poll(void);
void     i2c_bus_recover(void);
uint32_t i2c_bus_error_count(void);
uint32_t i2c_bus_recover_count(void);
void     i2c_bus_on_complete(void);
void     i2c_bus_on_error(void);
const i2c_diag_t *i2c_bus_get_diag(void);
#if defined(HOST_TEST)
void     i2c_bus_format_diag(char *buf, uint16_t cap);
void     i2c_bus_format_hal_err(char *buf, uint16_t cap, uint8_t hal_st, uint32_t err_code);
#endif

#endif
