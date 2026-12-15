#include "platform/i2c_bus.h"
#include "config/config.h"
#include "platform/diag.h"
#include "platform/time.h"
#include "platform/safety.h"

#include <string.h>

#define I2C_Q_CAP         8U
#define I2C_STOP_WAIT_US  100U

typedef struct {
    i2c_txn_t items[I2C_Q_CAP];
    uint8_t   head;
    uint8_t   tail;
    uint8_t   count;
} i2c_ring_t;

i2c_diag_t g_i2c_diag;

static i2c_ring_t      s_q_high;
static i2c_ring_t      s_q_low;
static volatile bool   s_busy          = false;
static volatile int8_t s_isr_result    = 0;
static volatile uint32_t s_isr_err_code = 0U;
static i2c_txn_t       s_active;
static uint32_t        s_start_ms      = 0U;
static uint32_t        s_err_cnt       = 0U;
static uint32_t        s_rec_cnt       = 0U;
static bool            s_queue_enabled = false;
static volatile bool   s_sync_guard    = false;

static void record_i2c_err(uint8_t addr7, uint8_t op, uint8_t reg, uint8_t hal_st, uint32_t err_code)
{
    s_err_cnt++;
    g_diag.i2c_err         = s_err_cnt;
    g_i2c_diag.err_cnt     = s_err_cnt;
    g_i2c_diag.last_addr7  = addr7;
    g_i2c_diag.last_op     = op;
    g_i2c_diag.last_reg    = reg;
    g_i2c_diag.last_hal_st = hal_st;
    g_i2c_diag.last_err_code = err_code;
}

#if !defined(HOST_TEST)
static I2C_HandleTypeDef *s_hi2c = NULL;

static inline uint32_t irq_save(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    return pm;
}

static inline void irq_restore(uint32_t pm)
{
    __set_PRIMASK(pm);
}

static void delay_us_dwt(uint32_t us)
{
    uint32_t start = cycles();
    uint32_t ticks = us * 72U;
    while ((cycles() - start) < ticks) {
    }
}

void i2c_bus_sample_idle_pins(void)
{
    uint32_t idr = GPIOB->IDR;
    g_i2c_diag.idle_scl = (uint8_t)((idr >> 10U) & 1U);
    g_i2c_diag.idle_sda = (uint8_t)((idr >> 11U) & 1U);
}

static bool wait_bus_free_short(uint32_t max_us)
{
    if (s_hi2c == NULL) {
        return false;
    }
    if (__HAL_I2C_GET_FLAG(s_hi2c, I2C_FLAG_BUSY) == RESET) {
        return true;
    }
    uint32_t start = cycles();
    uint32_t ticks = max_us * 72U;
    while ((cycles() - start) < ticks) {
        if (__HAL_I2C_GET_FLAG(s_hi2c, I2C_FLAG_BUSY) == RESET) {
            return true;
        }
    }
    return false;
}

static bool wait_queue_idle_for_sync(void)
{
    uint32_t t0 = millis();
    while (!i2c_bus_is_idle()) {
        i2c_bus_poll();
        safety_feed();
        if ((millis() - t0) >= 25U) {
            return false;
        }
    }
    return wait_bus_free_short(I2C_STOP_WAIT_US);
}
#else
static inline uint32_t irq_save(void) { return 0U; }
static inline void irq_restore(uint32_t pm) { (void)pm; }
extern int  host_i2c_start(const i2c_txn_t *t);
extern void host_i2c_recover(void);
void i2c_bus_sample_idle_pins(void)
{
    g_i2c_diag.idle_scl = 1U;
    g_i2c_diag.idle_sda = 1U;
}
#endif

static bool ring_push(i2c_ring_t *q, const i2c_txn_t *t)
{
    if (q->count >= I2C_Q_CAP) {
        return false;
    }
    q->items[q->tail] = *t;
    q->tail = (uint8_t)((q->tail + 1U) % I2C_Q_CAP);
    q->count++;
    return true;
}

static bool ring_pop(i2c_ring_t *q, i2c_txn_t *out)
{
    if (q->count == 0U) {
        return false;
    }
    *out = q->items[q->head];
    q->head = (uint8_t)((q->head + 1U) % I2C_Q_CAP);
    q->count--;
    return true;
}

void i2c_bus_reset_state(void)
{
    uint32_t pm = irq_save();
    memset(&s_q_high, 0, sizeof(s_q_high));
    memset(&s_q_low, 0, sizeof(s_q_low));
    memset(&s_active, 0, sizeof(s_active));
    memset(&g_i2c_diag, 0, sizeof(g_i2c_diag));
    s_busy          = false;
    s_isr_result    = 0;
    s_isr_err_code  = 0U;
    s_start_ms      = 0U;
    s_err_cnt       = 0U;
    s_rec_cnt       = 0U;
    s_sync_guard    = false;
    s_queue_enabled = true;
    irq_restore(pm);
}

#if !defined(HOST_TEST)
void i2c_bus_init(I2C_HandleTypeDef *h)
{
    s_hi2c = h;
    i2c_bus_reset_state();
    s_queue_enabled = false;
    if ((s_hi2c != NULL) && !wait_bus_free_short(I2C_STOP_WAIT_US)) {
        i2c_bus_recover();
    }
    i2c_bus_sample_idle_pins();
}

void i2c_bus_enable_queue(bool en)
{
    uint32_t pm = irq_save();
    s_queue_enabled = en;
    irq_restore(pm);
}

bool i2c_bus_is_idle(void)
{
    uint32_t pm = irq_save();
    bool idle = (!s_busy) && (s_q_high.count == 0U) && (s_q_low.count == 0U);
    irq_restore(pm);
    return idle;
}

void i2c_bus_recover(void)
{
    GPIO_InitTypeDef gpio = {0};

    s_rec_cnt++;
    g_diag.i2c_recover_cnt  = s_rec_cnt;
    g_i2c_diag.recover_cnt  = s_rec_cnt;

    if (s_hi2c == NULL) {
        return;
    }

    CLEAR_BIT(s_hi2c->Instance->CR2, I2C_CR2_DMAEN);
    CLEAR_BIT(s_hi2c->Instance->CR1, I2C_CR1_PE);
    (void)HAL_I2C_DeInit(s_hi2c);

    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10 | GPIO_PIN_11, GPIO_PIN_SET);

    gpio.Pin   = GPIO_PIN_10 | GPIO_PIN_11;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    delay_us_dwt(5U);
    for (uint8_t i = 0U; i < 9U; i++) {
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_SET) {
            break;
        }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
        delay_us_dwt(5U);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
        delay_us_dwt(5U);
    }

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET);
    delay_us_dwt(5U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
    delay_us_dwt(5U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
    delay_us_dwt(5U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
    delay_us_dwt(5U);

    (void)HAL_I2C_Init(s_hi2c);
    i2c_bus_sample_idle_pins();
}

static bool start_hw_txn(const i2c_txn_t *t)
{
    HAL_StatusTypeDef st = HAL_ERROR;
    uint16_t addr8 = (uint16_t)((uint16_t)t->addr7 << 1U);

    if (s_hi2c == NULL || t->buf == NULL || t->len == 0U || s_sync_guard) {
        record_i2c_err(t->addr7, (uint8_t)t->op, t->reg, (uint8_t)HAL_ERROR, 0U);
        return false;
    }

    if (!wait_bus_free_short(I2C_STOP_WAIT_US)) {
        record_i2c_err(t->addr7, (uint8_t)t->op, t->reg, (uint8_t)HAL_BUSY, s_hi2c->ErrorCode);
        i2c_bus_recover();
        if (__HAL_I2C_GET_FLAG(s_hi2c, I2C_FLAG_BUSY) != RESET) {
            return false;
        }
    }

    if (t->op == I2C_OP_READ_MEM) {
        st = HAL_I2C_Mem_Read_DMA(s_hi2c, addr8, t->reg, I2C_MEMADD_SIZE_8BIT, t->buf, t->len);
    } else if (t->op == I2C_OP_WRITE_MEM) {
        st = HAL_I2C_Mem_Write_DMA(s_hi2c, addr8, t->reg, I2C_MEMADD_SIZE_8BIT, t->buf, t->len);
    } else {
        st = HAL_I2C_Master_Transmit_DMA(s_hi2c, addr8, t->buf, t->len);
    }

    if (st != HAL_OK) {
        record_i2c_err(t->addr7, (uint8_t)t->op, t->reg, (uint8_t)st, s_hi2c->ErrorCode);
        i2c_bus_recover();
        return false;
    }
    return true;
}

bool i2c_bus_read_sync(uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len, uint32_t timeout_ms)
{
    if (s_hi2c == NULL || buf == NULL || len == 0U) {
        return false;
    }
    if (!wait_queue_idle_for_sync()) {
        record_i2c_err(addr7, (uint8_t)I2C_OP_READ_MEM, reg, (uint8_t)HAL_BUSY, s_hi2c->ErrorCode);
        i2c_bus_recover();
    }
    s_sync_guard = true;
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(s_hi2c, (uint16_t)((uint16_t)addr7 << 1U),
                                            reg, I2C_MEMADD_SIZE_8BIT, buf, len, timeout_ms);
    uint32_t ec = s_hi2c->ErrorCode;
    bool busy_stuck = !wait_bus_free_short(I2C_STOP_WAIT_US);
    if (st != HAL_OK) {
        record_i2c_err(addr7, (uint8_t)I2C_OP_READ_MEM, reg, (uint8_t)st, ec);
        if ((st == HAL_TIMEOUT) || busy_stuck) {
            i2c_bus_recover();
        }
        i2c_bus_sample_idle_pins();
        s_sync_guard = false;
        return false;
    }
    i2c_bus_sample_idle_pins();
    s_sync_guard = false;
    return true;
}

bool i2c_bus_write_sync(uint8_t addr7, uint8_t reg, const uint8_t *buf, uint16_t len, uint32_t timeout_ms)
{
    if (s_hi2c == NULL || buf == NULL || len == 0U) {
        return false;
    }
    if (!wait_queue_idle_for_sync()) {
        record_i2c_err(addr7, (uint8_t)I2C_OP_WRITE_MEM, reg, (uint8_t)HAL_BUSY, s_hi2c->ErrorCode);
        i2c_bus_recover();
    }
    s_sync_guard = true;
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write(s_hi2c, (uint16_t)((uint16_t)addr7 << 1U),
                                             reg, I2C_MEMADD_SIZE_8BIT, (uint8_t *)buf, len, timeout_ms);
    uint32_t ec = s_hi2c->ErrorCode;
    bool busy_stuck = !wait_bus_free_short(I2C_STOP_WAIT_US);
    if (st != HAL_OK) {
        record_i2c_err(addr7, (uint8_t)I2C_OP_WRITE_MEM, reg, (uint8_t)st, ec);
        if ((st == HAL_TIMEOUT) || busy_stuck) {
            i2c_bus_recover();
        }
        i2c_bus_sample_idle_pins();
        s_sync_guard = false;
        return false;
    }
    i2c_bus_sample_idle_pins();
    s_sync_guard = false;
    return true;
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c)    { if (hi2c == s_hi2c) { i2c_bus_on_complete(); } }
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)    { if (hi2c == s_hi2c) { i2c_bus_on_complete(); } }
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c) { if (hi2c == s_hi2c) { i2c_bus_on_complete(); } }
void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c) { if (hi2c == s_hi2c) { i2c_bus_on_complete(); } }
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == s_hi2c) {
        s_isr_err_code = hi2c->ErrorCode;
        i2c_bus_on_error();
    }
}

#else

void i2c_bus_enable_queue(bool en)
{
    s_queue_enabled = en;
}

bool i2c_bus_is_idle(void)
{
    return (!s_busy) && (s_q_high.count == 0U) && (s_q_low.count == 0U);
}

void i2c_bus_recover(void)
{
    s_rec_cnt++;
    g_diag.i2c_recover_cnt = s_rec_cnt;
    g_i2c_diag.recover_cnt = s_rec_cnt;
    host_i2c_recover();
}

static bool start_hw_txn(const i2c_txn_t *t)
{
    if (host_i2c_start(t) != 0) {
        record_i2c_err(t->addr7, (uint8_t)t->op, t->reg, 1U, 0U);
        return false;
    }
    return true;
}

#endif

bool i2c_bus_submit(const i2c_txn_t *t)
{
    bool ok;
    if ((t == NULL) || (t->buf == NULL) || (t->len == 0U)) {
        return false;
    }
    if (!s_queue_enabled || s_sync_guard) {
        return false;
    }
    uint32_t pm = irq_save();
    if (t->prio == I2C_PRIO_HIGH) {
        ok = ring_push(&s_q_high, t);
    } else {
        ok = ring_push(&s_q_low, t);
    }
    irq_restore(pm);
    return ok;
}

void i2c_bus_on_complete(void)
{
    if (s_busy && (s_isr_result == 0)) {
        s_isr_result = 1;
    }
}

void i2c_bus_on_error(void)
{
    if (s_busy && (s_isr_result == 0)) {
        s_isr_result = -1;
    }
}

void i2c_bus_poll(void)
{
    if (!s_queue_enabled || s_sync_guard) {
        return;
    }

    if (s_busy) {
        int8_t res = s_isr_result;
        if (res != 0) {
            i2c_done_cb_t cb  = s_active.done;
            void         *ctx = s_active.ctx;
            s_busy       = false;
            s_isr_result = 0;

            if (res < 0) {
                record_i2c_err(s_active.addr7, (uint8_t)s_active.op, s_active.reg, 1U, s_isr_err_code);
                i2c_bus_recover();
                if (cb != NULL) {
                    cb(ctx, -2);
                }
            } else {
                if (cb != NULL) {
                    cb(ctx, 0);
                }
            }
        } else {
            uint32_t tout = (s_active.timeout_ms > 0U) ? s_active.timeout_ms : I2C_LOW_TIMEOUT_MS;
            if ((millis() - s_start_ms) >= tout) {
                i2c_done_cb_t cb  = s_active.done;
                void         *ctx = s_active.ctx;
                s_busy       = false;
                s_isr_result = 0;
                record_i2c_err(s_active.addr7, (uint8_t)s_active.op, s_active.reg, 3U, 0x20U);
                i2c_bus_recover();
                if (cb != NULL) {
                    cb(ctx, -1);
                }
            }
        }
    }

    while (!s_busy) {
        i2c_txn_t next;
        bool has_next = false;

        uint32_t pm = irq_save();
        if (ring_pop(&s_q_high, &next)) {
            has_next = true;
        } else if (ring_pop(&s_q_low, &next)) {
            has_next = true;
        }
        if (has_next) {
            s_active       = next;
            s_busy         = true;
            s_isr_result   = 0;
            s_isr_err_code = 0U;
            s_start_ms     = millis();
        }
        irq_restore(pm);

        if (!has_next) {
            break;
        }

        if (!start_hw_txn(&s_active)) {
            i2c_done_cb_t cb  = s_active.done;
            void         *ctx = s_active.ctx;
            s_busy       = false;
            s_isr_result = 0;
            if (cb != NULL) {
                cb(ctx, -3);
            }
        }
    }
}

uint32_t i2c_bus_error_count(void)
{
    return s_err_cnt;
}

uint32_t i2c_bus_recover_count(void)
{
    return s_rec_cnt;
}

const i2c_diag_t *i2c_bus_get_diag(void)
{
    return &g_i2c_diag;
}

#if defined(HOST_TEST)
void i2c_bus_format_hal_err(char *buf, uint16_t cap, uint8_t hal_st, uint32_t err_code)
{
    fmt_buf_t f;
    fmt_init(&f, buf, cap);
    if      (hal_st == 0U) { fmt_str(&f, "OK"); }
    else if (hal_st == 1U) { fmt_str(&f, "ERROR"); }
    else if (hal_st == 2U) { fmt_str(&f, "BUSY"); }
    else                   { fmt_str(&f, "TIMEOUT"); }
    fmt_char(&f, '/');

    if (err_code == 0U) {
        fmt_str(&f, "NONE");
        return;
    }
    bool first = true;
    static const struct { uint32_t mask; const char *name; } k_flags[] = {
        { 0x04U, "AF" },
        { 0x01U, "BERR" },
        { 0x02U, "ARLO" },
        { 0x08U, "OVR" },
        { 0x10U, "DMA" },
        { 0x20U, "TIMEOUT" }
    };
    for (uint8_t i = 0U; i < (uint8_t)(sizeof(k_flags) / sizeof(k_flags[0])); i++) {
        if ((err_code & k_flags[i].mask) != 0U) {
            if (!first) { fmt_char(&f, '|'); }
            fmt_str(&f, k_flags[i].name);
            first = false;
        }
    }
    if (first) {
        fmt_str(&f, "0x");
        fmt_hex2(&f, (uint8_t)err_code);
    }
}

void i2c_bus_format_diag(char *buf, uint16_t cap)
{
    char ec_str[40];
    fmt_buf_t f;
    fmt_init(&f, buf, cap);
    i2c_bus_format_hal_err(ec_str, (uint16_t)sizeof(ec_str),
                           g_i2c_diag.last_hal_st, g_i2c_diag.last_err_code);
    fmt_str(&f, "I2C err=");  fmt_u32(&f, g_i2c_diag.err_cnt);
    fmt_str(&f, " rec=");     fmt_u32(&f, g_i2c_diag.recover_cnt);
    fmt_str(&f, " addr=0x");  fmt_hex2(&f, g_i2c_diag.last_addr7);
    fmt_str(&f, " op=");      fmt_u32(&f, g_i2c_diag.last_op);
    fmt_str(&f, " reg=0x");   fmt_hex2(&f, g_i2c_diag.last_reg);
    fmt_str(&f, " ");         fmt_str(&f, ec_str);
    fmt_str(&f, " SCL=");     fmt_u32(&f, g_i2c_diag.idle_scl);
    fmt_str(&f, " SDA=");     fmt_u32(&f, g_i2c_diag.idle_sda);
}
#endif
