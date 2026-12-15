#include "platform/uart_link.h"
#include "platform/diag.h"

#if !defined(HOST_TEST)
#include "main.h"
#include "usart.h"

static uint32_t uart_irq_lock(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    return pm;
}

static void uart_irq_unlock(uint32_t pm)
{
    __set_PRIMASK(pm);
}

static int uart_hw_tx_it(uint8_t *buf, uint16_t len)
{
    return (HAL_UART_Transmit_IT(&huart1, buf, len) == HAL_OK) ? 0 : -1;
}
#else
extern int host_uart_tx_it(const uint8_t *buf, uint16_t len);

static uint32_t uart_irq_lock(void) { return 0U; }
static void     uart_irq_unlock(uint32_t pm) { (void)pm; }
static int      uart_hw_tx_it(uint8_t *buf, uint16_t len) { return host_uart_tx_it(buf, len); }
#endif

static uint8_t           s_tx_ring[UART_TX_RING_SIZE];
static uint8_t           s_tx_chunk[UART_TX_CHUNK_MAX];
static volatile uint16_t s_tx_head = 0U;
static volatile uint16_t s_tx_tail = 0U;
static volatile uint16_t s_tx_cnt  = 0U;
static volatile bool     s_tx_busy = false;

static void uart_link_kick(void)
{
    uint32_t pm = uart_irq_lock();
    if (s_tx_busy || (s_tx_cnt == 0U)) {
        uart_irq_unlock(pm);
        return;
    }

    uint16_t chunk    = (s_tx_cnt < UART_TX_CHUNK_MAX) ? s_tx_cnt : UART_TX_CHUNK_MAX;
    uint16_t old_head = s_tx_head;
    uint16_t old_cnt  = s_tx_cnt;
    uint16_t idx      = old_head;

    for (uint16_t i = 0U; i < chunk; i++) {
        s_tx_chunk[i] = s_tx_ring[idx];
        idx = (uint16_t)((idx + 1U) % UART_TX_RING_SIZE);
    }

    s_tx_head = idx;
    s_tx_cnt  = (uint16_t)(old_cnt - chunk);
    s_tx_busy = true;
    uart_irq_unlock(pm);

    if (uart_hw_tx_it(s_tx_chunk, chunk) != 0) {
        uint32_t pm2 = uart_irq_lock();
        s_tx_head = old_head;
        s_tx_cnt  = (uint16_t)(s_tx_cnt + chunk);
        s_tx_busy = false;
        uart_irq_unlock(pm2);
    }
}

void uart_link_init(void)
{
    uint32_t pm = uart_irq_lock();
    s_tx_head = 0U;
    s_tx_tail = 0U;
    s_tx_cnt  = 0U;
    s_tx_busy = false;
    uart_irq_unlock(pm);
}

bool uart_link_send(const uint8_t *data, uint16_t len)
{
    if ((data == 0) || (len == 0U)) {
        return false;
    }

    uint32_t pm   = uart_irq_lock();
    uint16_t cnt  = s_tx_cnt;
    uint16_t tail = s_tx_tail;
    uart_irq_unlock(pm);

    if (len > (uint16_t)(UART_TX_RING_SIZE - cnt)) {
        g_diag.uart_drop++;
        return false;
    }

    for (uint16_t i = 0U; i < len; i++) {
        s_tx_ring[tail] = data[i];
        tail = (uint16_t)((tail + 1U) % UART_TX_RING_SIZE);
    }

    pm = uart_irq_lock();
    s_tx_tail = tail;
    s_tx_cnt  = (uint16_t)(s_tx_cnt + len);
    uart_irq_unlock(pm);

    g_diag.uart_sent++;
    return true;
}

uint16_t uart_link_tx_free(void)
{
    uint32_t pm  = uart_irq_lock();
    uint16_t cnt = s_tx_cnt;
    uart_irq_unlock(pm);
    return (uint16_t)(UART_TX_RING_SIZE - cnt);
}

bool uart_link_is_busy(void)
{
    return s_tx_busy;
}

void uart_link_poll(void)
{
    uart_link_kick();
}

void uart_link_on_tx_cplt(void)
{
    uint32_t pm = uart_irq_lock();
    s_tx_busy = false;
    uart_irq_unlock(pm);
    uart_link_kick();
}

#if !defined(HOST_TEST)
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if ((huart != 0) && (huart->Instance == USART1)) {
        uart_link_on_tx_cplt();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if ((huart != 0) && (huart->Instance == USART1)) {
        uart_link_on_tx_cplt();
    }
}
#endif
