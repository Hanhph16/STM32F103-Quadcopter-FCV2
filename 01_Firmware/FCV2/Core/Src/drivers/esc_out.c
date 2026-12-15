#include "drivers/esc_out.h"
#include <string.h>

uint16_t dshot_norm_to_value(float norm, bool armed)
{
    if (!armed) {
        return DSHOT_CMD_DISARM;
    }
    if (norm <= 0.0f) {
        return DSHOT_THROTTLE_MIN;
    }
    if (norm >= 1.0f) {
        return DSHOT_THROTTLE_MAX;
    }
    return (uint16_t)(DSHOT_THROTTLE_MIN + (uint16_t)((norm * (float)DSHOT_THROTTLE_SPAN) + 0.5f));
}

uint16_t dshot_sanitize_value(uint16_t v)
{
    if (v == DSHOT_CMD_DISARM) {
        return DSHOT_CMD_DISARM;
    }
    if (v < DSHOT_THROTTLE_MIN) {
        return DSHOT_THROTTLE_MIN;
    }
    if (v > DSHOT_THROTTLE_MAX) {
        return DSHOT_THROTTLE_MAX;
    }
    return v;
}

uint16_t dshot_pack_frame(uint16_t value, bool telem)
{
    uint16_t v11 = (uint16_t)(value & 0x07FFU);
    uint16_t pkt = (uint16_t)((v11 << 1U) | (telem ? 1U : 0U));
    uint16_t crc = (uint16_t)((pkt ^ (pkt >> 4U) ^ (pkt >> 8U)) & 0x000FU);
    return (uint16_t)((pkt << 4U) | crc);
}

void dshot_encode_dma_buffer(const uint16_t frames[4], uint16_t dma_buf[DSHOT_DMA_BUF_LEN])
{
    if ((frames == 0) || (dma_buf == 0)) {
        return;
    }
    for (uint8_t bit = 0U; bit < DSHOT_FRAME_BITS; bit++) {
        uint16_t mask = (uint16_t)(0x8000U >> bit);
        uint8_t  base = (uint8_t)(bit * 4U);
        dma_buf[base + 0U] = ((frames[0] & mask) != 0U) ? DSHOT_BIT_1_TICKS : DSHOT_BIT_0_TICKS;
        dma_buf[base + 1U] = ((frames[1] & mask) != 0U) ? DSHOT_BIT_1_TICKS : DSHOT_BIT_0_TICKS;
        dma_buf[base + 2U] = ((frames[2] & mask) != 0U) ? DSHOT_BIT_1_TICKS : DSHOT_BIT_0_TICKS;
        dma_buf[base + 3U] = ((frames[3] & mask) != 0U) ? DSHOT_BIT_1_TICKS : DSHOT_BIT_0_TICKS;
    }
    for (uint8_t i = (uint8_t)(DSHOT_FRAME_BITS * 4U); i < DSHOT_DMA_BUF_LEN; i++) {
        dma_buf[i] = 0U;
    }
}

void esc_out_map_to_tim4_values(const uint16_t motor_dshot[4], uint16_t tim4_vals[4])
{
    if ((motor_dshot == 0) || (tim4_vals == 0)) {
        return;
    }
    tim4_vals[0] = dshot_sanitize_value(motor_dshot[2]);
    tim4_vals[1] = dshot_sanitize_value(motor_dshot[3]);
    tim4_vals[2] = dshot_sanitize_value(motor_dshot[0]);
    tim4_vals[3] = dshot_sanitize_value(motor_dshot[1]);
}

#if !defined(HOST_TEST)
#include "main.h"
#include "tim.h"
#include "platform/time.h"

static uint16_t s_dshot_buf[DSHOT_DMA_BUF_LEN];

static uint32_t esc_hw_now_ms(void)
{
    return millis();
}

static uint32_t esc_hw_tick(void)
{
    return cycles();
}

static uint32_t esc_elapsed_us(uint32_t start_tick, uint32_t now_tick)
{
    return (now_tick - start_tick) / 72U;
}

static bool esc_hw_dma_busy(void)
{
    return (((DMA1_Channel7->CCR & DMA_CCR_EN) != 0U) && (DMA1_Channel7->CNDTR != 0U));
}

static void esc_hw_force_stop_dma(void)
{
    CLEAR_BIT(TIM4->DIER, TIM_DIER_UDE);
    CLEAR_BIT(DMA1_Channel7->CCR, DMA_CCR_EN);
    TIM4->CCR1 = 0U;
    TIM4->CCR2 = 0U;
    TIM4->CCR3 = 0U;
    TIM4->CCR4 = 0U;
}

static void esc_hw_send_values(const uint16_t vals[4])
{
    CLEAR_BIT(TIM4->DIER, TIM_DIER_UDE);
    CLEAR_BIT(DMA1_Channel7->CCR, DMA_CCR_EN);

    uint16_t frames[4];
    frames[0] = dshot_pack_frame(vals[0], false);
    frames[1] = dshot_pack_frame(vals[1], false);
    frames[2] = dshot_pack_frame(vals[2], false);
    frames[3] = dshot_pack_frame(vals[3], false);
    dshot_encode_dma_buffer(frames, s_dshot_buf);

    DMA1->IFCR = DMA_IFCR_CGIF7;
    DMA1_Channel7->CPAR  = (uint32_t)&TIM4->DMAR;
    DMA1_Channel7->CMAR  = (uint32_t)s_dshot_buf;
    DMA1_Channel7->CNDTR = DSHOT_DMA_BUF_LEN;
    CLEAR_BIT(DMA1_Channel7->CCR, DMA_CCR_TCIE | DMA_CCR_HTIE | DMA_CCR_TEIE);
    SET_BIT(DMA1_Channel7->CCR, DMA_CCR_EN);

    TIM4->SR = (uint16_t)~TIM_SR_UIF;
    SET_BIT(TIM4->DIER, TIM_DIER_UDE);
}

static void esc_hw_init_periph(void)
{
    memset(s_dshot_buf, 0, sizeof(s_dshot_buf));

    CLEAR_BIT(TIM4->DIER, TIM_DIER_UDE);
    CLEAR_BIT(DMA1_Channel7->CCR, DMA_CCR_EN);

    TIM4->CCR1 = 0U;
    TIM4->CCR2 = 0U;
    TIM4->CCR3 = 0U;
    TIM4->CCR4 = 0U;

    TIM4->DCR = TIM_DMABASE_CCR1 | TIM_DMABURSTLENGTH_4TRANSFERS;

    (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
}

#else

extern uint32_t host_esc_now_ms(void);
extern uint32_t host_esc_now_us(void);
extern bool     host_esc_dma_busy(void);
extern void     host_esc_hw_send(const uint16_t vals[4]);

static uint32_t esc_hw_now_ms(void) { return host_esc_now_ms(); }
static uint32_t esc_hw_tick(void) { return host_esc_now_us(); }
static uint32_t esc_elapsed_us(uint32_t start_tick, uint32_t now_tick) { return (now_tick - start_tick); }
static bool     esc_hw_dma_busy(void) { return host_esc_dma_busy(); }
static void     esc_hw_force_stop_dma(void) { }
static void     esc_hw_send_values(const uint16_t vals[4]) { host_esc_hw_send(vals); }
static void     esc_hw_init_periph(void) { }

#endif

static uint16_t s_cmd_vals[4] = {0U, 0U, 0U, 0U};
static bool     s_cmd_active  = false;
static bool     s_cmd_dirty   = false;
static bool     s_started     = false;
static bool     s_has_tx      = false;
static bool     s_tx_all_zero = true;
static uint32_t s_last_cmd_ms = 0U;
static uint32_t s_last_tx_tick = 0U;

static bool vals_all_zero(const uint16_t v[4])
{
    return (v[0] == 0U) && (v[1] == 0U) && (v[2] == 0U) && (v[3] == 0U);
}

void esc_out_init(void)
{
    esc_hw_init_periph();

    s_cmd_vals[0]  = 0U;
    s_cmd_vals[1]  = 0U;
    s_cmd_vals[2]  = 0U;
    s_cmd_vals[3]  = 0U;
    s_cmd_active   = false;
    s_cmd_dirty    = false;
    s_has_tx       = false;
    s_tx_all_zero  = false;
    s_last_cmd_ms  = esc_hw_now_ms();
    s_last_tx_tick = esc_hw_tick();
    s_started      = true;

    esc_out_service();
}

void esc_out_write(const uint16_t motor_dshot[4])
{
    if (motor_dshot == 0) {
        esc_out_all_min();
        return;
    }
    esc_out_map_to_tim4_values(motor_dshot, s_cmd_vals);
    s_last_cmd_ms = esc_hw_now_ms();
    s_cmd_active  = !vals_all_zero(s_cmd_vals);
    s_cmd_dirty   = true;
}

void esc_out_all_min(void)
{
    bool was_nonzero = !vals_all_zero(s_cmd_vals);
    s_cmd_vals[0] = 0U;
    s_cmd_vals[1] = 0U;
    s_cmd_vals[2] = 0U;
    s_cmd_vals[3] = 0U;
    s_cmd_active  = false;
    if (was_nonzero) {
        s_cmd_dirty = true;
    }
}

void esc_out_service(void)
{
    if (!s_started) {
        return;
    }

    uint32_t now_ms = esc_hw_now_ms();
    if (s_cmd_active && ((now_ms - s_last_cmd_ms) >= ESC_CMD_TIMEOUT_MS)) {
        s_cmd_vals[0] = 0U;
        s_cmd_vals[1] = 0U;
        s_cmd_vals[2] = 0U;
        s_cmd_vals[3] = 0U;
        s_cmd_active  = false;
        s_cmd_dirty   = true;
    }

    if (esc_hw_dma_busy()) {
        return;
    }

    uint32_t now_tick = esc_hw_tick();
    uint32_t req_us   = s_cmd_dirty ? ESC_MIN_GAP_US : ESC_REFRESH_US;
    if (s_has_tx && (esc_elapsed_us(s_last_tx_tick, now_tick) < req_us)) {
        return;
    }

    esc_hw_send_values(s_cmd_vals);
    s_last_tx_tick = now_tick;
    s_has_tx       = true;
    s_cmd_dirty    = false;
    s_tx_all_zero  = vals_all_zero(s_cmd_vals);
}

void esc_out_kill(void)
{
    s_cmd_vals[0] = 0U;
    s_cmd_vals[1] = 0U;
    s_cmd_vals[2] = 0U;
    s_cmd_vals[3] = 0U;
    s_cmd_active  = false;
    s_cmd_dirty   = false;

    if (!s_started) {
        return;
    }

    uint32_t t0 = esc_hw_tick();
    while (esc_hw_dma_busy() && (esc_elapsed_us(t0, esc_hw_tick()) < ESC_KILL_WAIT_US)) {
    }
    if (esc_hw_dma_busy()) {
        esc_hw_force_stop_dma();
    }

    esc_hw_send_values(s_cmd_vals);
    s_last_tx_tick = esc_hw_tick();
    s_has_tx       = true;
    s_tx_all_zero  = true;
}

bool esc_out_is_zero(void)
{
    return s_tx_all_zero && vals_all_zero(s_cmd_vals);
}
