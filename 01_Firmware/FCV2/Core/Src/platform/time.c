#include "platform/time.h"
#include "config/config.h"
#include "main.h"
#include "tim.h"

static volatile uint32_t s_ms       = 0U;
static volatile uint8_t  s_ctrl_div = 0U;
static volatile bool     s_ctrl_due = false;
static uint32_t          s_us_accum = 0U;
static uint32_t          s_prev_cyc = 0U;
static uint32_t          s_cyc_rem  = 0U;

void time_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    s_ms       = 0U;
    s_ctrl_div = 0U;
    s_ctrl_due = false;
    s_us_accum = 0U;
    s_prev_cyc = 0U;
    s_cyc_rem  = 0U;
    HAL_TIM_Base_Start_IT(&htim3);
}

uint32_t millis(void)
{
    return s_ms;
}

uint32_t micros(void)
{
    uint32_t now_cyc = DWT->CYCCNT;
    uint32_t dc      = now_cyc - s_prev_cyc;
    s_prev_cyc       = now_cyc;
    s_cyc_rem       += dc;
    uint32_t dus     = s_cyc_rem / 72U;
    s_cyc_rem       -= dus * 72U;
    s_us_accum      += dus;
    return s_us_accum;
}

uint32_t cycles(void)
{
    return DWT->CYCCNT;
}

void time_on_tick_1khz(void)
{
    s_ms++;
    s_ctrl_div++;
    if (s_ctrl_div >= CTRL_PERIOD_MS) {
        s_ctrl_div = 0U;
        s_ctrl_due = true;
    }
}

bool time_take_ctrl_tick(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    bool due = s_ctrl_due;
    s_ctrl_due = false;
    __set_PRIMASK(pm);
    return due;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3) {
        time_on_tick_1khz();
    }
}
