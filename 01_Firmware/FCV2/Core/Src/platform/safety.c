#include "platform/safety.h"
#include "config/config.h"
#include "main.h"
#include "iwdg.h"

static bool s_iwdg_reset = false;

void safety_init(void)
{
#if FC_DEBUG_FREEZE_IWDG
    __HAL_DBGMCU_FREEZE_IWDG();
#endif
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET) {
        s_iwdg_reset = true;
    }
    __HAL_RCC_CLEAR_RESET_FLAGS();
    safety_feed();
}

void safety_feed(void)
{
    (void)HAL_IWDG_Refresh(&hiwdg);
}

bool safety_was_iwdg_reset(void)
{
    return s_iwdg_reset;
}

void safety_fault_handler(void)
{
    __disable_irq();
    CLEAR_BIT(TIM4->DIER, TIM_DIER_UDE);
    CLEAR_BIT(DMA1_Channel7->CCR, DMA_CCR_EN);
    TIM4->CCR1 = 0U;
    TIM4->CCR2 = 0U;
    TIM4->CCR3 = 0U;
    TIM4->CCR4 = 0U;
    while (1) {
    }
}
