#include "boot_manager.h"
#include "boot_config.h"
#include "uart4.h"

typedef void (*app_entry_t)(void);

uint8_t boot_app_is_valid(void)
{
    uint32_t msp = *(__IO uint32_t *)APP_RUN_START_ADDRESS;
    uint32_t reset = *(__IO uint32_t *)(APP_RUN_START_ADDRESS + 4U);
    return ((msp >= 0x20000000U) && (msp <= 0x20020000U) &&
            ((reset & 1U) != 0U) &&
            ((reset & ~1U) >= APP_RUN_START_ADDRESS) &&
            ((reset & ~1U) < APP_RUN_END_ADDRESS)) ? 1U : 0U;
}

void boot_jump_to_app(void)
{
    uint32_t index;
    uint32_t msp;
    uint32_t reset;
    app_entry_t entry;

    if (boot_app_is_valid() == 0U)
    {
        return;
    }
    msp = *(__IO uint32_t *)APP_RUN_START_ADDRESS;
    reset = *(__IO uint32_t *)(APP_RUN_START_ADDRESS + 4U);
    entry = (app_entry_t)reset;

    __disable_irq();
    boot_uart4_deinit();
    SysTick->CTRL = 0U;
    SysTick->LOAD = 0U;
    SysTick->VAL = 0U;
    for (index = 0U; index < 8U; index++)
    {
        NVIC->ICER[index] = 0xFFFFFFFFU;
        NVIC->ICPR[index] = 0xFFFFFFFFU;
    }
    RCC_DeInit();
    SCB->VTOR = APP_RUN_START_ADDRESS;
    __set_MSP(msp);
    entry();
}
