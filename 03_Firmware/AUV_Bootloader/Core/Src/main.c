#include "boot_manager.h"
#include "flash_if.h"
#include "uart4.h"
#include "ymodem.h"

/* Keep the Bootloader independent from any board-mounted HSE crystal. */
static void boot_clock_init(void)
{
    RCC_DeInit();
    RCC_HSICmd(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_HSIRDY) == RESET)
    {
    }

    FLASH_SetLatency(FLASH_Latency_3);
    FLASH_PrefetchBufferCmd(ENABLE);
    FLASH_InstructionCacheCmd(ENABLE);
    FLASH_DataCacheCmd(ENABLE);

    RCC_HCLKConfig(RCC_SYSCLK_Div1);
    RCC_PCLK1Config(RCC_HCLK_Div4);
    RCC_PCLK2Config(RCC_HCLK_Div2);
    RCC_PLLConfig(RCC_PLLSource_HSI, 8U, 100U, 2U, 4U);
    RCC_PLLCmd(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_PLLRDY) == RESET)
    {
    }

    RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);
    while (RCC_GetSYSCLKSource() != 0x08U)
    {
    }
    SystemCoreClockUpdate();
}

int main(void)
{
    int32_t received_size;
    SystemInit();
    boot_clock_init();
    boot_uart4_init();

    if ((boot_flag_is_set() == 0U) && (boot_app_is_valid() != 0U))
    {
        boot_jump_to_app();
    }

    boot_uart4_put_string("\r\nAUV YMODEM BOOT 230400\r\n");
    for (;;)
    {
        received_size = ymodem_receive();
        if ((received_size > 0) && (boot_app_is_valid() != 0U))
        {
            if (boot_flag_clear() == 0U)
            {
                boot_uart4_put_string("\r\nUPDATE OK\r\n");
                NVIC_SystemReset();
            }
        }
        boot_uart4_put_string("\r\nUPDATE FAILED, RETRY\r\n");
    }
}
