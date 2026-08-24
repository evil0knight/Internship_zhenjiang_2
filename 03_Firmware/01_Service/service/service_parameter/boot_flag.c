#include "boot_flag.h"

#include "bsp_adapter_port_motor.h"
#include "stm32f4xx_hal.h"
#include "system_health.h"

#define BOOT_FLAG_ADDRESS 0x080E0000U
#define BOOT_FLAG_MAGIC   0x41555655U

bool boot_flag_request_upgrade(void)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_error = 0U;
    HAL_StatusTypeDef status = HAL_OK;

    if (MOTOR_OK != drv_adapter_motor_stop_all())
    {
        return false;
    }
    if (!system_health_fwupdate_begin())
    {
        return false;
    }

    if (*(__IO uint32_t *)BOOT_FLAG_ADDRESS == BOOT_FLAG_MAGIC)
    {
        HAL_NVIC_SystemReset();
    }

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        system_health_fwupdate_cancel();
        return false;
    }

    if (*(__IO uint32_t *)BOOT_FLAG_ADDRESS != 0xFFFFFFFFU)
    {
        erase.TypeErase = FLASH_TYPEERASE_SECTORS;
        erase.Sector = FLASH_SECTOR_11;
        erase.NbSectors = 1U;
        erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
        status = HAL_FLASHEx_Erase(&erase, &sector_error);
    }

    if (status == HAL_OK)
    {
        status = HAL_FLASH_Program(
            FLASH_TYPEPROGRAM_WORD,
            BOOT_FLAG_ADDRESS,
            BOOT_FLAG_MAGIC);
    }
    (void)HAL_FLASH_Lock();

    if ((status == HAL_OK) &&
        (*(__IO uint32_t *)BOOT_FLAG_ADDRESS == BOOT_FLAG_MAGIC))
    {
        HAL_NVIC_SystemReset();
    }

    system_health_fwupdate_cancel();
    return false;
}
