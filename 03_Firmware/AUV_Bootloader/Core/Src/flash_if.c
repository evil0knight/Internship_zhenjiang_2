#include "flash_if.h"
#include "boot_config.h"

static void clear_flash_flags(void)
{
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                    FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
}

uint8_t boot_flash_erase_app(uint32_t image_size)
{
    FLASH_Status status = FLASH_COMPLETE;
    uint32_t last_address;

    if ((image_size == 0U) || (image_size > APP_RUN_SIZE))
    {
        return 1U;
    }
    last_address = APP_RUN_START_ADDRESS + image_size - 1U;
    FLASH_Unlock();
    clear_flash_flags();
    status = FLASH_EraseSector(FLASH_Sector_2, VoltageRange_3);
    if ((status == FLASH_COMPLETE) && (last_address >= 0x0800C000U))
    {
        status = FLASH_EraseSector(FLASH_Sector_3, VoltageRange_3);
    }
    if ((status == FLASH_COMPLETE) && (last_address >= 0x08010000U))
    {
        status = FLASH_EraseSector(FLASH_Sector_4, VoltageRange_3);
    }
    FLASH_Lock();
    return (status == FLASH_COMPLETE) ? 0U : 1U;
}

uint8_t boot_flash_write_word(uint32_t address, uint32_t data)
{
    FLASH_Status status;
    if ((address < APP_RUN_START_ADDRESS) ||
        (address > (APP_RUN_END_ADDRESS - sizeof(uint32_t))) ||
        ((address & 3U) != 0U))
    {
        return 1U;
    }
    FLASH_Unlock();
    clear_flash_flags();
    status = FLASH_ProgramWord(address, data);
    FLASH_Lock();
    return ((status == FLASH_COMPLETE) &&
            (*(__IO uint32_t *)address == data)) ? 0U : 1U;
}

uint8_t boot_flag_is_set(void)
{
    return (*(__IO uint32_t *)BOOT_FLAG_ADDRESS == BOOT_FLAG_MAGIC) ? 1U : 0U;
}

uint8_t boot_flag_clear(void)
{
    FLASH_Status status;
    FLASH_Unlock();
    clear_flash_flags();
    status = FLASH_EraseSector(FLASH_Sector_11, VoltageRange_3);
    FLASH_Lock();
    return (status == FLASH_COMPLETE) ? 0U : 1U;
}
