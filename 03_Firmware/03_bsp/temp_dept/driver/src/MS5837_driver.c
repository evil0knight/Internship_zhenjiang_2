/******************************************************************************
 * Copyright (C) 2026 方舟科技, Inc.(Gmbh) or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file MS5837_driver.c
 *
 * @author YA
 *
 * @brief Provides the driver operations for the MS5837-30BA.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "MS5837_driver.h"

#include <stddef.h>

//******************************** Includes *********************************//

//******************************** Functions ********************************//

/**
 * @brief Transmits data to the MS5837 through the injected IIC interface.
 *
 * Steps:
 *  1. Validates the driver instance and transmit interface.
 *  2. Calls the hardware IIC transmit interface with the MS5837 address.
 *
 * @param[in] ms5837_driver_instance : Pointer to the MS5837 driver instance.
 * @param[in] data                    : Pointer to the transmitted data.
 * @param[in] data_size               : Number of bytes to transmit.
 *
 * @return ms5837_driver_status_t : Status of the function.
 *
 */
static ms5837_driver_status_t ms5837_iic_transmit(
    ms5837_driver_t * const ms5837_driver_instance,
    const uint8_t * const data,
    const uint16_t data_size)
{
    ms5837_iic_interface_t *iic_instance = NULL;

    if ((NULL == ms5837_driver_instance) ||
        (NULL == data) ||
        (0U == data_size))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    iic_instance = ms5837_driver_instance->p_iic_driver_instance;
    if ((NULL == iic_instance) ||
        (NULL == iic_instance->pf_iic_master_transmit))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    return iic_instance->pf_iic_master_transmit(
        iic_instance,
        MS5837_IIC_ADDRESS,
        data,
        data_size,
        MS5837_IIC_TIMEOUT_MS);
}

/**
 * @brief Receives data from the MS5837 through the injected IIC interface.
 *
 * Steps:
 *  1. Validates the driver instance and receive interface.
 *  2. Calls the hardware IIC receive interface with the MS5837 address.
 *
 * @param[in]  ms5837_driver_instance : Pointer to the driver instance.
 * @param[out] data                    : Pointer to the received data buffer.
 * @param[in]  data_size               : Number of bytes to receive.
 *
 * @return ms5837_driver_status_t : Status of the function.
 *
 */
static ms5837_driver_status_t ms5837_iic_receive(
    ms5837_driver_t * const ms5837_driver_instance,
    uint8_t * const data,
    const uint16_t data_size)
{
    ms5837_iic_interface_t *iic_instance = NULL;

    if ((NULL == ms5837_driver_instance) ||
        (NULL == data) ||
        (0U == data_size))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    iic_instance = ms5837_driver_instance->p_iic_driver_instance;
    if ((NULL == iic_instance) ||
        (NULL == iic_instance->pf_iic_master_receive))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    return iic_instance->pf_iic_master_receive(
        iic_instance,
        MS5837_IIC_ADDRESS,
        data,
        data_size,
        MS5837_IIC_TIMEOUT_MS);
}

/**
 * @brief Calculates the CRC4 value of the MS5837 PROM data.
 *
 * Steps:
 *  1. Clears the stored CRC nibble and the subsidiary PROM word.
 *  2. Processes all PROM bytes with the polynomial from the data sheet.
 *  3. Returns the calculated four-bit remainder.
 *
 * @param[in,out] prom : Pointer to an eight-word PROM work buffer.
 *
 * @return uint8_t : Calculated CRC4 value.
 *
 */
static uint8_t ms5837_crc4(
    uint16_t prom[MS5837_PROM_CRC_WORD_COUNT])
{
    uint16_t remainder = 0U;
    uint8_t bit_index = 0U;
    uint8_t byte_index = 0U;

    prom[0] &= 0x0FFFU;
    prom[7] = 0U;

    for (byte_index = 0U; byte_index < 16U; byte_index++)
    {
        if (0U != (byte_index & 1U))
        {
            remainder ^= (uint16_t)(prom[byte_index >> 1U] & 0x00FFU);
        }
        else
        {
            remainder ^= (uint16_t)(prom[byte_index >> 1U] >> 8U);
        }

        for (bit_index = 0U; bit_index < 8U; bit_index++)
        {
            if (0U != (remainder & 0x8000U))
            {
                remainder = (uint16_t)((remainder << 1U) ^ 0x3000U);
            }
            else
            {
                remainder = (uint16_t)(remainder << 1U);
            }
        }
    }

    return (uint8_t)((remainder >> 12U) & 0x0FU);
}

/**
 * @brief Resets the MS5837 and waits for its PROM to reload.
 *
 * Steps:
 *  1. Sends the MS5837 reset command through the IIC interface.
 *  2. Waits for the reset operation through the RTOS yield interface.
 *
 * @param[in] ms5837_driver_instance : Pointer to the driver instance.
 *
 * @return ms5837_driver_status_t : Status of the function.
 *
 */
static ms5837_driver_status_t ms5837_reset(
    ms5837_driver_t * const ms5837_driver_instance)
{
    uint8_t command = MS5837_RESET_COMMAND;
    ms5837_driver_status_t status = MS5837_DRIVER_OK;

    if ((NULL == ms5837_driver_instance) ||
        (NULL == ms5837_driver_instance->p_timebase_instance) ||
        (NULL ==
         ms5837_driver_instance->p_timebase_instance->pf_rtos_yield))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    status = ms5837_iic_transmit(
        ms5837_driver_instance,
        &command,
        1U);
    if (MS5837_DRIVER_OK != status)
    {
#ifdef MS5837_DEBUG_MODE
        printf("ms5837 reset transmit failed: %ld\r\n", (long)status);
#endif
        return status;
    }

    ms5837_driver_instance->p_timebase_instance->pf_rtos_yield(
        MS5837_RESET_DELAY_MS);

    return MS5837_DRIVER_OK;
}

/**
 * @brief Reads and validates the factory calibration coefficients.
 *
 * Steps:
 *  1. Reads the seven PROM words from W0 through W6.
 *  2. Verifies the PROM contents with the data-sheet CRC4 algorithm.
 *  3. Stores only coefficients C1 through C6 in the driver instance.
 *
 * @param[in] ms5837_driver_instance : Pointer to the driver instance.
 *
 * @return ms5837_driver_status_t : Status of the function.
 *
 */
static ms5837_driver_status_t ms5837_read_calibration(
    ms5837_driver_t * const ms5837_driver_instance)
{
    uint16_t prom[MS5837_PROM_CRC_WORD_COUNT] = {0U};
    uint8_t received_data[2] = {0U};
    uint8_t command = 0U;
    uint8_t stored_crc = 0U;
    uint8_t word_index = 0U;
    ms5837_driver_status_t status = MS5837_DRIVER_OK;

    if (NULL == ms5837_driver_instance)
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    for (word_index = 0U;
         word_index < MS5837_PROM_WORD_COUNT;
         word_index++)
    {
        command = (uint8_t)(MS5837_PROM_READ_COMMAND +
                            (uint8_t)(word_index * 2U));

        status = ms5837_iic_transmit(
            ms5837_driver_instance,
            &command,
            1U);
        if (MS5837_DRIVER_OK != status)
        {
#ifdef MS5837_DEBUG_MODE
            printf("ms5837 PROM command failed: %ld\r\n", (long)status);
#endif
            return status;
        }

        status = ms5837_iic_receive(
            ms5837_driver_instance,
            received_data,
            2U);
        if (MS5837_DRIVER_OK != status)
        {
#ifdef MS5837_DEBUG_MODE
            printf("ms5837 PROM receive failed: %ld\r\n", (long)status);
#endif
            return status;
        }

        prom[word_index] = (uint16_t)(
            ((uint16_t)received_data[0] << 8U) |
            (uint16_t)received_data[1]);

#ifdef MS5837_DEBUG_MODE
        printf("ms5837 PROM[%u] = 0x%04X\r\n",
               (unsigned int)word_index,
               (unsigned int)prom[word_index]);
#endif
    }

    stored_crc = (uint8_t)(prom[0] >> 12U);
    if (stored_crc != ms5837_crc4(prom))
    {
#ifdef MS5837_DEBUG_MODE
        printf("ms5837 PROM CRC4 check failed\r\n");
#endif
        return MS5837_DRIVER_ERROR_RESOURCE;
    }

    for (word_index = 0U;
         word_index < MS5837_CALIBRATION_COUNT;
         word_index++)
    {
        ms5837_driver_instance->calibration[word_index] =
            prom[word_index + 1U];
    }

    return MS5837_DRIVER_OK;
}

/**
 * @brief Reads one 24-bit pressure or temperature ADC conversion.
 *
 * Steps:
 *  1. Sends the selected conversion command.
 *  2. Waits for the OSR8192 conversion to complete.
 *  3. Sends the ADC read command and combines the three returned bytes.
 *
 * @param[in]  ms5837_driver_instance : Pointer to the driver instance.
 * @param[in]  conversion_command     : D1 or D2 conversion command.
 * @param[out] adc_value              : Pointer to the 24-bit ADC value.
 *
 * @return ms5837_driver_status_t : Status of the function.
 *
 */
static ms5837_driver_status_t ms5837_read_adc(
    ms5837_driver_t * const ms5837_driver_instance,
    const uint8_t conversion_command,
    uint32_t * const adc_value)
{
    uint8_t command = conversion_command;
    uint8_t received_data[3] = {0U};
    uint32_t result = 0U;
    ms5837_driver_status_t status = MS5837_DRIVER_OK;

    if ((NULL == ms5837_driver_instance) ||
        (NULL == adc_value) ||
        (NULL == ms5837_driver_instance->p_timebase_instance) ||
        (NULL ==
         ms5837_driver_instance->p_timebase_instance->pf_rtos_yield))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    status = ms5837_iic_transmit(
        ms5837_driver_instance,
        &command,
        1U);
    if (MS5837_DRIVER_OK != status)
    {
#ifdef MS5837_DEBUG_MODE
        printf("ms5837 conversion command failed: %ld\r\n", (long)status);
#endif
        return status;
    }

    ms5837_driver_instance->p_timebase_instance->pf_rtos_yield(
        MS5837_CONVERSION_DELAY_MS);

    command = MS5837_ADC_READ_COMMAND;
    status = ms5837_iic_transmit(
        ms5837_driver_instance,
        &command,
        1U);
    if (MS5837_DRIVER_OK != status)
    {
#ifdef MS5837_DEBUG_MODE
        printf("ms5837 ADC read command failed: %ld\r\n", (long)status);
#endif
        return status;
    }

    status = ms5837_iic_receive(
        ms5837_driver_instance,
        received_data,
        3U);
    if (MS5837_DRIVER_OK != status)
    {
#ifdef MS5837_DEBUG_MODE
        printf("ms5837 ADC receive failed: %ld\r\n", (long)status);
#endif
        return status;
    }

    result = ((uint32_t)received_data[0] << 16U) |
             ((uint32_t)received_data[1] << 8U) |
             (uint32_t)received_data[2];
    *adc_value = result;

    return MS5837_DRIVER_OK;
}

/**
 * @brief Calculates first- and second-order temperature compensation.
 *
 * Steps:
 *  1. Calculates dT and the first-order temperature.
 *  2. Selects the high-, low-, or very-low-temperature correction.
 *  3. Returns temperature and pressure correction intermediates.
 *
 * @param[in]  ms5837_driver_instance : Pointer to the driver instance.
 * @param[in]  raw_temperature        : Raw 24-bit D2 value.
 * @param[out] temperature            : Compensated temperature in 0.01 C.
 * @param[out] delta_temperature      : First-order dT intermediate.
 * @param[out] offset_correction      : Second-order OFF correction.
 * @param[out] sensitivity_correction : Second-order SENS correction.
 *
 * @return ms5837_driver_status_t : Status of the function.
 *
 */
static ms5837_driver_status_t ms5837_calculate_temperature(
    ms5837_driver_t * const ms5837_driver_instance,
    const uint32_t raw_temperature,
    int32_t * const temperature,
    int32_t * const delta_temperature,
    int64_t * const offset_correction,
    int64_t * const sensitivity_correction)
{
    int32_t delta = 0;
    int64_t first_temperature = 0;
    int64_t temperature_delta = 0;
    int64_t temperature_correction = 0;
    int64_t offset_second_order = 0;
    int64_t sensitivity_second_order = 0;
    int64_t delta_squared = 0;

    if ((NULL == ms5837_driver_instance) ||
        (NULL == temperature) ||
        (NULL == delta_temperature) ||
        (NULL == offset_correction) ||
        (NULL == sensitivity_correction))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    delta = (int32_t)raw_temperature -
            ((int32_t)ms5837_driver_instance->calibration[4] << 8U);
    first_temperature = 2000LL +
        ((int64_t)delta *
         (int64_t)ms5837_driver_instance->calibration[5]) /
        8388608LL;
    delta_squared = (int64_t)delta * (int64_t)delta;

    if (first_temperature < 2000LL)
    {
        temperature_delta = first_temperature - 2000LL;
        temperature_correction = (3LL * delta_squared) / 8589934592LL;
        offset_second_order =
            (3LL * temperature_delta * temperature_delta) / 2LL;
        sensitivity_second_order =
            (5LL * temperature_delta * temperature_delta) / 8LL;

        if (first_temperature < -1500LL)
        {
            temperature_delta = first_temperature + 1500LL;
            offset_second_order +=
                7LL * temperature_delta * temperature_delta;
            sensitivity_second_order +=
                4LL * temperature_delta * temperature_delta;
        }
    }
    else
    {
        temperature_delta = first_temperature - 2000LL;
        temperature_correction = (2LL * delta_squared) /
                                 137438953472LL;
        offset_second_order =
            (temperature_delta * temperature_delta) / 16LL;
    }

    *temperature = (int32_t)(first_temperature -
                             temperature_correction);
    *delta_temperature = delta;
    *offset_correction = offset_second_order;
    *sensitivity_correction = sensitivity_second_order;

    return MS5837_DRIVER_OK;
}

/**
 * @brief Calculates second-order compensated pressure in pascals.
 *
 * Steps:
 *  1. Calculates first-order offset and sensitivity from C1 through C4.
 *  2. Applies the second-order corrections calculated from temperature.
 *  3. Converts the resulting 0.1 mbar pressure value to pascals.
 *
 * @param[in]  ms5837_driver_instance : Pointer to the driver instance.
 * @param[in]  raw_pressure           : Raw 24-bit D1 value.
 * @param[in]  delta_temperature      : First-order dT intermediate.
 * @param[in]  offset_correction      : Second-order OFF correction.
 * @param[in]  sensitivity_correction : Second-order SENS correction.
 * @param[out] pressure_pa            : Compensated pressure in pascals.
 *
 * @return ms5837_driver_status_t : Status of the function.
 *
 */
static ms5837_driver_status_t ms5837_calculate_pressure(
    ms5837_driver_t * const ms5837_driver_instance,
    const uint32_t raw_pressure,
    const int32_t delta_temperature,
    const int64_t offset_correction,
    const int64_t sensitivity_correction,
    int32_t * const pressure_pa)
{
    int64_t offset = 0;
    int64_t sensitivity = 0;
    int64_t pressure_deci_mbar = 0;

    if ((NULL == ms5837_driver_instance) ||
        (NULL == pressure_pa))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    offset =
        ((int64_t)ms5837_driver_instance->calibration[1] << 16U) +
        ((int64_t)ms5837_driver_instance->calibration[3] *
         (int64_t)delta_temperature) /
        128LL;
    sensitivity =
        ((int64_t)ms5837_driver_instance->calibration[0] << 15U) +
        ((int64_t)ms5837_driver_instance->calibration[2] *
         (int64_t)delta_temperature) /
        256LL;

    offset -= offset_correction;
    sensitivity -= sensitivity_correction;
    pressure_deci_mbar =
        (((int64_t)raw_pressure * sensitivity) / 2097152LL - offset) /
        8192LL;
    *pressure_pa = (int32_t)(pressure_deci_mbar * 10LL);

    return MS5837_DRIVER_OK;
}

/**
 * @brief Initializes the MS5837 driver and factory calibration data.
 *
 * Steps:
 *  1. Validates and initializes the injected IIC interface.
 *  2. Loads the default pressure and fluid-density configuration.
 *  3. Resets the sensor and reads its validated calibration coefficients.
 *
 * @param[in] ms5837_driver_instance : Pointer to the driver instance.
 *
 * @return ms5837_driver_status_t : Status of the function.
 *
 */
static ms5837_driver_status_t ms5837_init(
    ms5837_driver_t * const ms5837_driver_instance)
{
    ms5837_iic_interface_t *iic_instance = NULL;
    ms5837_driver_status_t status = MS5837_DRIVER_OK;

#ifdef MS5837_DEBUG_MODE
    printf("ms5837 init start\r\n");
#endif

    if ((NULL == ms5837_driver_instance) ||
        (NULL == ms5837_driver_instance->p_iic_driver_instance) ||
        (NULL == ms5837_driver_instance->p_timebase_instance))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    if (MS5837_INITIALIZED == ms5837_driver_instance->is_initialized)
    {
        return MS5837_DRIVER_ERROR_RESOURCE;
    }

    iic_instance = ms5837_driver_instance->p_iic_driver_instance;
    if ((NULL == iic_instance->pf_iic_init) ||
        (NULL == iic_instance->pf_iic_deinit) ||
        (NULL == iic_instance->pf_iic_master_transmit) ||
        (NULL == iic_instance->pf_iic_master_receive) ||
        (NULL ==
         ms5837_driver_instance->p_timebase_instance->pf_rtos_yield))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    status = iic_instance->pf_iic_init(iic_instance);
    if (MS5837_DRIVER_OK != status)
    {
#ifdef MS5837_DEBUG_MODE
        printf("ms5837 IIC init failed: %ld\r\n", (long)status);
#endif
        return status;
    }

    ms5837_driver_instance->reference_pressure_pa =
        MS5837_DEFAULT_PRESSURE_PA;
    ms5837_driver_instance->fluid_density_kg_m3 =
        MS5837_DEFAULT_DENSITY_KG_M3;
    ms5837_driver_instance->is_initialized = MS5837_NOT_INITIALIZED;

    status = ms5837_reset(ms5837_driver_instance);
    if (MS5837_DRIVER_OK == status)
    {
        status = ms5837_read_calibration(ms5837_driver_instance);
    }

    if (MS5837_DRIVER_OK != status)
    {
        (void)iic_instance->pf_iic_deinit(iic_instance);
#ifdef MS5837_DEBUG_MODE
        printf("ms5837 init failed: %ld\r\n", (long)status);
#endif
        return status;
    }

    ms5837_driver_instance->is_initialized = MS5837_INITIALIZED;

#ifdef MS5837_DEBUG_MODE
    printf("ms5837 init end\r\n");
#endif

    return MS5837_DRIVER_OK;
}

/**
 * @brief Deinitializes the MS5837 driver and its injected IIC interface.
 *
 * Steps:
 *  1. Clears the initialized state and cached calibration coefficients.
 *  2. Calls the injected IIC deinitialization interface.
 *
 * @param[in] ms5837_driver_instance : Pointer to the driver instance.
 *
 * @return ms5837_driver_status_t : Status of the function.
 *
 */
static ms5837_driver_status_t ms5837_deinit(
    ms5837_driver_t * const ms5837_driver_instance)
{
    uint8_t coefficient_index = 0U;
    ms5837_iic_interface_t *iic_instance = NULL;
    ms5837_driver_status_t status = MS5837_DRIVER_OK;

    if ((NULL == ms5837_driver_instance) ||
        (NULL == ms5837_driver_instance->p_iic_driver_instance))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    iic_instance = ms5837_driver_instance->p_iic_driver_instance;
    if (NULL == iic_instance->pf_iic_deinit)
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    ms5837_driver_instance->is_initialized = MS5837_NOT_INITIALIZED;
    for (coefficient_index = 0U;
         coefficient_index < MS5837_CALIBRATION_COUNT;
         coefficient_index++)
    {
        ms5837_driver_instance->calibration[coefficient_index] = 0U;
    }

    status = iic_instance->pf_iic_deinit(iic_instance);

#ifdef MS5837_DEBUG_MODE
    printf("ms5837 deinit status: %ld\r\n", (long)status);
#endif

    return status;
}

/**
 * @brief Reads the second-order compensated MS5837 temperature.
 *
 * Steps:
 *  1. Reads the raw D2 ADC value at OSR8192.
 *  2. Applies first- and second-order temperature compensation.
 *  3. Writes the temperature in units of 0.01 degrees Celsius.
 *
 * @param[in]  ms5837_driver_instance : Pointer to the driver instance.
 * @param[out] ms5837_temperature     : Pointer to the temperature output.
 *
 * @return ms5837_driver_status_t : Status of the function.
 *
 */
static ms5837_driver_status_t ms5837_get_temperature(
    ms5837_driver_t * const ms5837_driver_instance,
    int32_t * const ms5837_temperature)
{
    uint32_t raw_temperature = 0U;
    int32_t temperature = 0;
    int32_t delta_temperature = 0;
    int64_t offset_correction = 0;
    int64_t sensitivity_correction = 0;
    ms5837_driver_status_t status = MS5837_DRIVER_OK;

    if ((NULL == ms5837_driver_instance) ||
        (NULL == ms5837_temperature))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    if (MS5837_INITIALIZED != ms5837_driver_instance->is_initialized)
    {
        return MS5837_DRIVER_ERROR_RESOURCE;
    }

    status = ms5837_read_adc(
        ms5837_driver_instance,
        MS5837_CONVERT_D2_OSR8192_COMMAND,
        &raw_temperature);
    if (MS5837_DRIVER_OK != status)
    {
        return status;
    }

    status = ms5837_calculate_temperature(
        ms5837_driver_instance,
        raw_temperature,
        &temperature,
        &delta_temperature,
        &offset_correction,
        &sensitivity_correction);
    if (MS5837_DRIVER_OK != status)
    {
        return status;
    }

    *ms5837_temperature = temperature;

#ifdef MS5837_DEBUG_MODE
    printf("ms5837 D2: %lu, temperature: %ld\r\n",
           (unsigned long)raw_temperature,
           (long)temperature);
#endif

    return MS5837_DRIVER_OK;
}

/**
 * @brief Reads temperature and depth from one D1/D2 conversion pair.
 * @param[in] ms5837_driver_instance Pointer to the driver instance.
 * @param[out] ms5837_temperature Temperature in 0.01 degrees Celsius.
 * @param[out] ms5837_depth Water depth in millimetres.
 * @return MS5837 driver status.
 */
static ms5837_driver_status_t ms5837_get_temperature_depth(
    ms5837_driver_t * const ms5837_driver_instance,
    int32_t * const ms5837_temperature,
    int32_t * const ms5837_depth)
{
    uint32_t raw_pressure = 0U;
    uint32_t raw_temperature = 0U;
    int32_t temperature = 0;
    int32_t delta_temperature = 0;
    int32_t pressure_pa = 0;
    int32_t depth = 0;
    int64_t offset_correction = 0;
    int64_t sensitivity_correction = 0;
    int64_t pressure_delta = 0;
    int64_t depth_denominator = 0;
    ms5837_driver_status_t status = MS5837_DRIVER_OK;

    if ((NULL == ms5837_driver_instance) ||
        (NULL == ms5837_temperature) ||
        (NULL == ms5837_depth))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    if ((MS5837_INITIALIZED !=
         ms5837_driver_instance->is_initialized) ||
        (0U == ms5837_driver_instance->fluid_density_kg_m3))
    {
        return MS5837_DRIVER_ERROR_RESOURCE;
    }

    status = ms5837_read_adc(
        ms5837_driver_instance,
        MS5837_CONVERT_D1_OSR8192_COMMAND,
        &raw_pressure);
    if (MS5837_DRIVER_OK != status)
    {
        return status;
    }

    status = ms5837_read_adc(
        ms5837_driver_instance,
        MS5837_CONVERT_D2_OSR8192_COMMAND,
        &raw_temperature);
    if (MS5837_DRIVER_OK != status)
    {
        return status;
    }

    status = ms5837_calculate_temperature(
        ms5837_driver_instance,
        raw_temperature,
        &temperature,
        &delta_temperature,
        &offset_correction,
        &sensitivity_correction);
    if (MS5837_DRIVER_OK != status)
    {
        return status;
    }

    status = ms5837_calculate_pressure(
        ms5837_driver_instance,
        raw_pressure,
        delta_temperature,
        offset_correction,
        sensitivity_correction,
        &pressure_pa);
    if (MS5837_DRIVER_OK != status)
    {
        return status;
    }

    pressure_delta =
        (int64_t)pressure_pa -
        (int64_t)ms5837_driver_instance->reference_pressure_pa;
    depth_denominator =
        (int64_t)ms5837_driver_instance->fluid_density_kg_m3 *
        MS5837_GRAVITY_SCALED;
    depth = (int32_t)((pressure_delta *
                       MS5837_DEPTH_NUMERATOR_SCALE) /
                      depth_denominator);

    *ms5837_temperature = temperature;
    *ms5837_depth = depth;

#ifdef MS5837_DEBUG_MODE
    printf("ms5837 D1: %lu, D2: %lu\r\n",
           (unsigned long)raw_pressure,
           (unsigned long)raw_temperature);
    printf("ms5837 temperature: %ld, pressure: %ld Pa\r\n",
           (long)temperature,
           (long)pressure_pa);
    printf("ms5837 depth: %ld mm\r\n", (long)depth);
#endif

    return MS5837_DRIVER_OK;
}

/**
 * @brief Reads the second-order compensated MS5837 water depth.
 *
 * Steps:
 *  1. Reads raw D1 pressure and D2 temperature ADC values at OSR8192.
 *  2. Applies first- and second-order temperature and pressure compensation.
 *  3. Converts gauge pressure to water depth in millimetres.
 *
 * @param[in]  ms5837_driver_instance : Pointer to the driver instance.
 * @param[out] ms5837_depth           : Pointer to the depth output in mm.
 *
 * @return ms5837_driver_status_t : Status of the function.
 *
 */
static ms5837_driver_status_t ms5837_get_depth(
    ms5837_driver_t * const ms5837_driver_instance,
    int32_t * const ms5837_depth)
{
    int32_t temperature = 0;

    return ms5837_get_temperature_depth(
        ms5837_driver_instance,
        &temperature,
        ms5837_depth);
}

/**
 * @brief Instantiates and initializes an MS5837 driver instance.
 *
 * Steps:
 *  1. Adds the IIC and timebase interfaces to the driver instance.
 *  2. Mounts the private MS5837 operations on the driver instance.
 *  3. Calls the mounted initialization operation.
 *
 * @param[in] ms5837_driver_instance : Pointer to the driver instance.
 * @param[in] p_iic_driver_instance  : Pointer to the IIC interface instance.
 * @param[in] p_timebase_instance    : Pointer to the timebase instance.
 *
 * @return ms5837_driver_status_t : Status of the function.
 *
 */
ms5837_driver_status_t ms5837_inst(
    ms5837_driver_t * const ms5837_driver_instance,
    ms5837_iic_interface_t * const p_iic_driver_instance,
    ms5837_timebase_driver_t * const p_timebase_instance)
{
    ms5837_driver_status_t status = MS5837_DRIVER_OK;

#ifdef MS5837_DEBUG_MODE
    printf("ms5837 inst start\r\n");
#endif

    if ((NULL == ms5837_driver_instance) ||
        (NULL == p_iic_driver_instance) ||
        (NULL == p_timebase_instance))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    ms5837_driver_instance->p_iic_driver_instance =
        p_iic_driver_instance;
    ms5837_driver_instance->p_timebase_instance =
        p_timebase_instance;

    ms5837_driver_instance->pf_ms5837_init =
        (ms5837_driver_status_t (*)(void * const))ms5837_init;
    ms5837_driver_instance->pf_ms5837_deinit =
        (ms5837_driver_status_t (*)(void * const))ms5837_deinit;
    ms5837_driver_instance->pf_ms5837_reset =
        (ms5837_driver_status_t (*)(void * const))ms5837_reset;
    ms5837_driver_instance->pf_ms5837_get_depth =
        (ms5837_driver_status_t (*)(
            void * const,
            int32_t * const))ms5837_get_depth;
    ms5837_driver_instance->pf_ms5837_get_temperature =
        (ms5837_driver_status_t (*)(
            void * const,
            int32_t * const))ms5837_get_temperature;
    ms5837_driver_instance->pf_ms5837_get_temperature_depth =
        (ms5837_driver_status_t (*)(
            void * const,
            int32_t * const,
            int32_t * const))ms5837_get_temperature_depth;

    status = ms5837_init(ms5837_driver_instance);
    if (MS5837_DRIVER_OK != status)
    {
#ifdef MS5837_DEBUG_MODE
        printf("ms5837 inst failed: %ld\r\n", (long)status);
#endif
        return status;
    }

#ifdef MS5837_DEBUG_MODE
    printf("ms5837 inst end\r\n");
#endif

    return MS5837_DRIVER_OK;
}

//******************************** Functions ********************************//
