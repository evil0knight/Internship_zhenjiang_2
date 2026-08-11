/******************************************************************************
 * Copyright (C) 2026 方舟科技, Inc.(Gmbh) or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file MS5837_driver.h
 *
 * @author YA
 *
 * @brief Provides the driver interfaces for the MS5837-30BA.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

#ifndef MS5837_DRIVER_H
#define MS5837_DRIVER_H

//******************************** Includes *********************************//

#include "MS5837_reg.h"

#include <stdint.h>
#include <stdio.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

typedef enum
{
    MS5837_DRIVER_OK = 0,
    MS5837_DRIVER_ERROR_PARAMENTERS,
    MS5837_DRIVER_ERROR_TIMEOUT,
    MS5837_DRIVER_ERROR_RESOURCE,
    MS5837_DRIVER_ERROR_NOMEMORY,
    MS5837_DRIVER_ERROR_ISR,
    MS5837_DRIVER_ERROR_RESERVED = 0x7FFFFFFF
} ms5837_driver_status_t;

//******************************** Defines **********************************//

//******************************** Declaring ********************************//

typedef struct ms5837_iic_interface_t ms5837_iic_interface_t;

struct ms5837_iic_interface_t
{
    void *p_iic_handle;

    ms5837_driver_status_t (*pf_iic_init)(
        ms5837_iic_interface_t * const iic_instance);
    ms5837_driver_status_t (*pf_iic_deinit)(
        ms5837_iic_interface_t * const iic_instance);
    ms5837_driver_status_t (*pf_iic_master_transmit)(
                                 ms5837_iic_interface_t * const iic_instance,
                                                const uint16_t slave_address,
                                                  const uint8_t * const data,
                                                    const uint16_t data_size,
                                                   const uint32_t timeout_ms);
    ms5837_driver_status_t (*pf_iic_master_receive)(
                                 ms5837_iic_interface_t * const iic_instance,
                                                const uint16_t slave_address,
                                                        uint8_t * const data,
                                                    const uint16_t data_size,
                                                   const uint32_t timeout_ms);

};

typedef struct ms5837_timebase_driver_t
{
    uint32_t (*pf_get_tick_count)(void * const timebase_handle);
#ifdef OS
    void (*pf_rtos_yield)(const uint32_t delay_ms);
#endif
} ms5837_timebase_driver_t;

typedef struct ms5837_driver_t
{
    ms5837_iic_interface_t *p_iic_driver_instance;
    ms5837_timebase_driver_t *p_timebase_instance;

    uint16_t calibration[MS5837_CALIBRATION_COUNT];
    int32_t reference_pressure_pa;
    uint32_t fluid_density_kg_m3;
    uint8_t is_initialized;

    ms5837_driver_status_t (*pf_ms5837_init)(void * const instance);
    ms5837_driver_status_t (*pf_ms5837_deinit)(void * const instance);
    ms5837_driver_status_t (*pf_ms5837_reset)(void * const instance);
    ms5837_driver_status_t (*pf_ms5837_get_depth)(
                                        void * const instance,
                                        int32_t * const ms5837_depth);
    ms5837_driver_status_t (*pf_ms5837_get_temperature)(
                                        void * const instance,
                                        int32_t * const ms5837_temperature);
    ms5837_driver_status_t (*pf_ms5837_get_temperature_depth)(
                                        void * const instance,
                                        int32_t * const ms5837_temperature,
                                        int32_t * const ms5837_depth);
} ms5837_driver_t;

ms5837_driver_status_t ms5837_inst(
    ms5837_driver_t             * const ms5837_driver_instance,
    ms5837_iic_interface_t      * const p_iic_driver_instance,
    ms5837_timebase_driver_t    * const p_timebase_instance);

//******************************** Declaring ********************************//

#endif
