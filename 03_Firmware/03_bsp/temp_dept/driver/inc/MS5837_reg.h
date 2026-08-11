/******************************************************************************
 * Copyright (C) 2026 方舟科技, Inc.(Gmbh) or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file MS5837_reg.h
 *
 * @author YA
 *
 * @brief Defines the register commands and configuration of MS5837-30BA.
 *
 * @version V1.0
 *
 *****************************************************************************/

#ifndef MS5837_REG_H
#define MS5837_REG_H

//******************************** Defines **********************************//

#ifndef OS
#define OS
#endif

//#define MS5837_DEBUG_MODE
#define HARDWARE_IIC

#define MS5837_IIC_ADDRESS                 0x76U
#define MS5837_RESET_COMMAND               0x1EU
#define MS5837_ADC_READ_COMMAND            0x00U
#define MS5837_PROM_READ_COMMAND           0xA0U
#define MS5837_CONVERT_D1_OSR8192_COMMAND  0x4AU
#define MS5837_CONVERT_D2_OSR8192_COMMAND  0x5AU

#define MS5837_PROM_WORD_COUNT             7U
#define MS5837_PROM_CRC_WORD_COUNT         8U
#define MS5837_CALIBRATION_COUNT           6U

#define MS5837_RESET_DELAY_MS              20U
#define MS5837_CONVERSION_DELAY_MS         20U
#define MS5837_IIC_TIMEOUT_MS              100U

#define MS5837_DEFAULT_PRESSURE_PA         101325L
#define MS5837_DEFAULT_DENSITY_KG_M3       1000UL
#define MS5837_GRAVITY_SCALED              980665LL
#define MS5837_DEPTH_NUMERATOR_SCALE       100000000LL

#define MS5837_NOT_INITIALIZED             0U
#define MS5837_INITIALIZED                 1U

//******************************** Defines **********************************//

#endif
