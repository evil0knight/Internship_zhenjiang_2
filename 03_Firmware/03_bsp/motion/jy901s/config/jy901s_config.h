/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file jy901s_config.h
 *
 * @brief Defines the JY901S runtime configuration.
 *
 *****************************************************************************/

#ifndef JY901S_CONFIG_H
#define JY901S_CONFIG_H

#include "REG.h"

//#define JY901S_DEBUG_MODE

#define JY901S_I2C_ADDRESS                 0x50U
#define JY901S_SAMPLE_PERIOD_MS            5U
#define JY901S_INIT_RETRY_MS                100U
#define JY901S_I2C_TIMEOUT_MS              5U
#define JY901S_OUTPUT_RATE                 RRATE_200HZ
#define JY901S_READ_REGISTER_COUNT         12U
#define JY901S_MAX_CONSECUTIVE_ERRORS      3U
#define JY901S_RECOVERY_RETRY_MS            100U
#define JY901S_DEBUG_SAMPLE_INTERVAL_MS    200U
#define JY901S_DEBUG_ERROR_INTERVAL_MS     1000U

#endif
