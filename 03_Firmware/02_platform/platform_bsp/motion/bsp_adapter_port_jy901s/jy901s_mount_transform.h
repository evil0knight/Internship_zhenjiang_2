/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file jy901s_mount_transform.h
 *
 * @brief Declares the fixed JY901S sensor-to-body mounting transform.
 *
 *****************************************************************************/

#ifndef JY901S_MOUNT_TRANSFORM_H
#define JY901S_MOUNT_TRANSFORM_H

//******************************** Includes *********************************//

#include "jy901s_driver.h"

#include <stdbool.h>

//******************************** Includes *********************************//

//******************************** Declaring ********************************//

/**
 * @brief Convert one native JY901S sample to the AUV FRD body frame.
 * @param[in] p_sensor Native sensor-frame sample.
 * @param[out] p_body FRD body-frame sample.
 * @return true when the sample was converted.
 */
bool jy901s_mount_transform_sample(
    const jy901s_sample_t *p_sensor,
    jy901s_sample_t *p_body);

//******************************** Declaring ********************************//

#endif /* JY901S_MOUNT_TRANSFORM_H */
