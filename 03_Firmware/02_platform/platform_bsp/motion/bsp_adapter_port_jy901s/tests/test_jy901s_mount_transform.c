/******************************************************************************
 * @file test_jy901s_mount_transform.c
 *
 * @brief Verifies the fixed JY901S sensor-to-body mounting transform.
 *****************************************************************************/

//******************************** Includes *********************************//

#include "jy901s_mount_transform.h"

#include <assert.h>
#include <stddef.h>
#include <stdio.h>

//******************************** Includes *********************************//

//******************************** Functions ********************************//

/**
 * @brief Run all JY901S mounting-transform unit tests.
 * @return Zero when every assertion passes.
 */
int main(void)
{
    const jy901s_sample_t sensor =
    {
        1.0F, 2.0F, 3.0F,
        4.0F, 5.0F, 6.0F,
        7.0F, 8.0F, 9.0F,
        10.0F, 11.0F, 12.0F,
        13.0F, 14.0F, 15.0F
    };
    jy901s_sample_t body = {0};

    assert(!jy901s_mount_transform_sample(NULL, &body));
    assert(!jy901s_mount_transform_sample(&sensor, NULL));
    assert(jy901s_mount_transform_sample(&sensor, &body));
    assert((2.0F == body.acc_x) &&
           (1.0F == body.acc_y) &&
           (-3.0F == body.acc_z));
    assert((5.0F == body.gyro_x) &&
           (4.0F == body.gyro_y) &&
           (-6.0F == body.gyro_z));
    assert((8.0F == body.mag_x) &&
           (7.0F == body.mag_y) &&
           (-9.0F == body.mag_z));
    assert((11.0F == body.roll) &&
           (10.0F == body.pitch) &&
           (-12.0F == body.yaw));
    assert((14.0F == body.raw_gyro_x) &&
           (13.0F == body.raw_gyro_y) &&
           (-15.0F == body.raw_gyro_z));

    puts("jy901s mount transform tests passed");
    return 0;
}

//******************************** Functions ********************************//
