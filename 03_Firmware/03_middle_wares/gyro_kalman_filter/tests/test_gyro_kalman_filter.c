#include "gyro_kalman_filter.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

static float test_abs(const float value)
{
    return (0.0F > value) ? -value : value;
}

static void test_first_sample_and_step_response(void)
{
    gyro_kalman_filter_config_t config = {0};
    gyro_kalman_filter_t filter = {0};
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
    float previous = 0.0F;
    unsigned int index = 0U;

    gyro_kalman_filter_get_default_config(&config);
    assert(gyro_kalman_filter_init(&filter, &config));
    assert(gyro_kalman_filter_update(
        &filter, 1.0F, -2.0F, 3.0F, 0.005F, &x, &y, &z));
    assert(test_abs(x - 1.0F) < 0.0001F);
    assert(test_abs(y + 2.0F) < 0.0001F);
    assert(test_abs(z - 3.0F) < 0.0001F);

    previous = x;
    for (index = 0U; index < 100U; index++)
    {
        assert(gyro_kalman_filter_update(
            &filter, 101.0F, -2.0F, 3.0F, 0.005F, &x, &y, &z));
        assert(x >= previous);
        assert(x < 101.0F);
        previous = x;
    }
    assert(x > 100.9F);
}

static void test_yaw_is_filtered_more_strongly(void)
{
    gyro_kalman_filter_config_t config = {0};
    gyro_kalman_filter_t filter = {0};
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;

    gyro_kalman_filter_get_default_config(&config);
    assert(gyro_kalman_filter_init(&filter, &config));
    assert(gyro_kalman_filter_update(
        &filter, 0.0F, 0.0F, 0.0F, 0.005F, &x, &y, &z));
    assert(gyro_kalman_filter_update(
        &filter, 10.0F, 10.0F, 10.0F, 0.005F, &x, &y, &z));
    assert((0.0F < z) && (z < x));
    assert(test_abs(x - y) < 0.0001F);
}

static void test_reset_and_invalid_config(void)
{
    gyro_kalman_filter_config_t config = {0};
    gyro_kalman_filter_t filter = {0};
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;

    gyro_kalman_filter_get_default_config(&config);
    config.x.measurement_noise = 0.0F;
    assert(!gyro_kalman_filter_init(&filter, &config));

    gyro_kalman_filter_get_default_config(&config);
    assert(gyro_kalman_filter_init(&filter, &config));
    assert(gyro_kalman_filter_update(
        &filter, 0.0F, 0.0F, 0.0F, 0.005F, &x, &y, &z));
    assert(gyro_kalman_filter_update(
        &filter, 10.0F, 10.0F, 10.0F, 0.005F, &x, &y, &z));
    gyro_kalman_filter_reset(&filter);
    assert(gyro_kalman_filter_update(
        &filter, -4.0F, 5.0F, -6.0F, 0.005F, &x, &y, &z));
    assert(test_abs(x + 4.0F) < 0.0001F);
    assert(test_abs(y - 5.0F) < 0.0001F);
    assert(test_abs(z + 6.0F) < 0.0001F);
}

static void test_update_does_not_cross_filter_boundary(void)
{
    typedef struct
    {
        uint32_t before[8];
        gyro_kalman_filter_t filter;
        uint32_t after[8];
    } guarded_filter_t;

    guarded_filter_t guarded = {0};
    gyro_kalman_filter_config_t config = {0};
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
    unsigned int index = 0U;

    for (index = 0U; index < 8U; index++)
    {
        guarded.before[index] = 0xA55AA55AU;
        guarded.after[index] = 0x5AA55AA5U;
    }
    gyro_kalman_filter_get_default_config(&config);
    assert(gyro_kalman_filter_init(&guarded.filter, &config));

    for (index = 0U; index < 1000000U; index++)
    {
        const float input = (float)((int32_t)(index % 4001U) - 2000);
        assert(gyro_kalman_filter_update(
            &guarded.filter,
            input,
            -input * 0.5F,
            input * 0.25F,
            0.005F,
            &x,
            &y,
            &z));
    }

    for (index = 0U; index < 8U; index++)
    {
        assert(0xA55AA55AU == guarded.before[index]);
        assert(0x5AA55AA5U == guarded.after[index]);
    }
}

int main(void)
{
    test_first_sample_and_step_response();
    test_yaw_is_filtered_more_strongly();
    test_reset_and_invalid_config();
    test_update_does_not_cross_filter_boundary();
    (void)puts("gyro kalman filter tests passed");
    return 0;
}
