/******************************************************************************
 * @file test_auv_state_estimator.c
 *
 * @brief Host tests for the AUV state estimator.
 *****************************************************************************/

#include "auv_state_estimator.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

#define TEST_GRAVITY_MPS2       9.80665F
#define TEST_DEG_TO_RAD         0.017453292519943295F

static bool test_near(
    const float actual,
    const float expected,
    const float tolerance)
{
    return fabsf(actual - expected) <= tolerance;
}

static void test_initialize_level(
    auv_state_estimator_t * const p_estimator,
    auv_state_estimator_input_t * const p_input,
    auv_state_estimator_output_t * const p_output)
{
    auv_state_estimator_config_t config = {0};
    uint32_t index = 0U;

    auv_state_estimator_get_default_config(&config);
    config.initial_samples = 3U;
    assert(auv_state_estimator_init(p_estimator, &config));
    p_input->acceleration_body_mps2.z = -TEST_GRAVITY_MPS2;
    p_input->magnetic_field_body.x = 1.0F;
    p_input->imu_valid = true;
    p_input->depth_valid = true;
    p_input->depth_m = 2.0F;
    p_input->depth_timestamp_ms = 1U;
    for (index = 1U; index <= 3U; index++)
    {
        p_input->imu_timestamp_ms = index * 5U;
        assert(auv_state_estimator_update(
            p_estimator, p_input, p_output));
    }
    assert(p_output->attitude_valid);
    assert(test_near(p_output->roll_deg, 0.0F, 0.01F));
    assert(test_near(p_output->pitch_deg, 0.0F, 0.01F));
    assert(test_near(p_output->yaw_deg, 0.0F, 0.01F));
}

static void test_static_level_and_depth(void)
{
    auv_state_estimator_t estimator = {0};
    auv_state_estimator_input_t input = {0};
    auv_state_estimator_output_t output = {0};
    uint32_t index = 0U;

    test_initialize_level(&estimator, &input, &output);
    for (index = 4U; index < 204U; index++)
    {
        input.imu_timestamp_ms = index * 5U;
        if (0U == (index % 10U))
        {
            input.depth_timestamp_ms++;
        }
        assert(auv_state_estimator_update(&estimator, &input, &output));
    }
    assert(output.navigation_valid);
    assert(test_near(output.depth_m, 2.0F, 0.01F));
    assert(test_near(output.vertical_velocity_mps, 0.0F, 0.01F));
    assert(test_near(output.vertical_acceleration_mps2, 0.0F, 0.01F));
    assert(test_near(output.linear_acceleration_ned_mps2.z, 0.0F, 0.01F));
}

static void test_accelerometer_corrects_roll(void)
{
    auv_state_estimator_t estimator = {0};
    auv_state_estimator_input_t input = {0};
    auv_state_estimator_output_t output = {0};
    const float roll_rad = 10.0F * TEST_DEG_TO_RAD;
    uint32_t index = 0U;

    test_initialize_level(&estimator, &input, &output);
    input.acceleration_body_mps2.y =
        -TEST_GRAVITY_MPS2 * sinf(roll_rad);
    input.acceleration_body_mps2.z =
        -TEST_GRAVITY_MPS2 * cosf(roll_rad);
    for (index = 4U; index < 404U; index++)
    {
        input.imu_timestamp_ms = index * 5U;
        assert(auv_state_estimator_update(&estimator, &input, &output));
    }
    assert(test_near(output.roll_deg, 10.0F, 1.0F));
}

static void test_magnetic_rejection_allows_yaw_integration(void)
{
    auv_state_estimator_t estimator = {0};
    auv_state_estimator_input_t input = {0};
    auv_state_estimator_output_t output = {0};
    uint32_t index = 0U;

    test_initialize_level(&estimator, &input, &output);
    input.angular_rate_body_dps.z = 90.0F;
    input.magnetic_field_body.x = 10.0F;
    for (index = 4U; index < 204U; index++)
    {
        input.imu_timestamp_ms = index * 5U;
        assert(auv_state_estimator_update(&estimator, &input, &output));
    }
    assert(0U != (output.health_flags &
                  AUV_ESTIMATOR_HEALTH_YAW_DEGRADED));
    assert(test_near(output.yaw_deg, 90.0F, 5.0F));
}

static void test_duplicate_timestamp_does_not_integrate(void)
{
    auv_state_estimator_t estimator = {0};
    auv_state_estimator_input_t input = {0};
    auv_state_estimator_output_t output = {0};
    float yaw_before = 0.0F;

    test_initialize_level(&estimator, &input, &output);
    input.angular_rate_body_dps.z = 90.0F;
    input.magnetic_field_body.x = 10.0F;
    input.imu_timestamp_ms = 20U;
    assert(auv_state_estimator_update(&estimator, &input, &output));
    yaw_before = output.yaw_deg;
    assert(auv_state_estimator_update(&estimator, &input, &output));
    assert(test_near(output.yaw_deg, yaw_before, 0.0001F));
}

int main(void)
{
    test_static_level_and_depth();
    test_accelerometer_corrects_roll();
    test_magnetic_rejection_allows_yaw_integration();
    test_duplicate_timestamp_does_not_integrate();
    puts("auv state estimator tests passed");
    return 0;
}
