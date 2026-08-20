#include "bsp_motor_driver.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

static uint16_t g_compare = 0U;

static motor_status_t test_pwm_start(void *p_handle, uint32_t channel)
{
    (void)p_handle;
    (void)channel;
    return MOTOR_OK;
}

static motor_status_t test_pwm_stop(void *p_handle, uint32_t channel)
{
    (void)p_handle;
    (void)channel;
    return MOTOR_OK;
}

static motor_status_t test_pwm_set_compare(
    void *p_handle,
    uint32_t channel,
    uint16_t compare)
{
    (void)p_handle;
    (void)channel;
    g_compare = compare;
    return MOTOR_OK;
}

static void test_set_speed(bsp_motor_driver_t *p_driver, int16_t speed,
                           uint16_t expected_compare)
{
    assert(MOTOR_OK == motor_driver_set_speed(p_driver, speed));
    assert(expected_compare == g_compare);
}

int main(void)
{
    uint32_t fake_handle = 0U;
    motor_pwm_interface_t interface = {
        test_pwm_start,
        test_pwm_stop,
        test_pwm_set_compare
    };
    bsp_motor_driver_t driver = {0};

    assert(MOTOR_OK == motor_driver_inst(
        &driver, &fake_handle, 1U, &interface));
    assert(MOTOR_OK == motor_driver_init(&driver));

    test_set_speed(&driver, 55, 1500U);
    assert(0 == driver.output_direction);
    test_set_speed(&driver, 56, 1532U);
    assert(1 == driver.output_direction);
    test_set_speed(&driver, 20, 1532U);
    assert(1 == driver.output_direction);
    test_set_speed(&driver, 19, 1500U);
    assert(0 == driver.output_direction);

    test_set_speed(&driver, -55, 1500U);
    assert(0 == driver.output_direction);
    test_set_speed(&driver, -56, 1468U);
    assert(-1 == driver.output_direction);
    test_set_speed(&driver, -20, 1468U);
    assert(-1 == driver.output_direction);
    test_set_speed(&driver, -19, 1500U);
    assert(0 == driver.output_direction);

    test_set_speed(&driver, 56, 1532U);
    test_set_speed(&driver, -55, 1500U);
    assert(0 == driver.output_direction);
    test_set_speed(&driver, -56, 1468U);
    test_set_speed(&driver, 56, 1532U);
    assert(1 == driver.output_direction);

    test_set_speed(&driver, -500, 1250U);
    test_set_speed(&driver, 500, 1750U);
    test_set_speed(&driver, -1000, 1000U);
    test_set_speed(&driver, 1000, 2000U);
    assert(MOTOR_OK == motor_driver_stop(&driver));
    assert(0 == driver.output_direction);
    assert(1500U == g_compare);
    return 0;
}
