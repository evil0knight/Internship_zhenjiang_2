#ifndef __I2C_TEST_H__
#define __I2C_TEST_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef enum
{
  I2C_TEST_DEVICE_NOT_FOUND = 0,
  I2C_TEST_DEVICE_OK = 1,
  I2C_TEST_DEVICE_ERROR = 2
} i2c_test_device_status_t;

typedef struct
{
  uint32_t cycle_count;
  uint32_t detected_bitmap[4];
  uint32_t initial_hal_state;
  uint32_t initial_hal_error;
  uint32_t final_hal_state;
  uint32_t final_hal_error;
  uint32_t ms5837_error;
  uint32_t ms5837_sr1;
  uint32_t ms5837_sr2;
  uint32_t cr1;
  uint32_t sr1;
  uint32_t sr2;
  uint16_t jy901s_rrate;
  uint16_t ms5837_prom_c1;
  uint8_t detected_count;
  uint8_t scl_before;
  uint8_t sda_before;
  uint8_t scl_after;
  uint8_t sda_after;
  uint8_t recovery_attempted;
  uint8_t recovery_succeeded;
  uint8_t recovery_clock_pulses;
  uint8_t jy901s_status;
  uint8_t ms5837_status;
  uint8_t ms5837_failed_step;
  uint8_t ms5837_reset_hal_status;
  uint8_t ms5837_prom_tx_hal_status;
  uint8_t ms5837_prom_rx_hal_status;
} i2c_test_result_t;

extern volatile i2c_test_result_t g_i2c_test_result;

void i2c_test_init(void);
void i2c_test_run_once(void);

#ifdef __cplusplus
}
#endif

#endif /* __I2C_TEST_H__ */
