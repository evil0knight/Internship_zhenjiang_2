#include "i2c_test.h"

#include "i2c.h"

#include <stdio.h>

#define I2C_TEST_FIRST_ADDRESS       0x08U
#define I2C_TEST_LAST_ADDRESS        0x77U
#define I2C_TEST_JY901S_ADDRESS      0x50U
#define I2C_TEST_JY901S_RRATE        0x03U
#define I2C_TEST_MS5837_ADDRESS      0x76U
#define I2C_TEST_MS5837_RESET        0x1EU
#define I2C_TEST_MS5837_PROM_C1      0xA2U
#define I2C_TEST_PROBE_TIMEOUT_MS    5U
#define I2C_TEST_TRANSFER_TIMEOUT_MS 50U
#define I2C_TEST_HAL_NOT_RUN         0xFFU
#define I2C_TEST_MS_STEP_NONE        0U
#define I2C_TEST_MS_STEP_RESET       1U
#define I2C_TEST_MS_STEP_PROM_CMD    2U
#define I2C_TEST_MS_STEP_PROM_READ   3U

volatile i2c_test_result_t g_i2c_test_result;

static uint8_t i2c_test_pin_level(const uint16_t pin)
{
  return (HAL_GPIO_ReadPin(GPIOB, pin) == GPIO_PIN_SET) ? 1U : 0U;
}

static void i2c_test_set_address_found(const uint8_t address)
{
  g_i2c_test_result.detected_bitmap[address >> 5U] |=
      (uint32_t)1U << (address & 0x1FU);
  g_i2c_test_result.detected_count++;
}

static uint8_t i2c_test_address_found(const uint8_t address)
{
  return ((g_i2c_test_result.detected_bitmap[address >> 5U] &
           ((uint32_t)1U << (address & 0x1FU))) != 0U) ? 1U : 0U;
}

static uint8_t i2c_test_recover_bus(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint8_t pulse_count = 0U;

  g_i2c_test_result.recovery_attempted = 1U;
  (void)HAL_I2C_DeInit(&hi2c1);

  __HAL_RCC_GPIOB_CLK_ENABLE();
  gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &gpio);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
  HAL_Delay(1U);

  while ((i2c_test_pin_level(GPIO_PIN_7) == 0U) && (pulse_count < 9U))
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_Delay(1U);
    pulse_count++;
  }

  /* Generate a STOP condition before restoring the I2C alternate function. */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
  HAL_Delay(1U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
  HAL_Delay(1U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  HAL_Delay(1U);

  g_i2c_test_result.recovery_clock_pulses = pulse_count;
  HAL_GPIO_DeInit(GPIOB, GPIO_PIN_6 | GPIO_PIN_7);
  MX_I2C1_Init();
  HAL_Delay(1U);

  if ((i2c_test_pin_level(GPIO_PIN_6) != 0U) &&
      (i2c_test_pin_level(GPIO_PIN_7) != 0U) &&
      ((I2C1->SR2 & I2C_SR2_BUSY) == 0U))
  {
    g_i2c_test_result.recovery_succeeded = 1U;
    return 1U;
  }

  return 0U;
}

static void i2c_test_read_jy901s(void)
{
  uint8_t data[2] = {0U};

  if (i2c_test_address_found(I2C_TEST_JY901S_ADDRESS) == 0U)
  {
    g_i2c_test_result.jy901s_status = I2C_TEST_DEVICE_NOT_FOUND;
    return;
  }

  if (HAL_I2C_Mem_Read(&hi2c1,
                       (uint16_t)(I2C_TEST_JY901S_ADDRESS << 1U),
                       I2C_TEST_JY901S_RRATE,
                       I2C_MEMADD_SIZE_8BIT,
                       data,
                       sizeof(data),
                       I2C_TEST_TRANSFER_TIMEOUT_MS) == HAL_OK)
  {
    g_i2c_test_result.jy901s_rrate =
        (uint16_t)(((uint16_t)data[1] << 8U) | data[0]);
    g_i2c_test_result.jy901s_status = I2C_TEST_DEVICE_OK;
  }
  else
  {
    g_i2c_test_result.jy901s_status = I2C_TEST_DEVICE_ERROR;
  }
}

static void i2c_test_read_ms5837(void)
{
  uint8_t command = I2C_TEST_MS5837_RESET;
  uint8_t data[2] = {0U};
  HAL_StatusTypeDef hal_status;

  g_i2c_test_result.ms5837_failed_step = I2C_TEST_MS_STEP_NONE;
  g_i2c_test_result.ms5837_reset_hal_status = I2C_TEST_HAL_NOT_RUN;
  g_i2c_test_result.ms5837_prom_tx_hal_status = I2C_TEST_HAL_NOT_RUN;
  g_i2c_test_result.ms5837_prom_rx_hal_status = I2C_TEST_HAL_NOT_RUN;

  if (i2c_test_address_found(I2C_TEST_MS5837_ADDRESS) == 0U)
  {
    g_i2c_test_result.ms5837_status = I2C_TEST_DEVICE_NOT_FOUND;
    return;
  }

  hal_status = HAL_I2C_Master_Transmit(
      &hi2c1,
      (uint16_t)(I2C_TEST_MS5837_ADDRESS << 1U),
      &command,
      1U,
      I2C_TEST_TRANSFER_TIMEOUT_MS);
  g_i2c_test_result.ms5837_reset_hal_status = (uint8_t)hal_status;
  if (hal_status != HAL_OK)
  {
    g_i2c_test_result.ms5837_status = I2C_TEST_DEVICE_ERROR;
    g_i2c_test_result.ms5837_failed_step = I2C_TEST_MS_STEP_RESET;
    g_i2c_test_result.ms5837_error = HAL_I2C_GetError(&hi2c1);
    g_i2c_test_result.ms5837_sr1 = I2C1->SR1;
    g_i2c_test_result.ms5837_sr2 = I2C1->SR2;
    return;
  }

  HAL_Delay(20U);
  command = I2C_TEST_MS5837_PROM_C1;
  hal_status = HAL_I2C_Master_Transmit(
      &hi2c1,
      (uint16_t)(I2C_TEST_MS5837_ADDRESS << 1U),
      &command,
      1U,
      I2C_TEST_TRANSFER_TIMEOUT_MS);
  g_i2c_test_result.ms5837_prom_tx_hal_status = (uint8_t)hal_status;
  if (hal_status != HAL_OK)
  {
    g_i2c_test_result.ms5837_status = I2C_TEST_DEVICE_ERROR;
    g_i2c_test_result.ms5837_failed_step = I2C_TEST_MS_STEP_PROM_CMD;
    g_i2c_test_result.ms5837_error = HAL_I2C_GetError(&hi2c1);
    g_i2c_test_result.ms5837_sr1 = I2C1->SR1;
    g_i2c_test_result.ms5837_sr2 = I2C1->SR2;
    return;
  }

  hal_status = HAL_I2C_Master_Receive(
      &hi2c1,
      (uint16_t)(I2C_TEST_MS5837_ADDRESS << 1U),
      data,
      sizeof(data),
      I2C_TEST_TRANSFER_TIMEOUT_MS);
  g_i2c_test_result.ms5837_prom_rx_hal_status = (uint8_t)hal_status;
  if (hal_status != HAL_OK)
  {
    g_i2c_test_result.ms5837_status = I2C_TEST_DEVICE_ERROR;
    g_i2c_test_result.ms5837_failed_step = I2C_TEST_MS_STEP_PROM_READ;
    g_i2c_test_result.ms5837_error = HAL_I2C_GetError(&hi2c1);
    g_i2c_test_result.ms5837_sr1 = I2C1->SR1;
    g_i2c_test_result.ms5837_sr2 = I2C1->SR2;
    return;
  }

  g_i2c_test_result.ms5837_prom_c1 =
      (uint16_t)(((uint16_t)data[0] << 8U) | data[1]);
  g_i2c_test_result.ms5837_status = I2C_TEST_DEVICE_OK;
}

static void i2c_test_print_report(void)
{
  uint8_t address;

  printf("\r\n[I2C] cycle=%lu before:SCL=%u SDA=%u recovery=%u/%u pulses=%u\r\n",
         (unsigned long)g_i2c_test_result.cycle_count,
         (unsigned int)g_i2c_test_result.scl_before,
         (unsigned int)g_i2c_test_result.sda_before,
         (unsigned int)g_i2c_test_result.recovery_attempted,
         (unsigned int)g_i2c_test_result.recovery_succeeded,
         (unsigned int)g_i2c_test_result.recovery_clock_pulses);
  printf("[I2C] found(%u):",
         (unsigned int)g_i2c_test_result.detected_count);
  for (address = I2C_TEST_FIRST_ADDRESS;
       address <= I2C_TEST_LAST_ADDRESS;
       address++)
  {
    if (i2c_test_address_found(address) != 0U)
    {
      printf(" 0x%02X", (unsigned int)address);
    }
  }
  printf("\r\n");
  printf("[I2C] JY901S status=%u RRATE=0x%04X; MS5837 status=%u C1=0x%04X\r\n",
         (unsigned int)g_i2c_test_result.jy901s_status,
         (unsigned int)g_i2c_test_result.jy901s_rrate,
         (unsigned int)g_i2c_test_result.ms5837_status,
         (unsigned int)g_i2c_test_result.ms5837_prom_c1);
  printf("[MS5837] failed_step=%u HAL(reset/cmd/read)=%u/%u/%u error=0x%08lX SR1=0x%04lX SR2=0x%04lX\r\n",
         (unsigned int)g_i2c_test_result.ms5837_failed_step,
         (unsigned int)g_i2c_test_result.ms5837_reset_hal_status,
         (unsigned int)g_i2c_test_result.ms5837_prom_tx_hal_status,
         (unsigned int)g_i2c_test_result.ms5837_prom_rx_hal_status,
         (unsigned long)g_i2c_test_result.ms5837_error,
         (unsigned long)g_i2c_test_result.ms5837_sr1,
         (unsigned long)g_i2c_test_result.ms5837_sr2);
  printf("[I2C] after:SCL=%u SDA=%u state=0x%lX error=0x%08lX CR1=0x%04lX SR1=0x%04lX SR2=0x%04lX\r\n",
         (unsigned int)g_i2c_test_result.scl_after,
         (unsigned int)g_i2c_test_result.sda_after,
         (unsigned long)g_i2c_test_result.final_hal_state,
         (unsigned long)g_i2c_test_result.final_hal_error,
         (unsigned long)g_i2c_test_result.cr1,
         (unsigned long)g_i2c_test_result.sr1,
         (unsigned long)g_i2c_test_result.sr2);
}

void i2c_test_init(void)
{
  i2c_test_result_t empty_result = {0};

  g_i2c_test_result = empty_result;
  printf("\r\nStandalone I2C diagnostic: PB6=SCL PB7=SDA, 100 kHz\r\n");
  printf("Watch variable: g_i2c_test_result\r\n");
}

void i2c_test_run_once(void)
{
  uint8_t address;
  uint32_t cycle = g_i2c_test_result.cycle_count + 1U;
  i2c_test_result_t empty_result = {0};

  g_i2c_test_result = empty_result;
  g_i2c_test_result.cycle_count = cycle;
  g_i2c_test_result.scl_before = i2c_test_pin_level(GPIO_PIN_6);
  g_i2c_test_result.sda_before = i2c_test_pin_level(GPIO_PIN_7);
  g_i2c_test_result.initial_hal_state = (uint32_t)HAL_I2C_GetState(&hi2c1);
  g_i2c_test_result.initial_hal_error = HAL_I2C_GetError(&hi2c1);

  if ((g_i2c_test_result.scl_before == 0U) ||
      (g_i2c_test_result.sda_before == 0U) ||
      ((I2C1->SR2 & I2C_SR2_BUSY) != 0U))
  {
    (void)i2c_test_recover_bus();
  }

  for (address = I2C_TEST_FIRST_ADDRESS;
       address <= I2C_TEST_LAST_ADDRESS;
       address++)
  {
    if (HAL_I2C_IsDeviceReady(&hi2c1,
                              (uint16_t)(address << 1U),
                              1U,
                              I2C_TEST_PROBE_TIMEOUT_MS) == HAL_OK)
    {
      i2c_test_set_address_found(address);
    }
  }

  /* Let the final probe STOP complete before starting a real transaction. */
  HAL_Delay(2U);
  if ((I2C1->SR2 & I2C_SR2_BUSY) != 0U)
  {
    (void)i2c_test_recover_bus();
  }

  i2c_test_read_jy901s();
  i2c_test_read_ms5837();

  if ((I2C1->SR2 & I2C_SR2_BUSY) != 0U)
  {
    (void)i2c_test_recover_bus();
  }

  g_i2c_test_result.scl_after = i2c_test_pin_level(GPIO_PIN_6);
  g_i2c_test_result.sda_after = i2c_test_pin_level(GPIO_PIN_7);
  g_i2c_test_result.final_hal_state = (uint32_t)HAL_I2C_GetState(&hi2c1);
  g_i2c_test_result.final_hal_error = HAL_I2C_GetError(&hi2c1);
  g_i2c_test_result.cr1 = I2C1->CR1;
  g_i2c_test_result.sr1 = I2C1->SR1;
  g_i2c_test_result.sr2 = I2C1->SR2;
  i2c_test_print_report();
}
