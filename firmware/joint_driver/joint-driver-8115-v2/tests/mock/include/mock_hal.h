#ifndef MOCK_HAL_H
#define MOCK_HAL_H

#include "stm32g4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Global Mock Peripheral Handles */
extern SPI_TypeDef       g_mock_spi_drv;
extern SPI_TypeDef       g_mock_spi_enc;
extern SPI_HandleTypeDef g_mock_hspi_drv;
extern SPI_HandleTypeDef g_mock_hspi_enc;
extern GPIO_TypeDef      g_mock_gpio_cs;
extern GPIO_TypeDef      g_mock_gpio_en;
extern TIM_HandleTypeDef g_mock_htim1;

/* Core Mock Control Functions */
void mock_hal_init(void);
void mock_hal_cleanup(void);
void mock_hal_reset(void);
struct FOC_Controller_s;
void mock_foc_init(void *foc);

/* AS5048A SPI Mock API */
void     mock_as5048a_set_angle_rad(float angle_rad);
void     mock_as5048a_set_raw_angle(uint16_t raw_counts);
uint16_t mock_as5048a_get_raw_angle(void);
void     mock_as5048a_inject_parity_error(bool enable);
void     mock_as5048a_inject_timeout(bool enable);
void     mock_as5048a_inject_error_flag(bool enable);
uint32_t mock_as5048a_get_tx_count(void);

/* DRV8353 SPI Mock API */
void     mock_drv8353_set_fault(uint16_t fault1, uint16_t fault2);
uint16_t mock_drv8353_get_reg(uint8_t regAddr);
void     mock_drv8353_set_reg(uint8_t regAddr, uint16_t val);

/* Flash Memory Mock API */
void     mock_flash_reset(void);
void     mock_flash_corrupt_checksum(void);
void     mock_flash_corrupt_magic(void);
uint8_t* mock_flash_get_buffer(void);

/* PWM & Timer Mock API */
float    mock_timer_get_duty(uint32_t channel);

/* Tick & Delay API */
void     mock_hal_set_tick(uint32_t tick);
void     mock_hal_advance_time_ms(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* MOCK_HAL_H */
