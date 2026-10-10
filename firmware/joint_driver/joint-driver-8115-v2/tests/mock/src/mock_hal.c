#include "mock_hal.h"
#include "foc_control.h"
#include <sys/mman.h>
#include <unistd.h>
#include <stdio.h>
#include <string.h>

void mock_foc_init(void *foc_ptr) {
    if (!foc_ptr) return;
    FOC_Controller_t *foc = (FOC_Controller_t*)foc_ptr;
    memset(foc, 0, sizeof(FOC_Controller_t));
    FOC_Control_Init(foc, &g_mock_hspi_drv, &g_mock_hspi_enc);
    AS5048A_Init(&foc->encoder, &g_mock_hspi_enc, &g_mock_gpio_cs, 1);
    DRV8353_Init(&foc->drv8353, &g_mock_hspi_drv, &g_mock_gpio_cs, 1, &g_mock_gpio_en, 2);
    foc->calibrated_offsets = true;
    foc->aligned = true;
    foc->zero_electric_angle = 0.0f;
    foc->motor.m_state = MC_STATE_RUNNING;
    for (int i = 0; i < 30; i++) {
        FOC_Control_Current_ISR(foc, 0.0f, 0.0f, 36.0f, 25.0f, 0.000100f);
    }
}

/* Global Peripheral Handles */
SPI_TypeDef       g_mock_spi_drv;
SPI_TypeDef       g_mock_spi_enc;
SPI_HandleTypeDef g_mock_hspi_drv = { &g_mock_spi_drv, HAL_SPI_STATE_READY };
SPI_HandleTypeDef g_mock_hspi_enc = { &g_mock_spi_enc, HAL_SPI_STATE_READY };
GPIO_TypeDef      g_mock_gpio_cs;
GPIO_TypeDef      g_mock_gpio_en;
TIM_HandleTypeDef g_mock_htim1 = { { 1000 } };

/* Internal Mock State */
static uint32_t s_mock_tick = 0;
static uint32_t s_tim_compare[4] = { 500, 500, 500, 500 };

/* AS5048A State */
static uint16_t s_as5048a_raw_angle = 0;
static bool     s_as5048a_parity_err = false;
static bool     s_as5048a_timeout = false;
static bool     s_as5048a_err_flag = false;
static uint32_t s_as5048a_tx_count = 0;

/* DRV8353 State */
static uint16_t s_drv8353_regs[8] = { 0 };

/* Flash State */
#define ENCODER_CAL_FLASH_ADDR 0x0807F800UL
static uint8_t *s_flash_page_ptr = NULL;
static uint8_t  s_flash_fallback_buf[4096];

static uint16_t calculate_even_parity(uint16_t value) {
    uint8_t count = 0;
    uint16_t temp = value & 0x7FFF;
    while (temp) {
        count += temp & 1;
        temp >>= 1;
    }
    return (count % 2 != 0) ? (1 << 15) : 0;
}

void mock_hal_init(void) {
    /* Map Flash Page 127 at fixed physical address 0x0807F000UL */
    void *mapped = mmap((void*)0x0807F000UL, 8192,
                        PROT_READ | PROT_WRITE,
                        MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED,
                        -1, 0);
    if (mapped == (void*)0x0807F000UL) {
        s_flash_page_ptr = (uint8_t*)0x0807F800UL;
    } else {
        s_flash_page_ptr = s_flash_fallback_buf;
    }
    mock_flash_reset();
    mock_hal_reset();
}

void mock_hal_cleanup(void) {
    if (s_flash_page_ptr == (uint8_t*)0x0807F800UL) {
        munmap((void*)0x0807F000UL, 8192);
        s_flash_page_ptr = NULL;
    }
}

void mock_hal_reset(void) {
    s_mock_tick = 0;
    s_as5048a_raw_angle = 0;
    s_as5048a_parity_err = false;
    s_as5048a_timeout = false;
    s_as5048a_err_flag = false;
    s_as5048a_tx_count = 0;

    memset(&g_mock_spi_drv, 0, sizeof(g_mock_spi_drv));
    memset(&g_mock_spi_enc, 0, sizeof(g_mock_spi_enc));
    g_mock_spi_drv.SR = (1U << 1);
    g_mock_spi_enc.SR = (1U << 0) | (1U << 1);

    memset(s_drv8353_regs, 0, sizeof(s_drv8353_regs));
    s_tim_compare[0] = 500;
    s_tim_compare[1] = 500;
    s_tim_compare[2] = 500;
    s_tim_compare[3] = 500;
}

/* AS5048A Mock Control */
void mock_as5048a_set_angle_rad(float angle_rad) {
    while (angle_rad < 0.0f) angle_rad += 2.0f * (float)M_PI;
    while (angle_rad >= 2.0f * (float)M_PI) angle_rad -= 2.0f * (float)M_PI;
    uint32_t counts = (uint32_t)roundf((angle_rad / (2.0f * (float)M_PI)) * 16384.0f);
    if (counts >= 16384) counts = 0;
    s_as5048a_raw_angle = (uint16_t)counts;
}

void mock_as5048a_set_raw_angle(uint16_t raw_counts) {
    s_as5048a_raw_angle = raw_counts & 0x3FFF;
}

uint16_t mock_as5048a_get_raw_angle(void) {
    return s_as5048a_raw_angle;
}

void mock_as5048a_inject_parity_error(bool enable) {
    s_as5048a_parity_err = enable;
}

void mock_as5048a_inject_timeout(bool enable) {
    s_as5048a_timeout = enable;
}

void mock_as5048a_inject_error_flag(bool enable) {
    s_as5048a_err_flag = enable;
}

uint32_t mock_as5048a_get_tx_count(void) {
    return s_as5048a_tx_count;
}

static bool s_spi_tx_ready = false;

uint32_t mock_spi_txe_check(SPI_TypeDef *spi) {
    if (spi == &g_mock_spi_enc) {
        s_spi_tx_ready = true;
        return (1U << 1);
    }
    return (spi != NULL) ? (spi->SR | (1U << 1)) : (1U << 1);
}

uint32_t mock_spi_rxne_check(SPI_TypeDef *spi) {
    if (spi == &g_mock_spi_enc) {
        if (!s_spi_tx_ready) {
            return 0U; // Drain loop terminates immediately
        }
        s_spi_tx_ready = false;
        if (s_as5048a_timeout) {
            return 0U; // Trigger timeout loop
        }
        s_as5048a_tx_count++;
        uint16_t resp = s_as5048a_raw_angle & 0x3FFF;
        if (s_as5048a_err_flag) {
            resp |= (1 << 14); // Bit 14 error flag
        }
        uint16_t parity = calculate_even_parity(resp);
        if (s_as5048a_parity_err) {
            parity ^= (1 << 15);
        }
        resp |= parity;
        spi->DR = resp;
        return (1U << 0);
    }
    return (spi != NULL) ? (spi->SR | 0x01U) : 0x01U;
}

/* DRV8353 Mock Control */
void mock_drv8353_set_fault(uint16_t fault1, uint16_t fault2) {
    s_drv8353_regs[0] = fault1 & 0x07FF;
    s_drv8353_regs[1] = fault2 & 0x07FF;
}

uint16_t mock_drv8353_get_reg(uint8_t regAddr) {
    if (regAddr < 8) return s_drv8353_regs[regAddr];
    return 0;
}

void mock_drv8353_set_reg(uint8_t regAddr, uint16_t val) {
    if (regAddr < 8) s_drv8353_regs[regAddr] = val & 0x07FF;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, uint8_t *pTxData, uint8_t *pRxData, uint16_t Size, uint32_t Timeout) {
    (void)Timeout;
    if (!hspi || !pTxData || !pRxData) return HAL_ERROR;
    if (hspi == &g_mock_hspi_drv && Size >= 2) {
        uint16_t tx = *(uint16_t*)pTxData;
        uint8_t isRead = (tx >> 15) & 1;
        uint8_t reg = (tx >> 11) & 0x0F;
        uint16_t val = tx & 0x07FF;

        uint16_t rx = 0;
        if (isRead) {
            rx = mock_drv8353_get_reg(reg);
        } else {
            mock_drv8353_set_reg(reg, val);
            rx = val;
        }
        *(uint16_t*)pRxData = rx;
        return HAL_OK;
    }
    return HAL_OK;
}

/* Flash Memory Mock */
void mock_flash_reset(void) {
    if (s_flash_page_ptr) {
        memset(s_flash_page_ptr, 0xFF, FLASH_PAGE_SIZE);
    }
}

void mock_flash_corrupt_checksum(void) {
    if (s_flash_page_ptr) {
        /* Invert checksum bytes in encoder_cal_record_t */
        uint32_t *chk = (uint32_t*)(s_flash_page_ptr + 272);
        *chk ^= 0xFFFFFFFFU;
    }
}

void mock_flash_corrupt_magic(void) {
    if (s_flash_page_ptr) {
        uint32_t *magic = (uint32_t*)s_flash_page_ptr;
        *magic = 0xDEADBEEFUL;
    }
}

uint8_t* mock_flash_get_buffer(void) {
    return s_flash_page_ptr;
}

HAL_StatusTypeDef HAL_FLASH_Unlock(void) {
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *pEraseInit, uint32_t *PageError) {
    (void)pEraseInit;
    if (PageError) *PageError = 0xFFFFFFFFU;
    mock_flash_reset();
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FLASH_Program(uint32_t TypeProgram, uint32_t Address, uint64_t Data) {
    (void)TypeProgram;
    if (s_flash_page_ptr) {
        uint32_t offset = Address - ENCODER_CAL_FLASH_ADDR;
        if (offset + sizeof(uint64_t) <= FLASH_PAGE_SIZE) {
            memcpy(s_flash_page_ptr + offset, &Data, sizeof(uint64_t));
            return HAL_OK;
        }
    }
    return HAL_ERROR;
}

HAL_StatusTypeDef HAL_FLASH_Lock(void) {
    return HAL_OK;
}

/* Timer and Duty Cycle Mock */
void __HAL_TIM_SET_COMPARE(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t compare) {
    (void)htim;
    if (channel >= 1 && channel <= 4) {
        s_tim_compare[channel - 1] = compare;
    }
}

uint32_t __HAL_TIM_GET_COMPARE(TIM_HandleTypeDef *htim, uint32_t channel) {
    (void)htim;
    if (channel >= 1 && channel <= 4) {
        return s_tim_compare[channel - 1];
    }
    return 0;
}

float mock_timer_get_duty(uint32_t channel) {
    if (channel >= 1 && channel <= 4 && g_mock_htim1.Init.Period > 0) {
        return (float)s_tim_compare[channel - 1] / (float)g_mock_htim1.Init.Period;
    }
    return 0.5f;
}

/* GPIO and Timing API */
void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState) {
    (void)GPIOx; (void)GPIO_Pin; (void)PinState;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin) {
    (void)GPIOx; (void)GPIO_Pin;
    return GPIO_PIN_SET;
}

void HAL_Delay(uint32_t Delay) {
    s_mock_tick += Delay;
}

uint32_t HAL_GetTick(void) {
    return s_mock_tick;
}

void mock_hal_set_tick(uint32_t tick) {
    s_mock_tick = tick;
}

void mock_hal_advance_time_ms(uint32_t ms) {
    s_mock_tick += ms;
}
