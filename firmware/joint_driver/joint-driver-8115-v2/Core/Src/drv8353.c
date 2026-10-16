/**
  ******************************************************************************
  * @file           : drv8353.c
  * @brief          : Source file for DRV8353RS Gate Driver SPI Library
  ******************************************************************************
  */

#include "drv8353.h"

/**
  * @brief  Standard Hardware SPI1 Fast Transfer for DRV8353RS (Board V2)
  * Hardware pin mapping on Board V2:
  * - SCLK: PA5 (SPI1_SCK)
  * - SDO:  PA6 (SPI1_MISO, DRV SDO -> MCU MISO)
  * - SDI:  PB5 (SPI1_MOSI, MCU MOSI -> DRV SDI)
  * - nSCS: PC6 (GPIO OUT)
  * Format: 16-bit, CPOL=0, CPHA=1 (Mode 1), MSB first.
  */
static uint16_t DRV8353_HardwareSPI_Transfer(DRV8353_t *drv, uint16_t txData)
{
    uint16_t rxData = 0;

    HAL_GPIO_WritePin(drv->cs_port, drv->cs_pin, GPIO_PIN_RESET);
    for (volatile int i = 0; i < 50; i++) { __NOP(); } // CS setup time > 50ns

    HAL_SPI_TransmitReceive(drv->hspi, (uint8_t *)&txData, (uint8_t *)&rxData, 1, 10);

    for (volatile int i = 0; i < 50; i++) { __NOP(); } // CS hold time > 50ns
    HAL_GPIO_WritePin(drv->cs_port, drv->cs_pin, GPIO_PIN_SET);
    for (volatile int i = 0; i < 200; i++) { __NOP(); } // CS minimum high time > 400ns between frames

    return rxData;
}

/**
  * @brief  Initialize DRV8353 instance
  */
HAL_StatusTypeDef DRV8353_Init(DRV8353_t *drv, SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin, GPIO_TypeDef *en_port, uint16_t en_pin)
{
    if (drv == NULL || hspi == NULL) return HAL_ERROR;

    drv->hspi = hspi;
    drv->cs_port = cs_port;
    drv->cs_pin = cs_pin;
    drv->en_port = en_port;
    drv->en_pin = en_pin;
    drv->csa_gain = DRV8353_CSA_GAIN_20V; // Default 20V/V

    // Set CS high initially
    HAL_GPIO_WritePin(drv->cs_port, drv->cs_pin, GPIO_PIN_SET);

    // Enable DRV8353 (Active High)
    DRV8353_Enable(drv);
    HAL_Delay(2); // Wait 2ms for power-up & wake-up

    // Configure default CSA gain (20V/V)
    return DRV8353_SetCSAGain(drv, drv->csa_gain);
}

/**
  * @brief  Enable DRV8353 Driver (Wake Up)
  */
void DRV8353_Enable(DRV8353_t *drv)
{
    if (drv && drv->en_port) {
        HAL_GPIO_WritePin(drv->en_port, drv->en_pin, GPIO_PIN_SET);
    }
}

/**
  * @brief  Disable DRV8353 Driver (Sleep)
  */
void DRV8353_Disable(DRV8353_t *drv)
{
    if (drv && drv->en_port) {
        HAL_GPIO_WritePin(drv->en_port, drv->en_pin, GPIO_PIN_RESET);
    }
}

/**
  * @brief  Read DRV8353 SPI Register
  */
HAL_StatusTypeDef DRV8353_ReadRegister(DRV8353_t *drv, uint8_t regAddr, uint16_t *regVal)
{
    if (drv == NULL || regVal == NULL) return HAL_ERROR;

    // SPI Read Frame format: Bit 15 = 1 (Read), Bits [14:11] = Reg Addr, Bits [10:0] = 0
    uint16_t txData = (1 << 15) | ((regAddr & 0x0F) << 11);

    uint16_t rxData = DRV8353_HardwareSPI_Transfer(drv, txData);
    *regVal = rxData & 0x07FF; // 11-bit data

    return HAL_OK;
}

/**
  * @brief  Write DRV8353 SPI Register
  */
HAL_StatusTypeDef DRV8353_WriteRegister(DRV8353_t *drv, uint8_t regAddr, uint16_t regVal)
{
    if (drv == NULL) return HAL_ERROR;

    // SPI Write Frame format: Bit 15 = 0 (Write), Bits [14:11] = Reg Addr, Bits [10:0] = Data
    uint16_t txData = ((regAddr & 0x0F) << 11) | (regVal & 0x07FF);

    DRV8353_HardwareSPI_Transfer(drv, txData);

    return HAL_OK;
}

/**
  * @brief  Set Current Sense Amplifier (CSA) Gain
  */
HAL_StatusTypeDef DRV8353_SetCSAGain(DRV8353_t *drv, DRV8353_CSA_Gain_t gain)
{
    /* Known-good CSA_CONTROL (0x0283 for 20V/V):
     * Bit 9: VREF_DIV = 1 (Bidirectional mode, VREF / 2 = 1.65V mid-rail bias)
     * Bit 8: LS_REF = 0 (SPx referenced to SNx)
     * Bits [7:6]: CSA_GAIN (0x00=5V, 0x01=10V, 0x02=20V, 0x03=40V)
     * Bits [1:0]: SEN_LVL = 1.0V OCP level (0x03) */
    uint16_t regVal = (1 << 9) | ((gain & 0x03) << 6) | 0x03;
    drv->csa_gain = gain;

    HAL_StatusTypeDef status = DRV8353_WriteRegister(drv, DRV8353_REG_CSA_CONTROL, regVal);
    HAL_Delay(1);

    // Read back to verify
    uint16_t readBack = 0;
    DRV8353_ReadRegister(drv, DRV8353_REG_CSA_CONTROL, &readBack);
    if ((readBack & 0x07FF) != (regVal & 0x07FF)) {
        DRV8353_WriteRegister(drv, DRV8353_REG_CSA_CONTROL, regVal);
    }

    return status;
}

/**
  * @brief  Read Fault Status Registers 1 & 2
  */
HAL_StatusTypeDef DRV8353_ReadFaults(DRV8353_t *drv, uint16_t *fault1, uint16_t *fault2)
{
    HAL_StatusTypeDef status1 = DRV8353_ReadRegister(drv, DRV8353_REG_FAULT_STATUS_1, fault1);
    HAL_StatusTypeDef status2 = DRV8353_ReadRegister(drv, DRV8353_REG_VGS_STATUS_2, fault2);

    if (status1 == HAL_OK && status2 == HAL_OK) {
        return HAL_OK;
    }
    return HAL_ERROR;
}
