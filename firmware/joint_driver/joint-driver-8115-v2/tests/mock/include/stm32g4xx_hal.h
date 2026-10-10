#ifndef STM32G4XX_HAL_H
#define STM32G4XX_HAL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <math.h>
#include <string.h>

/* CMSIS Core IO Macros */
#ifndef __IO
#define __IO volatile
#endif
#ifndef __I
#define __I  volatile const
#endif
#ifndef __O
#define __O  volatile
#endif

/* HAL Status Enum */
typedef enum {
    HAL_OK       = 0x00U,
    HAL_ERROR    = 0x01U,
    HAL_BUSY     = 0x02U,
    HAL_TIMEOUT  = 0x03U
} HAL_StatusTypeDef;

typedef struct {
    void *Instance;
} ADC_HandleTypeDef;

/* GPIO Pin State */
typedef enum {
    GPIO_PIN_RESET = 0U,
    GPIO_PIN_SET   = 1U
} GPIO_PinState;

/* Register and Bit Manipulation Macros */
#define CLEAR_BIT(REG, BIT)   ((REG) &= ~(BIT))
#define SET_BIT(REG, BIT)     ((REG) |= (BIT))
#define READ_BIT(REG, BIT)    ((REG) & (BIT))
#define __NOP()               do {} while (0)
#define __disable_irq()       do {} while (0)
#define __enable_irq()        do {} while (0)

/* Mock GPIO Typedef */
typedef struct {
    volatile uint32_t MODER;
    volatile uint32_t OTYPER;
    volatile uint32_t OSPEEDR;
    volatile uint32_t PUPDR;
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
} GPIO_TypeDef;

/* Mock SPI Typedef */
typedef struct {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SR;
    volatile uint32_t DR;
} SPI_TypeDef;

/* SPI Register Constants */
#define SPI_RXFIFO_THRESHOLD  (1U << 12)
#define SPI_CR1_SPE           (1U << 6)
#define SPI_SR_OVR            (1U << 6)

/* Hook for dynamic AS5048A SPI transaction simulation */
uint32_t mock_spi_txe_check(SPI_TypeDef *spi);
uint32_t mock_spi_rxne_check(SPI_TypeDef *spi);
#define SPI_SR_TXE            mock_spi_txe_check(spi)
#define SPI_SR_RXNE           mock_spi_rxne_check(spi)

/* Mock SPI Handle */
typedef struct {
    SPI_TypeDef *Instance;
    uint32_t     State;
} SPI_HandleTypeDef;

#define HAL_SPI_STATE_READY   1U
#define __HAL_SPI_CLEAR_OVRFLAG(hspi) do { if ((hspi) && (hspi)->Instance) { (hspi)->Instance->SR &= ~SPI_SR_OVR; } } while (0)

/* Mock Timer Handle */
typedef struct {
    uint32_t Period;
} TIM_InitTypeDef;

typedef struct {
    TIM_InitTypeDef Init;
} TIM_HandleTypeDef;

#define TIM_CHANNEL_1         1U
#define TIM_CHANNEL_2         2U
#define TIM_CHANNEL_3         3U
#define TIM_CHANNEL_4         4U

void __HAL_TIM_SET_COMPARE(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t compare);
uint32_t __HAL_TIM_GET_COMPARE(TIM_HandleTypeDef *htim, uint32_t channel);

/* Mock Flash Memory Constants & Types */
#define FLASH_TYPEERASE_PAGES         0U
#define FLASH_BANK_1                  1U
#define FLASH_BANK_2                  2U
#define FLASH_TYPEPROGRAM_DOUBLEWORD  2U
#define FLASH_BASE                    0x08000000UL
#define FLASH_PAGE_SIZE               2048UL
#define FLASH_BANK_SIZE               0x00040000UL
#define FLASH_PAGE_SIZE_128_BITS      4096UL

typedef struct {
    uint32_t TypeErase;
    uint32_t Banks;
    uint32_t Page;
    uint32_t NbPages;
} FLASH_EraseInitTypeDef;

HAL_StatusTypeDef HAL_FLASH_Unlock(void);
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *pEraseInit, uint32_t *PageError);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t TypeProgram, uint32_t Address, uint64_t Data);
HAL_StatusTypeDef HAL_FLASH_Lock(void);

/* Mock Peripherals API */
void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
void HAL_Delay(uint32_t Delay);
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, uint8_t *pTxData, uint8_t *pRxData, uint16_t Size, uint32_t Timeout);

#ifdef __cplusplus
}
#endif

#endif /* STM32G4XX_HAL_H */
