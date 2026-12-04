#pragma once
#include <cstdint>

typedef struct {} I2C_HandleTypeDef;
typedef struct {} GPIO_TypeDef;

typedef enum { HAL_SPI_STATE_READY, HAL_SPI_STATE_BUSY_RX } HAL_SPI_StateTypeDef;
typedef struct { HAL_SPI_StateTypeDef State; } SPI_HandleTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;

typedef enum {
    HAL_OK = 0x00U,
    HAL_ERROR = 0x01U,
    HAL_BUSY = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

#ifdef __cplusplus
extern "C" {
#endif

HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint8_t *pData, uint16_t Size, uint32_t Timeout);
HAL_StatusTypeDef HAL_I2C_Master_Receive_IT(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint8_t *pData, uint16_t Size);
void HAL_Delay(uint32_t Delay);
HAL_SPI_StateTypeDef HAL_SPI_GetState(SPI_HandleTypeDef *hspi);
HAL_StatusTypeDef HAL_SPI_Receive_IT(SPI_HandleTypeDef *hspi, uint8_t *pData, uint16_t Size);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
uint32_t __get_PRIMASK();
void __disable_irq();
void __set_PRIMASK(uint32_t primask);

#ifdef __cplusplus
}
#endif

