#ifndef HAL_MOCK_H_
#define HAL_MOCK_H_

#include <stdint.h>

typedef enum {
    HAL_OK      = 0x00U,
    HAL_ERROR   = 0x01U,
    HAL_BUSY    = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

#define I2C_MEMADD_SIZE_8BIT (0x00000001U)

typedef struct { int dummy; } I2C_HandleTypeDef;

HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *hi2c, uint16_t dev_addr, uint32_t trials, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *hi2c, uint16_t dev_addr, uint16_t mem_addr, uint16_t mem_size, uint8_t *p_data, uint16_t size, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *hi2c, uint16_t dev_addr, uint16_t mem_addr, uint16_t mem_size, uint8_t *p_data, uint16_t size, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Mem_Read_IT(I2C_HandleTypeDef *hi2c, uint16_t dev_addr, uint16_t mem_addr, uint16_t mem_size, uint8_t *p_data, uint16_t size);

void mock_reset(void);
void mock_set_reg(uint8_t reg, uint8_t val);
uint8_t mock_get_reg(uint8_t reg);
void mock_set_ready_status(HAL_StatusTypeDef st);
void mock_set_comm_status(HAL_StatusTypeDef st);
uint32_t mock_get_read_count(void);
uint16_t mock_get_last_read_len(void);

#endif /* HAL_MOCK_H_ */
