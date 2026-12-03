#include "hal_mock.h"

#include <stddef.h>
#include <string.h>

static uint8_t s_regs[256];
static HAL_StatusTypeDef s_ready_st = HAL_OK;
static HAL_StatusTypeDef s_comm_st  = HAL_OK;
static uint32_t s_read_count = 0U;
static uint16_t s_last_read_len = 0U;

void mock_reset(void)
{
    memset(s_regs, 0, sizeof(s_regs));
    s_ready_st = HAL_OK;
    s_comm_st  = HAL_OK;
    s_read_count = 0U;
    s_last_read_len = 0U;
}

void mock_set_reg(uint8_t reg, uint8_t val) { s_regs[reg] = val; }
uint8_t mock_get_reg(uint8_t reg) { return s_regs[reg]; }
void mock_set_ready_status(HAL_StatusTypeDef st) { s_ready_st = st; }
void mock_set_comm_status(HAL_StatusTypeDef st) { s_comm_st = st; }
uint32_t mock_get_read_count(void) { return s_read_count; }
uint16_t mock_get_last_read_len(void) { return s_last_read_len; }

HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *hi2c, uint16_t dev_addr, uint32_t trials, uint32_t timeout)
{
    (void)hi2c; (void)dev_addr; (void)trials; (void)timeout;
    return s_ready_st;
}

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *hi2c, uint16_t dev_addr, uint16_t mem_addr, uint16_t mem_size, uint8_t *p_data, uint16_t size, uint32_t timeout)
{
    (void)hi2c; (void)dev_addr; (void)mem_size; (void)timeout;
    if ((s_comm_st != HAL_OK) || (p_data == NULL)) { return HAL_ERROR; }
    s_read_count++;
    s_last_read_len = size;
    for (uint16_t i = 0U; i < size; i++) {
        p_data[i] = s_regs[(uint8_t)(mem_addr + i)];
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *hi2c, uint16_t dev_addr, uint16_t mem_addr, uint16_t mem_size, uint8_t *p_data, uint16_t size, uint32_t timeout)
{
    (void)hi2c; (void)dev_addr; (void)mem_size; (void)timeout;
    if ((s_comm_st != HAL_OK) || (p_data == NULL)) { return HAL_ERROR; }
    for (uint16_t i = 0U; i < size; i++) {
        s_regs[(uint8_t)(mem_addr + i)] = p_data[i];
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Mem_Read_IT(I2C_HandleTypeDef *hi2c, uint16_t dev_addr, uint16_t mem_addr, uint16_t mem_size, uint8_t *p_data, uint16_t size)
{
    return HAL_I2C_Mem_Read(hi2c, dev_addr, mem_addr, mem_size, p_data, size, 0U);
}
