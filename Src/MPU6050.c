/**
 * @file    MPU6050.c
 * @brief   InvenSense MPU-6050 STM32 HAL I2C driver implementation.
 */

#include "MPU6050.h"

#include <string.h>

static int16_t mpu6050_be16(const uint8_t *p)
{
    uint16_t raw = (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
    return (int16_t)raw;
}

static mpu6050_status_t mpu6050_read_regs(const mpu6050_handle_t *dev, uint8_t reg, uint8_t *buf, uint16_t len)
{
    if ((dev == NULL) || (dev->hi2c == NULL) || (buf == NULL) || (len == 0U)) {
        return MPU6050_ERR_NULL;
    }

    uint32_t timeout = (dev->timeout_ms > 0U) ? dev->timeout_ms : MPU6050_DEFAULT_TIMEOUT_MS;
    if (HAL_I2C_Mem_Read(dev->hi2c, dev->device_addr, reg, I2C_MEMADD_SIZE_8BIT, buf, len, timeout) != HAL_OK) {
        return MPU6050_ERR_COMM;
    }
    return MPU6050_OK;
}

static mpu6050_status_t mpu6050_write_reg(const mpu6050_handle_t *dev, uint8_t reg, uint8_t val)
{
    if ((dev == NULL) || (dev->hi2c == NULL)) {
        return MPU6050_ERR_NULL;
    }

    uint32_t timeout = (dev->timeout_ms > 0U) ? dev->timeout_ms : MPU6050_DEFAULT_TIMEOUT_MS;
    if (HAL_I2C_Mem_Write(dev->hi2c, dev->device_addr, reg, I2C_MEMADD_SIZE_8BIT, &val, 1U, timeout) != HAL_OK) {
        return MPU6050_ERR_COMM;
    }
    return MPU6050_OK;
}

mpu6050_status_t mpu6050_init(mpu6050_handle_t *dev, I2C_HandleTypeDef *hi2c,
                              mpu6050_addr_t addr, mpu6050_accel_range_t accel_range,
                              mpu6050_gyro_range_t gyro_range)
{
    if ((dev == NULL) || (hi2c == NULL)) {
        return MPU6050_ERR_NULL;
    }
    if ((addr != MPU6050_ADDR_AD0_LOW) && (addr != MPU6050_ADDR_AD0_HIGH)) {
        return MPU6050_ERR_INVALID_PARAM;
    }

    memset(dev, 0, sizeof(*dev));
    dev->hi2c        = hi2c;
    dev->device_addr = (uint8_t)addr;
    dev->timeout_ms  = MPU6050_DEFAULT_TIMEOUT_MS;

    if (HAL_I2C_IsDeviceReady(dev->hi2c, dev->device_addr, 2U, dev->timeout_ms) != HAL_OK) {
        return MPU6050_ERR_NOT_CONNECTED;
    }

    uint8_t who_am_i = 0U;
    mpu6050_status_t st = mpu6050_read_regs(dev, MPU6050_REG_WHO_AM_I, &who_am_i, 1U);
    if (st != MPU6050_OK) {
        return st;
    }
    if (who_am_i != MPU6050_WHO_AM_I_VAL) {
        return MPU6050_ERR_INVALID_DEVICE;
    }

    /* Wake device from sleep mode (CLKSEL = internal 8 MHz oscillator) */
    st = mpu6050_write_reg(dev, MPU6050_REG_PWR_MGMT_1, 0x00U);
    if (st != MPU6050_OK) {
        return st;
    }

    st = mpu6050_set_sample_rate_div(dev, MPU6050_SMPLRT_DIV_1KHZ);
    if (st != MPU6050_OK) {
        return st;
    }

    st = mpu6050_set_gyro_range(dev, gyro_range);
    if (st != MPU6050_OK) {
        return st;
    }

    return mpu6050_set_accel_range(dev, accel_range);
}

mpu6050_status_t mpu6050_set_gyro_range(mpu6050_handle_t *dev, mpu6050_gyro_range_t range)
{
    if ((dev == NULL) || (dev->hi2c == NULL)) {
        return MPU6050_ERR_NULL;
    }

    float scale = 0.0f;
    switch (range) {
        case MPU6050_GYRO_250DPS:  scale = 1.0f / MPU6050_GYRO_SENS_250DPS;  break;
        case MPU6050_GYRO_500DPS:  scale = 1.0f / MPU6050_GYRO_SENS_500DPS;  break;
        case MPU6050_GYRO_1000DPS: scale = 1.0f / MPU6050_GYRO_SENS_1000DPS; break;
        case MPU6050_GYRO_2000DPS: scale = 1.0f / MPU6050_GYRO_SENS_2000DPS; break;
        default: return MPU6050_ERR_INVALID_PARAM;
    }

    uint8_t reg = 0U;
    mpu6050_status_t st = mpu6050_read_regs(dev, MPU6050_REG_GYRO_CONFIG, &reg, 1U);
    if (st != MPU6050_OK) {
        return st;
    }

    reg = (uint8_t)((reg & 0xE7U) | (((uint8_t)range & 0x03U) << 3));
    st = mpu6050_write_reg(dev, MPU6050_REG_GYRO_CONFIG, reg);
    if (st != MPU6050_OK) {
        return st;
    }

    dev->gyro_scale = scale;
    return MPU6050_OK;
}

mpu6050_status_t mpu6050_set_accel_range(mpu6050_handle_t *dev, mpu6050_accel_range_t range)
{
    if ((dev == NULL) || (dev->hi2c == NULL)) {
        return MPU6050_ERR_NULL;
    }

    float scale = 0.0f;
    switch (range) {
        case MPU6050_ACCEL_2G:  scale = 1.0f / MPU6050_ACCEL_SENS_2G;  break;
        case MPU6050_ACCEL_4G:  scale = 1.0f / MPU6050_ACCEL_SENS_4G;  break;
        case MPU6050_ACCEL_8G:  scale = 1.0f / MPU6050_ACCEL_SENS_8G;  break;
        case MPU6050_ACCEL_16G: scale = 1.0f / MPU6050_ACCEL_SENS_16G; break;
        default: return MPU6050_ERR_INVALID_PARAM;
    }

    uint8_t reg = 0U;
    mpu6050_status_t st = mpu6050_read_regs(dev, MPU6050_REG_ACCEL_CONFIG, &reg, 1U);
    if (st != MPU6050_OK) {
        return st;
    }

    reg = (uint8_t)((reg & 0xE7U) | (((uint8_t)range & 0x03U) << 3));
    st = mpu6050_write_reg(dev, MPU6050_REG_ACCEL_CONFIG, reg);
    if (st != MPU6050_OK) {
        return st;
    }

    dev->accel_scale = scale;
    return MPU6050_OK;
}

mpu6050_status_t mpu6050_set_sample_rate_div(mpu6050_handle_t *dev, uint8_t div)
{
    return mpu6050_write_reg(dev, MPU6050_REG_SMPLRT_DIV, div);
}

mpu6050_status_t mpu6050_set_dlpf(mpu6050_handle_t *dev, mpu6050_dlpf_t dlpf)
{
    if (dlpf > MPU6050_DLPF_5HZ) {
        return MPU6050_ERR_INVALID_PARAM;
    }

    uint8_t reg = 0U;
    mpu6050_status_t st = mpu6050_read_regs(dev, MPU6050_REG_CONFIG, &reg, 1U);
    if (st != MPU6050_OK) {
        return st;
    }

    reg = (uint8_t)((reg & 0xF8U) | ((uint8_t)dlpf & 0x07U));
    return mpu6050_write_reg(dev, MPU6050_REG_CONFIG, reg);
}

mpu6050_status_t mpu6050_enable_interrupts(mpu6050_handle_t *dev, uint8_t irq_mask)
{
    mpu6050_status_t st = mpu6050_write_reg(dev, MPU6050_REG_INT_ENABLE, irq_mask);
    if (st != MPU6050_OK) {
        return st;
    }

    uint8_t pin_cfg = 0U;
    st = mpu6050_read_regs(dev, MPU6050_REG_INT_PIN_CFG, &pin_cfg, 1U);
    if (st != MPU6050_OK) {
        return st;
    }

    pin_cfg |= MPU6050_INT_RD_CLEAR_BIT;
    return mpu6050_write_reg(dev, MPU6050_REG_INT_PIN_CFG, pin_cfg);
}

mpu6050_status_t mpu6050_disable_interrupts(mpu6050_handle_t *dev)
{
    return mpu6050_write_reg(dev, MPU6050_REG_INT_ENABLE, 0x00U);
}

mpu6050_status_t mpu6050_get_interrupt_status(mpu6050_handle_t *dev, mpu6050_interrupt_t *irq)
{
    if (irq == NULL) {
        return MPU6050_ERR_NULL;
    }

    uint8_t status_byte = 0U;
    mpu6050_status_t st = mpu6050_read_regs(dev, MPU6050_REG_INT_STATUS, &status_byte, 1U);
    if (st != MPU6050_OK) {
        return st;
    }

    irq->data_ready       = (status_byte & MPU6050_INT_DATA_RDY_BIT) != 0U;
    irq->i2c_master_ready = (status_byte & MPU6050_INT_I2C_MST_BIT) != 0U;
    irq->fifo_overflow    = (status_byte & MPU6050_INT_FIFO_OFLOW_BIT) != 0U;
    irq->motion_detected  = (status_byte & MPU6050_INT_MOT_BIT) != 0U;
    return MPU6050_OK;
}

mpu6050_status_t mpu6050_read_accelerometer(mpu6050_handle_t *dev)
{
    uint8_t buf[6];
    mpu6050_status_t st = mpu6050_read_regs(dev, MPU6050_REG_ACCEL_XOUT_H, buf, 6U);
    if (st != MPU6050_OK) {
        return st;
    }

    for (uint8_t i = 0U; i < 3U; i++) {
        dev->accel_raw[i] = mpu6050_be16(&buf[i * 2U]);
        dev->accel_g[i]   = (float)dev->accel_raw[i] * dev->accel_scale;
    }
    return MPU6050_OK;
}

mpu6050_status_t mpu6050_read_gyroscope(mpu6050_handle_t *dev)
{
    uint8_t buf[6];
    mpu6050_status_t st = mpu6050_read_regs(dev, MPU6050_REG_GYRO_XOUT_H, buf, 6U);
    if (st != MPU6050_OK) {
        return st;
    }

    for (uint8_t i = 0U; i < 3U; i++) {
        dev->gyro_raw[i] = mpu6050_be16(&buf[i * 2U]);
        dev->gyro_dps[i] = (float)dev->gyro_raw[i] * dev->gyro_scale;
    }
    return MPU6050_OK;
}

mpu6050_status_t mpu6050_read_temperature(mpu6050_handle_t *dev)
{
    uint8_t buf[2];
    mpu6050_status_t st = mpu6050_read_regs(dev, MPU6050_REG_TEMP_OUT_H, buf, 2U);
    if (st != MPU6050_OK) {
        return st;
    }

    dev->temp_raw      = mpu6050_be16(buf);
    dev->temperature_c = ((float)dev->temp_raw / 340.0f) + 36.53f;
    return MPU6050_OK;
}

mpu6050_status_t mpu6050_parse_raw_all(mpu6050_handle_t *dev, const uint8_t raw[MPU6050_ALL_DATA_LEN])
{
    if ((dev == NULL) || (raw == NULL)) {
        return MPU6050_ERR_NULL;
    }

    for (uint8_t i = 0U; i < 3U; i++) {
        dev->accel_raw[i] = mpu6050_be16(&raw[i * 2U]);
        dev->accel_g[i]   = (float)dev->accel_raw[i] * dev->accel_scale;
    }

    dev->temp_raw      = mpu6050_be16(&raw[6]);
    dev->temperature_c = ((float)dev->temp_raw / 340.0f) + 36.53f;

    for (uint8_t i = 0U; i < 3U; i++) {
        dev->gyro_raw[i] = mpu6050_be16(&raw[8U + (i * 2U)]);
        dev->gyro_dps[i] = (float)dev->gyro_raw[i] * dev->gyro_scale;
    }

    return MPU6050_OK;
}

/* Single atomic 14-byte burst read (0x3B..0x48) guarantees coherent accel/temp/gyro snapshot */
mpu6050_status_t mpu6050_read_all(mpu6050_handle_t *dev)
{
    mpu6050_status_t st = mpu6050_read_regs(dev, MPU6050_REG_ACCEL_XOUT_H, dev->raw_buf, MPU6050_ALL_DATA_LEN);
    if (st != MPU6050_OK) {
        return st;
    }
    return mpu6050_parse_raw_all(dev, dev->raw_buf);
}

mpu6050_status_t mpu6050_read_all_it(mpu6050_handle_t *dev)
{
    if ((dev == NULL) || (dev->hi2c == NULL)) {
        return MPU6050_ERR_NULL;
    }

    if (HAL_I2C_Mem_Read_IT(dev->hi2c, dev->device_addr, MPU6050_REG_ACCEL_XOUT_H,
                            I2C_MEMADD_SIZE_8BIT, dev->raw_buf, MPU6050_ALL_DATA_LEN) != HAL_OK) {
        return MPU6050_ERR_COMM;
    }
    return MPU6050_OK;
}
