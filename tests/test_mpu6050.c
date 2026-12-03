#include "MPU6050.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void write_be16_reg(uint8_t reg, int16_t val)
{
    uint16_t u = (uint16_t)val;
    mock_set_reg(reg, (uint8_t)(u >> 8));
    mock_set_reg((uint8_t)(reg + 1U), (uint8_t)(u & 0xFFU));
}

static void test_init_and_register_config(void)
{
    mock_reset();
    mock_set_reg(MPU6050_REG_WHO_AM_I, MPU6050_WHO_AM_I_VAL);
    mock_set_reg(MPU6050_REG_PWR_MGMT_1, 0x40U); /* Sleep bit set initially */

    I2C_HandleTypeDef hi2c = {0};
    mpu6050_handle_t dev;

    assert(MPU6050_ADDR_AD0_LOW == 0xD0U);
    assert(MPU6050_ADDR_AD0_HIGH == 0xD2U);
    assert(mpu6050_init(&dev, &hi2c, MPU6050_ADDR_AD0_LOW, MPU6050_ACCEL_2G, MPU6050_GYRO_250DPS) == MPU6050_OK);

    assert(mock_get_reg(MPU6050_REG_PWR_MGMT_1) == 0x00U); /* Verified non-NULL write cleared sleep bit */
    assert(mock_get_reg(MPU6050_REG_SMPLRT_DIV) == MPU6050_SMPLRT_DIV_1KHZ);

    assert(mpu6050_set_accel_range(&dev, MPU6050_ACCEL_8G) == MPU6050_OK);
    assert(((mock_get_reg(MPU6050_REG_ACCEL_CONFIG) >> 3) & 0x03U) == MPU6050_ACCEL_8G);

    assert(mpu6050_set_gyro_range(&dev, MPU6050_GYRO_1000DPS) == MPU6050_OK);
    assert(((mock_get_reg(MPU6050_REG_GYRO_CONFIG) >> 3) & 0x03U) == MPU6050_GYRO_1000DPS);

    assert(mpu6050_set_dlpf(&dev, MPU6050_DLPF_44HZ) == MPU6050_OK);
    assert((mock_get_reg(MPU6050_REG_CONFIG) & 0x07U) == MPU6050_DLPF_44HZ);
}

static void test_atomic_14byte_burst_and_it(void)
{
    mock_reset();
    mock_set_reg(MPU6050_REG_WHO_AM_I, MPU6050_WHO_AM_I_VAL);

    I2C_HandleTypeDef hi2c = {0};
    mpu6050_handle_t dev;
    assert(mpu6050_init(&dev, &hi2c, MPU6050_ADDR_AD0_LOW, MPU6050_ACCEL_2G, MPU6050_GYRO_250DPS) == MPU6050_OK);

    /* Load signed positive & negative values across all 14 contiguous registers (0x3B..0x48) */
    write_be16_reg(0x3BU, 16384);  /* Accel X = +1.0 g */
    write_be16_reg(0x3DU, -16384); /* Accel Y = -1.0 g */
    write_be16_reg(0x3FU, 8192);   /* Accel Z = +0.5 g */
    write_be16_reg(0x41U, -521);   /* Temp = -521/340 + 36.53 = 34.9976 C */
    write_be16_reg(0x43U, 131);    /* Gyro X = +1.0 deg/s */
    write_be16_reg(0x45U, -262);   /* Gyro Y = -2.0 deg/s */
    write_be16_reg(0x47U, 0);      /* Gyro Z = 0.0 deg/s */

    uint32_t reads_before = mock_get_read_count();
    assert(mpu6050_read_all(&dev) == MPU6050_OK);
    assert(mock_get_read_count() == reads_before + 1U);
    assert(mock_get_last_read_len() == MPU6050_ALL_DATA_LEN);

    assert(fabsf(dev.accel_g[0] - 1.0f) < 0.001f);
    assert(fabsf(dev.accel_g[1] + 1.0f) < 0.001f);
    assert(fabsf(dev.accel_g[2] - 0.5f) < 0.001f);
    assert(fabsf(dev.temperature_c - 35.0f) < 0.01f);
    assert(fabsf(dev.gyro_dps[0] - 1.0f) < 0.001f);
    assert(fabsf(dev.gyro_dps[1] + 2.0f) < 0.001f);

    /* Verify IT non-blocking burst path */
    assert(mpu6050_read_all_it(&dev) == MPU6050_OK);
    assert(mpu6050_parse_raw_all(&dev, dev.raw_buf) == MPU6050_OK);
    assert(fabsf(dev.accel_g[1] + 1.0f) < 0.001f);
}

static void test_interrupts_and_error_paths(void)
{
    mock_reset();
    I2C_HandleTypeDef hi2c = {0};
    mpu6050_handle_t dev;

    assert(mpu6050_init(NULL, &hi2c, MPU6050_ADDR_AD0_LOW, MPU6050_ACCEL_2G, MPU6050_GYRO_250DPS) == MPU6050_ERR_NULL);

    mock_set_ready_status(HAL_TIMEOUT);
    assert(mpu6050_init(&dev, &hi2c, MPU6050_ADDR_AD0_LOW, MPU6050_ACCEL_2G, MPU6050_GYRO_250DPS) == MPU6050_ERR_NOT_CONNECTED);

    mock_set_ready_status(HAL_OK);
    mock_set_reg(MPU6050_REG_WHO_AM_I, 0x71U); /* Wrong chip ID */
    assert(mpu6050_init(&dev, &hi2c, MPU6050_ADDR_AD0_LOW, MPU6050_ACCEL_2G, MPU6050_GYRO_250DPS) == MPU6050_ERR_INVALID_DEVICE);

    mock_set_reg(MPU6050_REG_WHO_AM_I, MPU6050_WHO_AM_I_VAL);
    assert(mpu6050_init(&dev, &hi2c, MPU6050_ADDR_AD0_HIGH, MPU6050_ACCEL_2G, MPU6050_GYRO_250DPS) == MPU6050_OK);

    assert(mpu6050_enable_interrupts(&dev, (uint8_t)(MPU6050_INT_DATA_RDY_BIT | MPU6050_INT_MOT_BIT)) == MPU6050_OK);
    assert(mock_get_reg(MPU6050_REG_INT_ENABLE) == 0x41U);
    assert((mock_get_reg(MPU6050_REG_INT_PIN_CFG) & MPU6050_INT_RD_CLEAR_BIT) != 0U);

    mock_set_reg(MPU6050_REG_INT_STATUS, (uint8_t)(MPU6050_INT_DATA_RDY_BIT | MPU6050_INT_FIFO_OFLOW_BIT));
    mpu6050_interrupt_t irq;
    assert(mpu6050_get_interrupt_status(&dev, &irq) == MPU6050_OK);
    assert(irq.data_ready && irq.fifo_overflow && !irq.motion_detected && !irq.i2c_master_ready);

    assert(mpu6050_disable_interrupts(&dev) == MPU6050_OK);
    assert(mock_get_reg(MPU6050_REG_INT_ENABLE) == 0x00U);
}

int main(void)
{
    test_init_and_register_config();
    test_atomic_14byte_burst_and_it();
    test_interrupts_and_error_paths();
    printf("MPU6050 unit tests passed (3/3).\n");
    return 0;
}
