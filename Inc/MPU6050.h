/**
 * @file    MPU6050.h
 * @brief   Modular STM32 HAL I2C driver for the InvenSense MPU-6050 6-axis IMU.
 * @note    Supports single 14-byte atomic burst reads, non-blocking interrupt (IT) transfers,
 *          hardware INT pin configuration, DLPF, and full-scale accel/gyro sensitivity scaling.
 *          Datasheet: InvenSense MPU-6000/MPU-6050 Register Map and Descriptions (RM-MPU-6000A).
 */

#ifndef MPU6050_H_
#define MPU6050_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef MPU6050_HOST_TEST
#include "hal_mock.h"
#else
#include "main.h"
#endif

/* Sensor constants */
#define MPU6050_WHO_AM_I_VAL            (0x68U)
#define MPU6050_DEFAULT_TIMEOUT_MS      (100U)
#define MPU6050_ALL_DATA_LEN            (14U)

/* Register map (RM-MPU-6000A) */
#define MPU6050_REG_SMPLRT_DIV          (0x19U)
#define MPU6050_REG_CONFIG              (0x1AU)
#define MPU6050_REG_GYRO_CONFIG         (0x1BU)
#define MPU6050_REG_ACCEL_CONFIG        (0x1CU)
#define MPU6050_REG_MOT_THR             (0x1FU)
#define MPU6050_REG_INT_PIN_CFG         (0x37U)
#define MPU6050_REG_INT_ENABLE          (0x38U)
#define MPU6050_REG_INT_STATUS          (0x3AU)
#define MPU6050_REG_ACCEL_XOUT_H        (0x3BU)
#define MPU6050_REG_TEMP_OUT_H          (0x41U)
#define MPU6050_REG_GYRO_XOUT_H         (0x43U)
#define MPU6050_REG_SIGNAL_PATH_RESET   (0x68U)
#define MPU6050_REG_USER_CTRL           (0x6AU)
#define MPU6050_REG_PWR_MGMT_1          (0x6BU)
#define MPU6050_REG_PWR_MGMT_2          (0x6CU)
#define MPU6050_REG_WHO_AM_I            (0x75U)

/* Interrupt bitmasks (INT_ENABLE / INT_STATUS) */
#define MPU6050_INT_DATA_RDY_BIT        (0x01U)
#define MPU6050_INT_I2C_MST_BIT         (0x08U)
#define MPU6050_INT_FIFO_OFLOW_BIT      (0x10U)
#define MPU6050_INT_MOT_BIT             (0x40U)
#define MPU6050_INT_RD_CLEAR_BIT        (0x10U)

/* Gyroscope LSB sensitivity (LSB / deg/s) */
#define MPU6050_GYRO_SENS_250DPS        (131.0f)
#define MPU6050_GYRO_SENS_500DPS        (65.5f)
#define MPU6050_GYRO_SENS_1000DPS       (32.8f)
#define MPU6050_GYRO_SENS_2000DPS       (16.4f)

/* Accelerometer LSB sensitivity (LSB / g) */
#define MPU6050_ACCEL_SENS_2G           (16384.0f)
#define MPU6050_ACCEL_SENS_4G           (8192.0f)
#define MPU6050_ACCEL_SENS_8G           (4096.0f)
#define MPU6050_ACCEL_SENS_16G          (2048.0f)

/* Sample Rate Divider presets (when DLPF_CFG = 0 -> 8 kHz gyro output rate) */
#define MPU6050_SMPLRT_DIV_100HZ        (79U)
#define MPU6050_SMPLRT_DIV_125HZ        (63U)
#define MPU6050_SMPLRT_DIV_250HZ        (31U)
#define MPU6050_SMPLRT_DIV_500HZ        (15U)
#define MPU6050_SMPLRT_DIV_1KHZ         (7U)
#define MPU6050_SMPLRT_DIV_2KHZ         (3U)
#define MPU6050_SMPLRT_DIV_4KHZ         (1U)
#define MPU6050_SMPLRT_DIV_8KHZ         (0U)

typedef enum {
    MPU6050_OK = 0,
    MPU6050_ERR_NULL,
    MPU6050_ERR_NOT_CONNECTED,
    MPU6050_ERR_INVALID_DEVICE,
    MPU6050_ERR_COMM,
    MPU6050_ERR_INVALID_PARAM
} mpu6050_status_t;

/* 8-bit shifted I2C addresses expected by STM32 HAL (Datasheet §9.2) */
typedef enum {
    MPU6050_ADDR_AD0_LOW  = (0x68U << 1), /* AD0 pin tied to GND (0xD0) */
    MPU6050_ADDR_AD0_HIGH = (0x69U << 1)  /* AD0 pin tied to VDD (0xD2) */
} mpu6050_addr_t;

typedef enum {
    MPU6050_GYRO_250DPS  = 0x00U,
    MPU6050_GYRO_500DPS  = 0x01U,
    MPU6050_GYRO_1000DPS = 0x02U,
    MPU6050_GYRO_2000DPS = 0x03U
} mpu6050_gyro_range_t;

typedef enum {
    MPU6050_ACCEL_2G  = 0x00U,
    MPU6050_ACCEL_4G  = 0x01U,
    MPU6050_ACCEL_8G  = 0x02U,
    MPU6050_ACCEL_16G = 0x03U
} mpu6050_accel_range_t;

typedef enum {
    MPU6050_DLPF_260HZ = 0x00U,
    MPU6050_DLPF_184HZ = 0x01U,
    MPU6050_DLPF_94HZ  = 0x02U,
    MPU6050_DLPF_44HZ  = 0x03U,
    MPU6050_DLPF_21HZ  = 0x04U,
    MPU6050_DLPF_10HZ  = 0x05U,
    MPU6050_DLPF_5HZ   = 0x06U
} mpu6050_dlpf_t;

typedef struct {
    bool data_ready;
    bool i2c_master_ready;
    bool fifo_overflow;
    bool motion_detected;
} mpu6050_interrupt_t;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t            device_addr;
    uint32_t           timeout_ms;
    float              gyro_scale;
    float              accel_scale;
    uint8_t            raw_buf[MPU6050_ALL_DATA_LEN];
    int16_t            accel_raw[3];
    int16_t            gyro_raw[3];
    int16_t            temp_raw;
    float              accel_g[3];
    float              gyro_dps[3];
    float              temperature_c;
} mpu6050_handle_t;

mpu6050_status_t mpu6050_init(mpu6050_handle_t *dev, I2C_HandleTypeDef *hi2c,
                              mpu6050_addr_t addr, mpu6050_accel_range_t accel_range,
                              mpu6050_gyro_range_t gyro_range);
mpu6050_status_t mpu6050_set_gyro_range(mpu6050_handle_t *dev, mpu6050_gyro_range_t range);
mpu6050_status_t mpu6050_set_accel_range(mpu6050_handle_t *dev, mpu6050_accel_range_t range);
mpu6050_status_t mpu6050_set_sample_rate_div(mpu6050_handle_t *dev, uint8_t div);
mpu6050_status_t mpu6050_set_dlpf(mpu6050_handle_t *dev, mpu6050_dlpf_t dlpf);

mpu6050_status_t mpu6050_enable_interrupts(mpu6050_handle_t *dev, uint8_t irq_mask);
mpu6050_status_t mpu6050_disable_interrupts(mpu6050_handle_t *dev);
mpu6050_status_t mpu6050_get_interrupt_status(mpu6050_handle_t *dev, mpu6050_interrupt_t *irq);

mpu6050_status_t mpu6050_read_accelerometer(mpu6050_handle_t *dev);
mpu6050_status_t mpu6050_read_gyroscope(mpu6050_handle_t *dev);
mpu6050_status_t mpu6050_read_temperature(mpu6050_handle_t *dev);
mpu6050_status_t mpu6050_read_all(mpu6050_handle_t *dev);

mpu6050_status_t mpu6050_read_all_it(mpu6050_handle_t *dev);
mpu6050_status_t mpu6050_parse_raw_all(mpu6050_handle_t *dev, const uint8_t raw[MPU6050_ALL_DATA_LEN]);

#ifdef __cplusplus
}
#endif

#endif /* MPU6050_H_ */
