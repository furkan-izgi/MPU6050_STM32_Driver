#include "main.h"
#include "MPU6050.h"

extern I2C_HandleTypeDef hi2c1;
static mpu6050_handle_t s_mpu;
static volatile uint8_t s_mpu_rx_done = 0U;

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == s_mpu.hi2c) {
        s_mpu_rx_done = 1U;
    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_I2C1_Init();

    if (mpu6050_init(&s_mpu, &hi2c1, MPU6050_ADDR_AD0_LOW,
                     MPU6050_ACCEL_2G, MPU6050_GYRO_250DPS) != MPU6050_OK) {
        Error_Handler();
    }

    (void)mpu6050_set_dlpf(&s_mpu, MPU6050_DLPF_44HZ);
    (void)mpu6050_enable_interrupts(&s_mpu, MPU6050_INT_DATA_RDY_BIT);

    while (1) {
        s_mpu_rx_done = 0U;
        if (mpu6050_read_all_it(&s_mpu) == MPU6050_OK) {
            while (s_mpu_rx_done == 0U) {
                __WFI();
            }
            (void)mpu6050_parse_raw_all(&s_mpu, s_mpu.raw_buf);
        }

        float ax   = s_mpu.accel_g[0];
        float gz   = s_mpu.gyro_dps[2];
        float temp = s_mpu.temperature_c;
        (void)ax;
        (void)gz;
        (void)temp;

        HAL_Delay(50U);
    }
}
