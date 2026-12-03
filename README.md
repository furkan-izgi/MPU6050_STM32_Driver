# MPU6050 STM32 HAL Driver

[![CI](https://github.com/furkan-izgi/MPU6050_STM32_Driver/actions/workflows/ci.yml/badge.svg)](https://github.com/furkan-izgi/MPU6050_STM32_Driver/actions/workflows/ci.yml)
[![Live Wokwi Simulation](https://img.shields.io/badge/Wokwi-Live%20Simulation-4CAF50?logo=wokwi)](https://wokwi.com/projects/482414637332967425)

Modular C11 STM32 HAL I2C driver for the InvenSense **MPU-6050** 6-axis IMU (3-axis accelerometer, 3-axis gyroscope, and on-chip temperature sensor).

> **Interactive Browser Demo:** Try this driver live on an STM32 Nucleo-C031C6 with an interactive MPU-6050 sensor in Wokwi — [Run Live Simulation](https://wokwi.com/projects/482414637332967425) (click **Play** and drag the MPU-6050 sliders to watch real-time UART2 output).

## Features

- **Atomic 14-Byte Burst Read:** Reads `ACCEL_XOUT_H` through `GYRO_ZOUT_L` (`0x3B–0x48`) in a single I2C transaction so all 6 axes and temperature come from the same sensor snapshot.
- **Interrupt-Driven Acquisition:** Non-blocking `mpu6050_read_all_it()` + `mpu6050_parse_raw_all()` flow for `HAL_I2C_MemRxCpltCallback`, plus hardware `INT` pin configuration (`DataReady`, `Motion`, `FIFO Overflow`, `I2C Master`).
- **Full Configuration:** Selectable accelerometer (`±2g` to `±16g`) and gyroscope (`±250` to `±2000 °/s`) ranges, sample rate divider, and digital low-pass filter (DLPF).
- **Strict Error Reporting:** Explicit `mpu6050_status_t` codes (`MPU6050_ERR_NOT_CONNECTED`, `MPU6050_ERR_INVALID_DEVICE`, `MPU6050_ERR_NULL`, etc.) validated across all APIs.
- **Verified with Host Unit Tests & ARM Cross-Compilation:** Tested with register-level I2C mocks (including 2's-complement negative axes and temperature conversion) and compiled warning-free with `arm-none-eabi-gcc`.

## Repository Layout

```text
MPU6050_STM32_Driver/
├── Inc/MPU6050.h           # Public API, register map, configuration & status types
├── Src/MPU6050.c           # Driver implementation
├── examples/main.c         # STM32Cube HAL interrupt-driven usage example
├── tests/                  # Host HAL mock and unit tests
└── .github/workflows/ci.yml
```

## Quick Start

1. Copy `Inc/MPU6050.h` and `Src/MPU6050.c` into your STM32CubeIDE project (`Core/Inc` and `Core/Src`).
2. Initialize over I2C (`MPU6050_ADDR_AD0_LOW = 0xD0` when `AD0=GND`, `MPU6050_ADDR_AD0_HIGH = 0xD2` when `AD0=VDD`):

```c
#include "MPU6050.h"

mpu6050_handle_t mpu;

if (mpu6050_init(&mpu, &hi2c1, MPU6050_ADDR_AD0_LOW,
                 MPU6050_ACCEL_2G, MPU6050_GYRO_250DPS) != MPU6050_OK) {
    Error_Handler();
}

/* Single atomic 14-byte burst read */
if (mpu6050_read_all(&mpu) == MPU6050_OK) {
    float ax   = mpu.accel_g[0];
    float gz   = mpu.gyro_dps[2];
    float temp = mpu.temperature_c;
}
```

See `examples/main.c` for the non-blocking `HAL_I2C_Mem_Read_IT` + `INT` pin workflow.

## Running Host Unit Tests

```bash
gcc -std=c11 -Wall -Wextra -Werror -Wshadow -Wconversion -Wstrict-prototypes \
  -DMPU6050_HOST_TEST -IInc -Itests \
  Src/MPU6050.c tests/hal_mock.c tests/test_mpu6050.c -lm -o test_mpu6050
./test_mpu6050
```

## Reference

- InvenSense MPU-6000 and MPU-6050 Register Map and Descriptions (`RM-MPU-6000A`)

## License

MIT License — see [LICENSE](LICENSE).
