# STM32 Sensor Data Acquisition System

## 1. Project Overview

This project uses the STM32F042G6U6 microcontroller to collect atmospheric pressure, temperature, altitude, and three-axis acceleration data.

The firmware communicates with external sensors using SPI and stores altitude measurements in the STM32's internal flash memory.

## 2. Hardware Components

| Component | Description |
|---|---|
| STM32F042G6U6 | Main microcontroller |
| MS5611 | Atmospheric pressure and temperature sensor |
| ADXL345 | Three-axis accelerometer |
| Wio-SX1262 | LoRa communication module |

## 3. Software Requirements

- STM32CubeIDE
- STM32CubeMX
- STM32F0 HAL drivers
- C programming language
- Standard C mathematics library (`math.h`)

## 4. STM32CubeMX Configuration

Select the STM32F042G6U6 when opening the existing project.

The firmware references the following generated peripheral initialization functions:

| Peripheral | Initialization function |
|---|---|
| GPIO | `MX_GPIO_Init()` |
| DMA | `MX_DMA_Init()` |
| SPI1 | `MX_SPI1_Init()` |
| I2C1 | `MX_I2C1_Init()` |
| System clock | `SystemClock_Config()` |

The original `.ioc` file should be used to verify the physical GPIO assignments, clock configuration, SPI settings, DMA configuration, and peripheral parameters. These settings are not included in the supplied application code.

## 5. Sensor Measurements

The MS5611 provides pressure and temperature measurements. Its calibration coefficients are read from its internal PROM during initialization.

The ADXL345 provides acceleration measurements along the X, Y, and Z axes.

The following variables can be observed using the STM32CubeIDE debugger:

| Variable | Description | Unit |
|---|---|---|
| `P` | Atmospheric pressure | Pa |
| `TEMP` | Temperature | 0.01 °C |
| `temperature_c` | Temperature | °C |
| `pressure_mbar` | Atmospheric pressure | mbar |
| `altitude` | Estimated altitude | m |
| `acc_x_g` | X-axis acceleration | g |
| `acc_y_g` | Y-axis acceleration | g |
| `acc_z_g` | Z-axis acceleration | g |
| `acc_ok` | Accelerometer initialization status | Boolean |

## 6. Altitude Calculation

The firmware estimates altitude from atmospheric pressure using a standard barometric equation.

The reference pressure is defined by `P0_PA`. Its default value is 101325 Pa, corresponding to standard atmospheric pressure at sea level.

The calculated altitude is therefore a pressure-based estimate rather than a direct measurement of height above the ground.

## 7. Data Storage

Altitude measurements are stored in the microcontroller's internal flash memory.

Each stored measurement occupies two bytes and represents altitude with a resolution of 0.1 metres.

The current implementation stores altitude only. Temperature, pressure, and acceleration are not stored in the flash log.

The variable `last_log_tick` tracks the time associated with the previous storage operation. The logging condition in the main loop determines the interval between storage operations.

The current source uses a 5000 ms interval, corresponding to one stored measurement every five seconds, or 0.2 Hz. The accompanying source-code comment incorrectly states that the frequency is two samples per second.

Flash storage is finite, and its contents may be erased during firmware initialization.

## 8. Storage Frequency

Storage frequency and storage period are inversely related:

Frequency (Hz) = 1 / Period (seconds)

For example:

| Period | Frequency |
|---|---|
| 5 seconds | 0.2 Hz |
| 2 seconds | 0.5 Hz |
| 1 second | 1 Hz |
| 0.5 seconds | 2 Hz |
| 0.1 seconds | 10 Hz |

These values describe the mathematical relationship between frequency and period. Actual measurement timing also depends on sensor conversion time and firmware execution time.

## 9. Known Limitations

- Altitude accuracy depends on atmospheric pressure and weather conditions.
- The flash memory has a limited storage capacity.
- The logging frequency is different from the sensor measurement frequency.
- The original CubeMX configuration is required to reproduce the hardware setup.
- Some peripheral initialization and communication error handling require further verification.
- The firmware has not been independently compiled or hardware-tested as part of this documentation.

## 10. Project Files

- `Core/Src/main.c` — Main application firmware.
- `Core/Inc/main.h` — Peripheral and GPIO definitions.
- `.ioc` — STM32CubeMX hardware configuration.
- `Drivers/` — STM32 HAL and CMSIS drivers.
- Linker script — Microcontroller memory allocation.

The original project configuration and linker script should be retained alongside the application source code.
