# Real-time air quality monitor

**STM32L4 · Embedded C · FreeRTOS · I2C · UART · SPI**

I led Team Chipspire on this academic project. Our goal was to display local environmental readings on an STM32 B-L4S5I-IOT01A board. The implementation described below is the team's work.

## How readings reach the display

1. [Sensor acquisition](Core/Src/main.c#L1834-L1866) reads equivalent CO₂ and TVOC from the SGP30. The firmware tracks sensor warm-up separately from the display refresh.
2. The sensor task takes a mutex before updating temperature, humidity and pressure. It retains the previous values when a reading is invalid. The SGP30 update runs outside this lock.
3. A separate LCD task reads shared values and updates the ST7735 display over SPI. See [task creation](Core/Src/main.c#L375-L405) and the [display logic](Core/Src/main.c#L2000-L2050).

## Integration status

The design includes a PMS5003 particulate sensor over UART. The submitted main file contains a receive callback, but the [initial receive call](Core/Src/main.c#L340-L345) and [queue processing loop](Core/Src/main.c#L1848-L1853) are commented out. End-to-end particulate monitoring remains unverified in this snapshot. Cloud connectivity was proposed as future work.

## Reviewing the firmware

- Open [Project_AirQuality.ioc](Project_AirQuality.ioc) in STM32CubeMX to inspect board configuration and peripheral settings.
- Review [FreeRTOSConfig.h](Core/Inc/FreeRTOSConfig.h) alongside the task code in [main.c](Core/Src/main.c).
- The [design report text](docs/report.txt) describes the team's intended system. Some features described there are absent or disabled in the submitted source.

This is a partial firmware archive. A hardware build also needs the STM32 HAL and CMSIS, FreeRTOS kernel, board support, sensor and display drivers, startup files and linker configuration. The published subset has not been rebuilt or tested on the board.
