# Real-time air quality monitor

**STM32L4 · Embedded C · FreeRTOS · I2C · UART · SPI**

I led Team Chipspire on this academic project. Our goal was to display local environmental readings on an STM32 B-L4S5I-IOT01A board. The implementation described below is the team's work.

## Submitted firmware

- [SensorReadTask](Core/Src/main.c#L1722-L1934) reads temperature and humidity from the HTS221, pressure from the LPS22HB, and equivalent CO2 and TVOC from the SGP30. Temperature, humidity and pressure share a mutex with the LCD task. The gas updates occur outside that lock.
- The [PMS5003 path](Core/Src/main.c#L1867-L1879) uses UART4 at 9600 baud and calls `PMS_read` on every fifth successful entry into the locked section. The [initial interrupt receive](Core/Src/main.c#L342-L344), [callback](Core/Src/main.c#L2104-L2126) and [queue consumer](Core/Src/main.c#L1848-L1851) are commented out. The driver is missing, so end-to-end particulate acquisition remains unverified.
- The [LCD task](Core/Src/main.c#L1999-L2078) draws readings on an ST7735 over SPI. The [project index](Core/Src/main.c#L231-L238) takes the highest PM2.5, equivalent CO2 or TVOC score. The report describes GOOD, MODERATE and UNHEALTHY outputs. This is a local prototype with a custom severity scale. Cloud connectivity was proposed as future work.

## Post-course review

The original files under Core are unchanged. The optional [firmware patch](review/monitor.patch) addresses issues found during source review. It has not been built or tested on the STM32 board.

- Move sensor transactions and LED delays out of the shared critical section. Copy readings and calculate the display score under the same lock. Skip drawing on a lock timeout.
- Gate the gas display on elapsed ticks and a successful reading. Suppress the index while required inputs are unavailable. Check humidity transfers and calibration denominators.
- Use a periodic sensor schedule. LED2 is off for good or unavailable data, toggles for moderate and stays on for unhealthy. A board test is still needed to measure timing.
- Cap the PM score at 200 to match the two gas scores. In host tests, PM inputs of 151, 160 and 300 produced 200, 205 and 277 before the patch and 200 for all three after it.

### Run the scoring checks

Use a disposable checkout with Git, Python 3 and a C11 compiler. Normalize the submitted file to LF before applying the patch.

```sh
python3 -c "from pathlib import Path; p=Path('Core/Src/main.c'); p.write_bytes(p.read_bytes().replace(b'\\r\\n', b'\\n'))"
git apply --check review/monitor.patch
git apply review/monitor.patch
python3 review/test_score.py
```

The [host test](review/test_score.py) extracts the patched C scoring functions. All 12 score cases and three saturation checks passed. These checks do not exercise the drivers, RTOS or LCD.

## Reviewing the firmware

- Open [Project_AirQuality.ioc](Project_AirQuality.ioc) in STM32CubeMX to inspect board configuration and peripheral settings.
- Review [FreeRTOSConfig.h](Core/Inc/FreeRTOSConfig.h) alongside the task code in [main.c](Core/Src/main.c).
- The [design report text](docs/report.txt) describes the team's intended system. Some features described there are absent or disabled in the submitted source.

This is a partial firmware archive. A hardware build also needs the STM32 HAL and CMSIS, FreeRTOS kernel, board support, sensor and display drivers, startup files and linker configuration. The published subset has not been rebuilt or tested on the board.
