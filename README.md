# Real-time air quality monitor

STM32L4 · Embedded C · FreeRTOS

I led Team Chipspire. The design integrates a PMS5003 particulate sensor over UART, an SGP30 over I2C and an LCD. The application uses sensor and display tasks with a mutex for shared data.

## Findings and limitations

Inspect [main.c](Core/Src/main.c) for task creation and UART handling. Some alternative paths are commented out. This source excerpt requires the original board project, drivers and FreeRTOS dependencies to build. MQTT was proposed as future work.

[Project report text](docs/report.txt) preserves the original author credits. Student IDs were removed. Figures and some mathematical formatting are omitted.
