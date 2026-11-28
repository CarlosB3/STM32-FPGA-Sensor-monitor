

# STM32-to-FPGA Multi-Sensor Monitoring and Alert System

A real-time embedded monitoring and alert system integrating an **STM32H753ZI microcontroller** with a **Zybo Z7-20 FPGA** for multi-sensor acquisition, local OLED status displays, UART communication, hardware alert-state management, alert-history retention, and heartbeat fault detection.

![Complete STM32-to-FPGA hardware setup](docs/Images/00_Complete_STM32_FPGA_Hardware_Setup.jpg)

## Project Overview

This graduate project demonstrates hardware-software integration between an STM32 microcontroller and an FPGA.

The STM32H753ZI, implemented on a NUCLEO-H753ZI development board, serves as the primary embedded controller. It collects distance, environmental, and motion measurements from multiple sensors using I2C and SPI communication.

The STM32 processes sensor measurements, evaluates alert conditions, updates four SSD1306 OLED displays, and sends event commands to the Zybo Z7-20 FPGA through a UART interface.

The FPGA implements VHDL logic responsible for:

- UART command reception and decoding.
- Distance, environmental, and motion alert-state management.
- Alert-history retention.
- Heartbeat communication monitoring.
- Communication fault detection and recovery.
- Four onboard LED status indicators.

The final FPGA design uses receive-only UART communication. The STM32 transmits commands, while the FPGA independently maintains its alert and heartbeat states.

## Hardware Components

| Component | Purpose | Interface |
| --- | --- | --- |
| NUCLEO-H753ZI (STM32H753ZI) | Main embedded controller | I2C, SPI, UART |
| Zybo Z7-20 | FPGA alert and heartbeat monitoring | UART |
| VL53L1X | Time-of-flight distance measurement | I2C |
| LSM6DS3 | Accelerometer and gyroscope motion sensing | SPI |
| SHT41 | Temperature and relative humidity sensing | I2C |
| BME280 | Additional environmental measurements | I2C |
| TCA9548A | I2C multiplexer | I2C |
| 4 x SSD1306 OLED | Sensor and system status displays | I2C |
| USB serial interface | Diagnostic output and debugging | UART |

## System Architecture

![STM32-to-FPGA system architecture](docs/Block_Diagram.png)

The STM32 performs sensor acquisition, event detection, and OLED display updates.

Sensor events are transmitted to the FPGA as single-byte UART commands. The FPGA decodes the received commands and controls its LED indicators.

A periodic heartbeat is also transmitted to allow the FPGA to detect communication interruptions.

## UART Communication Protocol

Communication between the STM32 and FPGA uses:

- Baud rate: 115200
- Data bits: 8
- Parity: None
- Stop bits: 1
- Direction: STM32 to FPGA
- Command format: Single ASCII character

### UART Commands

| Command | Description | FPGA Action |
| --- | --- | --- |
| `D` | Distance near | Activate distance alert and latch history |
| `N` | Distance normal | Clear distance alert |
| `E` | Environmental alert | Activate environmental alert and latch history |
| `e` | Environment normal | Clear environmental alert |
| `M` | Motion detected | Activate motion alert and latch history |
| `m` | Motion normal | Clear motion alert |
| `C` | Clear alerts | Clear active alerts and alert history |
| `H` | Heartbeat | Reset heartbeat watchdog and indicate valid communication |

The distance alert threshold is **150 mm**.

A distance measurement below the threshold activates the distance alert. Returning to the normal distance range clears the active distance alert.

## FPGA LED Indicators

The Zybo Z7-20 uses four onboard LEDs to indicate alert and communication states.

| LED | Function |
| --- | --- |
| LED0 | Active sensor alert |
| LED1 | Latched alert history |
| LED2 | Valid heartbeat communication |
| LED3 | Heartbeat communication fault |

### Alert-History Behavior

When any sensor alert is activated:

- LED0 indicates the current alert condition.
- LED1 records that an alert has occurred.

When the sensor returns to its normal state, LED0 turns off if no other alerts remain active.

LED1 remains on until the FPGA receives the `C` command.

### Heartbeat Monitoring

The STM32 sends a heartbeat command approximately once per second.

The FPGA implements an approximately **3-second watchdog timeout**.

When heartbeat communication is valid:

- LED2 is ON.
- LED3 is OFF.

When the heartbeat timeout expires:

- LED2 turns OFF.
- LED3 turns ON.

When a valid heartbeat command is received again, the FPGA resets the watchdog and restores the heartbeat-valid indicator.

## Hardware Implementation and Testing

The completed prototype integrates the STM32H753ZI, Zybo Z7-20, sensors, I2C multiplexer, and four OLED displays.

The following photographs and serial terminal captures document selected functional tests performed on the physical hardware.

### 1. Complete Hardware Setup

The assembled system includes the STM32 development board, FPGA board, sensor modules, and four OLED displays.

![Complete hardware setup](docs/Images/00_Complete_STM32_FPGA_Hardware_Setup.jpg)

### 2. UART Distance Alert and Return to Normal

The STM32 reports distance measurements and sends `D` or `N` commands when the measured distance crosses the configured threshold.

![UART distance return to normal](docs/Images/01_UART_Distance_Return_To_Normal.png)

### 3. UART Sensor and Motion Alerts

Serial output demonstrates distance-state transitions and motion event detection.

![UART sensor and motion alerts](docs/Images/02_UART_Sensor_And_Motion_Alerts.png)

### 4. Distance Alert Activation

A measured distance below 150 mm activates the distance alert and causes the STM32 to transmit the `D` command.

![UART distance alert triggered](docs/Images/03_UART_Distance_Alert_Triggered.png)

### 5. FPGA Active Distance Alert

The FPGA indicates an active sensor alert through its onboard LED outputs.

![FPGA active distance alert](docs/Images/04_FPGA_Active_Distance_Alert.jpg)

### 6. FPGA Alert-History Retention

The FPGA retains an indication that an alert previously occurred, even after the active alert condition clears.

![FPGA alert history retained](docs/Images/05_FPGA_Alert_History_Retained.jpg)

### 7. Additional FPGA Alert Demonstration

An additional hardware photograph documents FPGA LED behavior during the alert demonstration.

![FPGA active alert alternate](docs/Images/06_FPGA_Active_Alert_Alternate.jpg)

### 8. Heartbeat Communication Fault

When heartbeat commands are no longer received within the watchdog timeout, the FPGA indicates a communication fault.

![FPGA heartbeat fault](docs/Images/07_FPGA_Heartbeat_Fault.jpg)

### 9. Heartbeat Recovery

After heartbeat communication resumes, the FPGA restores its valid-communication indication.

![FPGA heartbeat recovery](docs/Images/08_FPGA_Heartbeat_Recovery.jpg)

## Firmware and FPGA Implementation

### STM32 Firmware

The STM32 application handles:

- VL53L1X distance measurements.
- SHT41 and BME280 environmental monitoring.
- LSM6DS3 motion detection.
- TCA9548A I2C channel selection.
- SSD1306 OLED display updates.
- UART event command transmission.
- Periodic heartbeat transmission.
- UART diagnostic output for hardware testing.

The main application source is located at:

`Core/Src/main.c`

### FPGA VHDL

The FPGA logic is implemented in VHDL and includes:

- Two-stage UART RX synchronization.
- UART start-bit detection and serial data sampling.
- Single-byte command decoding.
- Independent sensor-alert registers.
- Latched alert-history storage.
- Heartbeat watchdog counter.
- Four LED status outputs.

The FPGA source file is located at:

`fpga/src/UARTComm.vhd`

The FPGA pin constraints are located at:

`fpga/constraints/PmodConnections.xdc`

## Repository Structure

```text
STM32-FPGA-Sensor-monitor/
|
|-- Core/
|   |-- Inc/
|   `-- Src/
|       `-- main.c
|
|-- Drivers/
|
|-- fpga/
|   |-- src/
|   |   `-- UARTComm.vhd
|   `-- constraints/
|       `-- PmodConnections.xdc
|
|-- docs/
|   |-- Block_Diagram.png
|   `-- Images/
|       |-- 00_Complete_STM32_FPGA_Hardware_Setup(1).jpg
|       |-- 01_UART_Distance_Return_To_Normal(1).png
|       |-- 02_UART_Sensor_And_Motion_Alerts(1).png
|       |-- 03_UART_Distance_Alert_Triggered(1).png
|       |-- 04_FPGA_Active_Distance_Alert(1).jpg
|       |-- 05_FPGA_Alert_History_Retained(1).jpg
|       |-- 06_FPGA_Active_Alert_Alternate(1).jpg
|       |-- 07_FPGA_Heartbeat_Fault(1).jpg
|       `-- 08_FPGA_Heartbeat_Recovery(1).jpg
|
`-- README.md
```

## Development Tools

- **STM32CubeIDE** - STM32 firmware development and debugging.
- **STM32CubeMX** - Peripheral configuration and initialization.
- **Xilinx Vivado** - FPGA design, synthesis, implementation, and programming.
- **PuTTY** - UART diagnostic monitoring.
- **GitHub** - Source-code hosting and documentation.

## Project Status

The STM32-to-FPGA Multi-Sensor Monitoring and Alert System has completed its primary implementation and functional hardware demonstrations.

The prototype demonstrates:

- Multi-sensor data acquisition.
- Four OLED status displays.
- Distance, environmental, and motion monitoring.
- STM32-to-FPGA UART communication.
- FPGA hardware alert-state management.
- Alert-history retention.
- Heartbeat communication fault detection.
- Heartbeat recovery.

Potential future improvements include additional reliability testing, advanced motion classification, and hardware miniaturization.


## Project Video Demonstration

The following video demonstrates the STM32-to-FPGA
Multi-Sensor Monitoring and Alert System, including
sensor monitoring, OLED displays, UART communication,
FPGA alert indicators, and heartbeat fault detection.

[![Watch Project Demonstration](https://img.youtube.com/vi/Jyi2lNPobqs/hqdefault.jpg)](https://youtu.be/Jyi2lNPobqs)

**[Watch the Full Project Demonstration on YouTube](https://youtu.be/Jyi2lNPobqs)**

## Project Information

**Project Title:** STM32-to-FPGA Multi-Sensor Monitoring and Alert System

**Course:** ECE 698C - Graduate Project

**Institution:** California State University, Northridge

**Semester:** Fall 2026

This repository contains the firmware, FPGA design files, system architecture diagram, and hardware demonstration evidence associated with the graduate project.
