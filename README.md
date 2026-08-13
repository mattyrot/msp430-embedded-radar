# MSP430 Embedded Radar & Optical Scanning System with On-Chip Flash Filesystem

[![MSP430G2553](https://img.shields.io/badge/MCU-TI_MSP430G2553-red.svg)](https://www.ti.com/product/MSP430G2553)
[![Language](https://img.shields.io/badge/Language-C_%7C_Python_3.x-blue.svg)](#)
[![IDE](https://img.shields.io/badge/IDE-Code_Composer_Studio-orange.svg)](https://www.ti.com/tool/CCSTUDIO)
[![GUI Framework](https://img.shields.io/badge/GUI-FreeSimpleGUI_%7C_Matplotlib-green.svg)](#)

> **Advanced Embedded Hardware System & Flash Scripting Platform**  
> **Authors:** Matty Rotman & Hagai Josef  
> **Target Microcontroller:** Texas Instruments MSP430G2553  

---

## Table of Contents
- [Overview](#overview)
- [System Architecture](#system-architecture)
- [Key Features](#key-features)
- [Hardware Pin Mapping & Schematic](#hardware-pin-mapping--schematic)
- [On-Chip Flash File System](#on-chip-flash-file-system)
- [Embedded Script Execution Engine](#embedded-script-execution-engine)
- [UART Communication Protocol](#uart-communication-protocol)
- [Project Structure](#project-structure)
- [Getting Started & How to Run](#getting-started--how-to-run)
  - [Hardware Setup](#1-hardware-setup)
  - [Firmware Compilation & Flashing](#2-firmware-compilation--flashing)
  - [Desktop GUI Setup & Running](#3-desktop-gui-setup--running)
- [Credits](#credits)

---

## Overview

This project is a multi-modal **Embedded Radar and Optical Target Tracker** built around the **TI MSP430G2553** 16-bit microcontroller. It combines dynamic ultrasonic range-finding, dual-channel LDR light source tracking, real-time polar GUI visualizations on PC, an on-chip custom flash file system, and an autonomous embedded script engine.

The system communicates bi-directionally over **UART (9600 8N1)** with a modern **Python Desktop GUI** (`FreeSimpleGUI` + `Matplotlib`). Users can manually control scanning parameters, run real-time combined radar/light scans, log sensor telemetry, format on-chip storage, and upload/execute custom compiled micro-scripts stored persistently in flash memory.

---

## System Architecture

```text
+-----------------------------------------------------------------------------------+
|                                 PC HOST SYSTEM                                    |
|                                                                                   |
|  +-----------------------------------------------------------------------------+  |
|  |                 Python Desktop GUI (FreeSimpleGUI / Tkinter)               |  |
|  |   - Polar Radar Plotting (Matplotlib)                                       |  |
|  |   - Object Clustering & Target Width Calculation                            |  |
|  |   - Script Bytecode Compiler & Flash File Manager                           |  |
|  +-----------------------------------------------------------------------------+  |
+------------------------------------------┬----------------------------------------+
                                           │ UART (9600 bps, 8N1)
                                           ▼
+-----------------------------------------------------------------------------------+
|                              MSP430G2553 MICROCONTROLLER                          |
|                                                                                   |
|  +--------------------+   +-----------------------+   +------------------------+  |
|  |  USCI UART Driver  |   | Core System FSM       |   | 16x2 HD44780 LCD Driver|  |
|  |  (Interrupt Driven)|   | (Main Loop & Drivers) |   | (4-Bit GPIO Interface) |  |
|  +---------┬----------+   +-----------┬-----------+   +------------------------+  |
|            │                          │                                           |
|  +---------▼--------------------------▼-----------+   +------------------------+  |
|  |         Peripherals & Sensor Engine            |   | On-Chip Flash FS       |  |
|  | - Servo Motor (PWM Timer1 / TA1.2)             |   | - 2 KB Storage (F000h) |  |
|  | - HC-SR04 Ultrasonic (Timer2 Trig + TA1 Echo)  |   | - Directory Allocation |  |
|  | - Dual LDR Light Tracking (ADC10 A0/A3)        |   | - Bytecode Script FSM  |  |
|  +------------------------------------------------+   +------------------------+  |
+-----------------------------------------------------------------------------------+
```

<p align="center">
  <img src="assets/system_setup_overview.jpg" width="48%" alt="System Setup Overview" />
  <img src="assets/hardware_block_diagram.jpg" width="48%" alt="Hardware Block Diagram" />
</p>

---

## Key Features

1. **Ultrasonic Radar & Object Clustering**
   - Sweeps a 0°–180° field-of-view using a PWM-driven servo motor.
   - Measures target distance (up to 400 cm) via precise timer captures on an **HC-SR04** ultrasonic sensor.
   - Performs target extraction on PC: groups contiguous hits, filters noise, calculates polar coordinates ($\rho, \phi$), and computes target physical width.

2. **Dual-Channel Light Source Tracking**
   - Utilizes two Light Dependent Resistors (LDRs) connected to MSP430 **ADC10** channels (`A0` & `A3`).
   - Supports light intensity calibration and angular peak tracking to locate primary light sources.

3. **Combined Radar & Optical Target Fusion**
   - Simultaneous real-time ultrasonic and optical scanning mode (`Mode 4`).
   - Overlays physical obstacles (blue polar regions) and light vector sources (yellow directional markers) on a single radar screen.

4. **On-Chip Wear-Aware Flash File System**
   - Custom lightweight embedded flash filesystem occupying 2 KB of main flash (`0xF000`–`0xF7FF`).
   - Manages directory tables, aligned file headers, raw script bytecodes, and plain text files persistently across resets.

5. **Embedded Scripting Language & Execution Engine**
   - Custom 8-opcode microcode engine running natively on the MSP430 (`script_fsm`).
   - Supports commands for LCD display rotation/increment, execution delays, servo scanning, and low-power sleep modes.

6. **Modern Python Desktop Control Center**
   - Built using `FreeSimpleGUI` and `Matplotlib`.
   - Features real-time polar visualization, object width estimation, serial terminal logging, calibration tools, script composition, and flash directory management.

<p align="center">
  <img src="assets/main_menu_gui.png" width="80%" alt="System Main Menu Control Panel" />
</p>
<p align="center">
  <img src="assets/radar_object_scan_gui.png" width="48%" alt="Mode 1 Ultrasonic Radar Object Scan" />
  <img src="assets/telemeter_control_gui.png" width="48%" alt="Mode 2 Telemeter Range Control" />
</p>
<p align="center">
  <img src="assets/combined_radar_light_gui.png" width="48%" alt="Mode 4 Combined Radar & Optical Fusion Map" />
  <img src="assets/flash_file_manager_gui.png" width="48%" alt="Mode 5 Flash File Manager & Script Engine" />
</p>

---

## Hardware Pin Mapping & Schematic

| MSP430 Pin | Function / Hardware Module | Peripheral / Connection | Description |
|------------|----------------------------|-------------------------|-------------|
| **P1.0**   | Analog Input `A0`          | Light Sensor 1 (LDR1)   | Left LDR voltage divider |
| **P1.1**   | USCI_A0 UART RX            | PC Serial RX            | Baud: 9600 bps |
| **P1.2**   | USCI_A0 UART TX            | PC Serial TX            | Baud: 9600 bps |
| **P1.3**   | Analog Input `A3`          | Light Sensor 2 (LDR2)   | Right LDR voltage divider |
| **P1.4**   | GPIO Output                | LCD Data `D4`           | 4-bit LCD data bus |
| **P1.5**   | GPIO Output                | LCD Data `D5`           | 4-bit LCD data bus |
| **P1.6**   | GPIO Output                | LCD Data `D6`           | 4-bit LCD data bus |
| **P1.7**   | GPIO Output                | LCD Data `D7`           | 4-bit LCD data bus |
| **P2.0**   | GPIO Input (Interrupt)     | Push Button 0 (`PB0`)   | Hardware trigger / LDR Calibration |
| **P2.1**   | GPIO Output                | LCD Control `EN`        | Enable signal |
| **P2.2**   | Timer1 Capture `TA1.1`     | HC-SR04 `ECHO`          | Time-of-flight pulse capture |
| **P2.3**   | GPIO Output                | LCD Control `RS`        | Register Select signal |
| **P2.4**   | Timer1 PWM `TA1.2`         | Servo Motor Signal      | 50 Hz PWM control (1 ms–2 ms pulse) |
| **P2.5**   | GPIO Output                | LCD Control `RW`        | Read/Write signal (GND for write) |
| **P2.6**   | Timer2 Output `TA0.1`      | HC-SR04 `TRIG`          | 10 µs trigger pulse generator |
| **P2.7**   | GPIO Input (Interrupt)     | Push Button 1 (`PB1`)   | User input button |



---

## On-Chip Flash File System

The MCU implements a custom flash filesystem spanning four 512-byte sectors (`0xF000` to `0xF7FF`):

### Memory Layout
```text
+-----------------------+-------------------------------------------------------+
| Flash Memory Region   | Address Range / Purpose                               |
+-----------------------+-------------------------------------------------------+
| Info Directory Sector | 0x1080 - 0x10FF (Directory headers, active index)     |
| Storage Segments 7..4 | 0xF000 - 0xF7FF (Packed File Headers & Payloads, 2KB) |
+-----------------------+-------------------------------------------------------+
```

### Directory & Header Layout (`PackedFileEntry`)
Every file stored on the chip contains a 6-byte header preceding its payload:
- **`start_offset`** (2 bytes): Offset relative to storage base (`0xF000`).
- **`stored_length`** (2 bytes): Total size (Header size + Payload length).
- **`type`** (1 byte): File classification (`1` = Script, `2` = Text).
- **`header_size`** (1 byte): Size of metadata header.

The filesystem automatically handles 2-byte word alignment and performs background flash sector erases when rewriting files.

---

## Embedded Script Execution Engine

The MSP430 contains an autonomous micro-interpreter (`script_fsm()`). Script files are uploaded via the PC GUI as hexadecimal bytecodes and executed directly out of flash memory.

### Microcode Instruction Set

| Opcode | Hex Byte | Script Command | Description |
|--------|----------|----------------|-------------|
| `0x01` | `0x01`   | `inc_lcd`      | Increments characters currently displayed on the 16x2 LCD. |
| `0x02` | `0x02`   | `dec_lcd`      | Decrements characters displayed on the LCD. |
| `0x03` | `0x03`   | `rra_lcd`      | Rotates character values right on the LCD display. |
| `0x04` | `0x04`   | `set_delay d`  | Adjusts execution delay timer `d` (reconfigures Timer2). |
| `0x05` | `0x05`   | `clear_lcd`    | Clears the 16x2 LCD screen. |
| `0x06` | `0x06`   | `servo_deg a`  | Moves servo to angle `a` and transmits distance over UART. |
| `0x07` | `0x07`   | `servo_scan a1 a2` | Sweeps servo between angles `a1` and `a2`, streaming readings. |
| `0x08` | `0x08`   | `sleep`        | Puts MCU into Low-Power Mode (`LPM0`). |

---

## UART Communication Protocol

Communication operates at **9600 Baud, 8 Data Bits, No Parity, 1 Stop Bit (8N1)**.

### Main Control Opcodes

| Opcode | Sender | Mode / Function | MCU Response / Action |
|--------|--------|-----------------|-----------------------|
| `'0'`  | PC     | Idle / Reset    | Returns MCU FSM to idle, clears LCD. |
| `'1'`  | PC     | Object Detector | Launches servo sweep & ultrasonic pulse capture. |
| `'2'`  | PC     | Telemeter Mode  | Executes single-point dynamic distance measurement. |
| `'3'`  | PC     | Light Detector  | Scans ADC channels `A0` and `A3` across servo positions. |
| `'4'`  | PC     | Combined Scan   | Runs simultaneous ultrasonic object and light scanning. |
| `'5'`  | PC     | Flash File Mode | Enters embedded flash filesystem menu. |
| `'J'`  | PC     | Light Calib     | Initiates LDR ambient threshold calibration. |
| `'N'`  | PC     | File Upload     | Starts binary/text upload handshake. |
| `'P'`  | PC     | Execute Script  | Executes chosen script payload from flash memory. |
| `'Q'`  | PC     | Quit System     | Resets MCU system state. |

---

## Project Structure

```text
.
├── assets/                       # Diagram schematics, UI screenshots & hardware figures
├── header/                       # Firmware Header Files
│   ├── api.h                     # High-level API function prototypes & exports
│   ├── app.h                     # System state machine enums & mode definitions
│   ├── bsp_msp430x2xx.h          # Hardware register aliases, pinout definitions & flash maps
│   ├── bsp_msp430x4xx.h          # Legacy board support definitions
│   └── halGPIO.h                 # Peripheral driver declarations, ISR prototypes & flash FS structures
├── source/                       # Firmware C Source Files
│   ├── main.c                    # System entry point, main FSM loop & LCD menu dispatcher
│   ├── api.c                     # High-level application state logic, scanning FSMs & script engine
│   ├── bsp.c                     # Clock initialization, GPIO setup & low-level hardware config
│   └── halGPIO.c                 # ISR routines (UART/Timer/ADC), PWM controls & flash FS drivers
├── PC_side.py                    # Python Desktop GUI (FreeSimpleGUI + Matplotlib Radar Plotter)
├── decoder.py                    # Flash Dump Utility (Decodes 16-bit hex words to ASCII)
├── calibration_values.txt        # LDR baseline calibration values
├── FIRMWARE_OVERVIEW.txt         # Firmware structure & module manifest
├── SYSTEM_ARCHITECTURE.md        # Comprehensive technical system architecture specification
├── SYSTEM_SPECIFICATION.pdf     # Project system specification PDF document
├── lnk_msp430g2553.cmd           # Linker command file for MSP430G2553 memory map
└── README.md                     # GitHub Repository Documentation
```

---

## Getting Started & How to Run

### 1. Hardware Setup
1. Mount the **HC-SR04 ultrasonic sensor** and dual **LDR sensors** onto the servo motor bracket.
2. Connect peripherals to the MSP430 LaunchPad according to the [Pin Mapping Table](#hardware-pin-mapping--schematic).
3. Connect the MSP430 LaunchPad to your PC via USB (ensuring USCI UART TX/RX pins are jumpered correctly).

### 2. Firmware Compilation & Flashing
1. Open **TI Code Composer Studio (CCS)**.
2. Import this repository directory as an existing CCS C Project.
3. Select target microcontroller: **MSP430G2553**.
4. Build the project (`Project -> Build Project`).
5. Flash the binary to the MSP430 using the TI MSP-FET or LaunchPad onboard Ez430 emulator (`Run -> Debug`).

### 3. Desktop GUI Setup & Running

#### Prerequisites
Ensure Python 3.8+ is installed on your computer along with the required libraries:

```bash
pip install FreeSimpleGUI matplotlib numpy pyserial
```

#### Running the Application
1. Determine the Serial COM port assigned to your MSP430 LaunchPad (e.g., `COM3` on Windows or `/dev/ttyUSB0` on Linux/macOS).
2. Open `PC_side.py` and update the default `PORT_NAME` if necessary:
   ```python
   PORT_NAME = 'COM7'  # Replace with your actual COM port
   ```
3. Run the GUI application:
   ```bash
   python PC_side.py
   ```
4. Select desired operational modes from the interactive interface (Object Detector, Telemeter, Light Detector, Combined Radar Scan, or Script Manager).

---

## Credits

Designed & Developed by:
- **Matty Rotman**
- **Hagai Josef**
