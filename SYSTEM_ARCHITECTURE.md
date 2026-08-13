# Final Try 2 – System Architecture Guide

This note explains how the MSP430G2553 firmware and the accompanying `welcome_back.py` desktop user interface cooperate, how each command travels from Python to the MCU, and which peripherals (timers, ADC, flash, LCD, UART, etc.) are engaged. It also documents the lightweight flash file system that stores scripts and text on the MCU.

---

## 1. High-Level Flow

```text
PC (welcome_back.py) ──UART──> MSP430 (main.c + halGPIO.c + api.c)
                                  │
                                  ├─ State machines (objects, telemeter, lights, scripts)
                                  ├─ Peripheral drivers (GPIO, timers, ADC, flash)
                                  └─ LCD UI feedback
```

1. The Python GUI opens a serial link (`Link` class) at 9600 bps and emits single-character opcodes like `"1"`, `"K"`, or `"N"`.
2. Those bytes arrive inside the MCU UART ISR (`USCI0RX_ISR` in `halGPIO.c`). The ISR updates state-machine variables (for instance `state_object_detector`) and wakes the main loop.
3. The main loop in `main.c` keeps a top-level state (`state`) and dispatches to the corresponding routine in `api.c`.
4. Each routine (object detector, telemeter, light detector, file mode, etc.) drives peripheral helpers declared in `halGPIO.c` and constants from `bsp_msp430x2xx.h`.
5. Results return to the PC through helper functions like `send_char_blocking`, the UART TX ISR (`USCI0TX_ISR`), or by storing files in the flash-based file system.

---

## 2. Python Instruction Set and MCU Reactions

| Python Action (menu / command) | UART Opcode | MCU Handler | Key Peripheral Use |
|--------------------------------|-------------|-------------|--------------------|
| **Return to idle** (sent before mode changes) | `"0"` | `USCI0RX_ISR` sets `state = state0` | LCD cleared, low-power mode re-entered |
| **Object Detector System** (`ui_objects_scan`) | `"1"` | `state = state1`; `object_detector()` runs | Servo scan via Timer1 PWM, ultrasonic timing via Timer2, ADC not used |
| **Telemeter** (`ui_telemeter`) | `"2"` | `state = state2`; `telemeter()` loop | Timer2 for distance, Timer1 PWM for servo positioning |
| **Light Sources Detector** (`ui_light_scan`) | `"3"` | `state = state3`; `light_detector()` | ADC10 configured for LDR channels, Timer1 triggers conversions |
| **Combined Light & Object Scan** (`ui_light_object_scan`) | `"4"` | `state = state4`; `light_object_detector()` | Concurrent use of ADC (lights) + timers (distance) + servo PWM |
| **File Mode** (`open_file_management_window`) | `"5"` | `state = state5`; script/file FSM | Flash file system access; UART file transfer protocol |
| **Execute Script** (`-EXECUTE-`) | `"P"` | ISR sets `file_execute_pending` | Filesystem loads script, opcodes executed with timers/ADC |
| **Upload File** (`-UPLOAD_*` buttons) | `"N"` followed by handshake | `file_rx_state` state machine | Flash erase, write, header creation |
| **Light Calibration** (`collect_light_calibration`) | `"J"` (start), `"3"` (return) | `state_light_detector = light_calibrate` | ADC readings, UART streaming |
| **Script Telemetry Commands** (`servo_deg`, `servo_scan`) | Script opcodes `0x06`, `0x07` (sent from file) | `script_fsm()` | Timer-based movement, distance sampling |
| **Quit** (GUI exit) | `"Q"` | ISR calls `exit(0)` | MCU resets to host |

**Note:** The Python side uses `Link.cmd(letter)` to send the opcode, then reads responses through `read_int_line()`, `read_float_line()`, or raw bytes depending on the task.

### 2.1 Object Detector Sequence (Opcode `"1"`)

1. **Python driver**: `ui_objects_scan()` gathers the mask distance, writes `'S'`, and then repeatedly calls `read_int_line()` to stream distances back. Angle bounds (`a_start`, `a_end`) are collected via `read_float_line()`.
2. **Wake-up**: `USCI0RX_ISR` sees `'S'`, sets `state_object_detector = detector_action`, and exits low-power mode with `__bic_SR_register_on_exit(LPM0_bits)`.
3. **Servo sweep**: `object_detector()` invokes `servo_scan(0, 180, 1)` inside `api.c`. That helper sets `Timer_1_CTL = MC_1 + Timer_1_SSEL2`, manipulates `Timer_1_CCR2`, and keeps a fixed 20 ms frame to position the servo for each degree between the commanded limits.
4. **Ultrasonic measurement**: `pwmOutTrigConfig()` primes `Timer_2_CCR1 = 10` for a 10 µs trigger pulse on P2.6. Echo rise/fall edges are captured by `Timer_1_CCTL1` (configured with `CAP | CCIE | CM_3`). The difference of consecutive captures (`echo_arr`) becomes the time-of-flight and is converted to centimetres in `servo_measure_distance()`.
5. **Reporting**: Distances are queued through `telemeter_distance_str[]` and moved out via `uart_send_distance_reading()` which hands control to the UART TX ISR. Python formats the samples, applies masking, and eventually plots them.

### 2.2 Light Detector Sequence (Opcode `"3"`)

1. **Command**: `ui_light_scan()` sends `'K'` after optional calibration (`'J'`).
2. **ADC engine**: When `state_light_detector = light_scan`, `light_detector()` calls `ADCsampLDRconfig()`, enabling ADC10, SMCLK clocking, and 64-cycle sampling. The watchdog is held in `WDTHOLD` to avoid resets during long scans.
3. **Channel selection**: `ADCconfigLDR1()` and `ADCconfigLDR2()` program `Adc_CTL1` to scan A0 (LDR1) then A3 (LDR2). Samples are averaged using `avg_sample`, `sample1`, and `sample2` for noise rejection.
4. **UART stream**: Each ADC result is translated into ASCII in `ldr_value_str[]` and transmitted through the TX ISR (`uart_send_ldr_reading()`). Python watches the stream, keeps degree indexing aligned, and filters hits via `LIGHT_LDR1_MAX_COUNTS` and the consecutive-reading guard (`held`).

### 2.3 Combined Light + Object Scan (Opcode `"4"`)

1. **Launch**: `ui_light_object_scan()` emits `'X'`; the ISR marks `state_light_object_detector = light_object_scan`.
2. **Dual measurement loop**: The foreground routine pairs each ultrasonic reading (`read_int_line()` from Python’s perspective) with the latest LDR index, discarding the first five iterations while the servo stabilises.
3. **Shared peripherals**:
  * Servo PWM reuses `Timer_1_CCR2` just like the object-only mode.
  * Ultrasonic timing reuses the Timer2 trigger and Timer1 capture path. Distances above the object mask are forced to zero before transmission.
  * ADC sampling continues in the background so LDR raw counts are ready when `measure_two_ldr_samples()` is called.
4. **Data fusion**: `extract_objects()` groups contiguous distance samples into objects, computing median distance (`rho`), angle (`phi`), and width (based on span and `hcsr04_half_angle()`). Python then calls `plot_objects_and_lights_semicircle()` to overlay object clusters with light midpoints returned from the LDR logic.

---

## 3. MCU Peripheral Configuration Summary

### 3.1 GPIO and Board Support (`bsp.c`, `bsp_msp430x2xx.h`)
* `GPIOconfig()` disables the watchdog, configures push buttons `PB0/PB1` as inputs with interrupts, sets up LDR pins as analog inputs, servo PWM pins as alternate function outputs, ultrasonic trigger pins, and the LCD control/data lines.
* Constants in `bsp_msp430x2xx.h` map pins and define flash segment addresses used by the filesystem (e.g., `FS_STORAGE_BASE = 0xF000`).

### 3.2 Timers (`halGPIO.c`)
* **Timer1 (TA1)**
  * `servo_apply_pulse_width()` sets `Timer_1_CCR0 = 20000` and `Timer_1_CCTL2 = OUTMOD_7` to produce a 50 Hz PWM for the servo (1 MHz SMCLK → 20 ms period).
  * `TIMER1config()` enables up mode; `enable_timerA1()` and `Timer_1_ISR` support capture/compare for echo measurements when `ISR_FLAG` indicates the ultrasonic role.
* **Timer2 (TA0)**
  * `pwmOutTrigConfig()` sets CCR0 for 65,535 cycle PWM used as the ultrasonic trigger.
  * `TIMER2config()` sets an up/down mode with interrupts to handle script delays (default 500 ms when `d = 50`).
  * `Timer_2_ISR` manages generic delay ticks; `timer_delay_ticks()` runs blocking delays by entering low-power mode until the ISR clears `timer_delay_done`.

### 3.3 ADC10
* `ADCsampLDRconfig()` powers up the ADC, selects reference, and enables channels `A0` (LDR1) and `A3` (LDR2).
* `ADCconfigLDR1()` / `ADCconfigLDR2()` switch the input when scripts or combined scans demand each sensor.
* Sampling occurs by enabling `Adc_CTL0` bits (`Adc_ON`, `ENC`, `ADC_SC`). Results are read from `Adc_Mem` (10-bit).

### 3.4 UART
* `commConfig()` initializes USCI_A0 at 9600 baud (SMCLK / 104), enables TX and RX interrupts.
* `USCI0RX_ISR` ingests incoming bytes; `USCI0TX_ISR` drains buffers for telemeter distances, angles, LDR values, calibration, and file transfer data.
* Helper functions (`send_char`, `send_char_blocking`, `uart_send_ldr_reading`, etc.) schedule transmissions by loading the TX buffer and enabling the interrupt.

### 3.5 LCD
* `lcd_init()` sets 4-bit mode, configures RS/RW/E lines, and writes standard init commands.
* Higher-level wrappers in `api.c` (e.g., `lcd_puts`, `lcd_cursor2`, `lcd_clear`) show status messages like "Main Menu" and sensor feedback.

### 3.6 Flash Memory (Filesystem)
* Flash Info and main segments are defined in `bsp_msp430x2xx.h`:
  * Directory info stored in segments starting at `FS_INFO_SEGMENT_BASE = 0x1080`.
  * File payloads stored at `FS_STORAGE_BASE = 0xF000` covering four 512-byte segments.
* `flash_erase_segment()` erases aligned 512-byte blocks using FCTL registers.
* `flash_write_bytes()` writes sequential bytes with interrupts disabled and the flash unlocked.
* `flash_write_word()` / `flash_read_word()` provide convenience helpers.

---

## 4. Flash File System Design (`api.c`, `halGPIO.h`)

### 4.1 Data Structures
* `FileDescriptor` (RAM) – holds file attributes returned to the host.
* `PackedFileEntry` (RAM) – 6-byte structure mirrored in flash directories.
* `FileHeader` (flash) – packed header preceding each payload (magic byte, type, name length, reserved byte, payload length).

`PackedFileEntry` field layout:

| Field | Bytes | Description |
|-------|-------|-------------|
| `start_offset` | 2 | Offset from `FS_STORAGE_BASE` where the on-flash header starts |
| `stored_length` | 2 | Header size + payload length (used to skip to the next file) |
| `type` | 1 | Mirrors `FileType` enum (`0` none, `1` script, `2` text) |
| `header_size` | 1 | Number of bytes between `start_offset` and payload start |

### 4.2 Layout
```
+----------------------+-------------------------------------------+
| Directory segments   | FS_MAX_FILES entries (mirrored copies)    |
| Info segment         | Active directory index (0..2)             |
| Storage segments     | File headers + payloads (aligned)         |
+----------------------+-------------------------------------------+
```

* `FS_STORAGE_SEGMENT_COUNT = 4` segments → 2048 bytes total storage.
* `fs_align_offset()` aligns new files on 2-byte boundaries.
* Directory entries hold offsets and lengths so payloads can be relocated or cleaned by `fs_format()`.
* `FS_INFO_ACTIVE_SEG_ADDR = 0x10C0` stores which of the three info segments (`FS_INFO_SEGMENT_BASE + n * 0x40`, for `n = 0..2`) should be treated as authoritative. The current firmware keeps using the same segment once it has been selected, but the index allows future wear-levelling schemes.

### 4.3 Operations
* **Initialization (`fs_init`)**
  * Reads the active directory segment; if invalid, resets to segment 0 and erases the info segment.
  * Loads directory entries into `g_directory` and computes `g_next_free_offset`.

* **Store File (`fs_store_file`)**
  * Validates type and name, computes header size, aligns storage, allocates directory slot, writes header/payload.
  * Updates directory entry fields and commits the directory via `fs_commit_directory()` which writes the active segment and toggles dirty flags.

Detail of `fs_store_file()` write path:

1. `fs_calc_header_size()` returns the packed header size (name padded to keep `payload_length` word-aligned).
2. `fs_align_offset()` rounds `g_next_free_offset` up to the next even word boundary and checks it against `FS_STORAGE_SIZE`. If the file will not fit, `fs_format()` erases all storage segments and restarts allocation.
3. `fs_find_free_entry()` scans `g_directory` for a slot with `type == FILE_TYPE_NONE`. When no slot is free, the filesystem is reformatted to clear space.
4. `fs_internal_write_header()` writes the `FileHeader` into flash using `flash_write_bytes()`, ensuring the code executes with flash write mode enabled (`FCTL1 = FWKEY + WRT`).
5. `fs_copy_payload()` streams the caller payload to flash; failure leaves the directory untouched so partial files never appear.
6. RAM copies of directory metadata are updated (`start_offset`, `stored_length`, etc.), `g_next_free_offset` advances, and `fs_commit_directory()` persists the table.

`fs_commit_directory()` performs:

1. Compute `dir_addr = FS_INFO_SEGMENT_BASE + g_active_directory_segment * FS_INFO_SEGMENT_SIZE` (each info segment is 0x40 bytes).
2. Prepare a 64-byte buffer that begins with `FS_DIRECTORY_MAGIC`, version, and the two-byte `g_next_free_offset`, followed by all `PackedFileEntry` structures.
3. Erase that info segment (`flash_erase_segment(dir_addr)`) and rewrite it with the buffer.
4. Lock flash again (`FCTL3 = FWKEY + LOCK`) and clear `g_directory_dirty`.

* **Read File (`fs_read_file_descriptor` + `fs_read_file_payload`)**
  * Accesses header in flash, copies metadata and payload to caller buffers (used when scripts execute or PC downloads entries).

* **Delete / Format (`fs_delete_file`, `fs_format`)**
  * Zeros directory entries or erases entire storage segments when space runs out or scripts request a clean slate.

* **Allocation API (`fs_allocate_region`, `fs_finalize_region`)**
  * Used by the file transfer state machine in `halGPIO.c`: once the host sends size metadata, the MCU reserves space, streams bytes into flash via `flash_write_bytes`, and finalizes the directory entry.

During an upload the UART RX ISR (`USCI0RX_ISR`) cycles through the following states:

1. `file_rx_wait_type` – accept `'S'` or `'T'`, mirror it into `file_rx_target_type`, and ACK with `'s'` or `'t'`.
2. `file_rx_wait_name_len` / `file_rx_receive_name` – cache file names up to `FS_FILE_NAME_MAX_LEN - 1` bytes into `file_rx_name[]`.
3. `file_rx_wait_len_low` / `file_rx_wait_len_high` – assemble the 16-bit payload size and transition to `file_rx_allocate_region`.
4. Foreground code calls `fs_allocate_region()`, stores the returned offset in `file_rx_start_offset`, and replies `'r'` to the host.
5. `file_rx_receive_payload` – buffer up to 16 incoming bytes in `file_rx_chunk[]`, writing them through `flash_write_bytes()` whenever the buffer fills (or on the final chunk). Each write advances `file_rx_write_address`.
6. When `file_rx_received == file_rx_expected_length`, the ISR sets `file_rx_complete = 1` and wakes the file-mode task to call `fs_finalize_region()` (which copies header metadata, marks the directory dirty, and commits).

### 4.5 Script Payload Encoding

Scripts are stored as newline-delimited hex in the PC GUI, but the MCU ultimately executes raw bytes. A companion decoder (`decoder.py`) demonstrates how 16-bit words map back to ASCII instructions:

```
Decodes a block of 16-bit hexadecimal words into readable ASCII text.

HOW THE ENCODING WORKS:
-----------------------
Each 16-bit value (word) represents two ASCII characters, but stored
in little-endian byte order. This means the low byte comes first.

Example:
  0x7374 → bytes are 0x74 ('t') and 0x73 ('s')
       → represents the characters "ts"

Decoding Steps:
  1. Read each 16-bit hex word (e.g. 0x7374)
  2. Split into two bytes:
     - low_byte = rightmost 8 bits (word & 0xFF)
     - high_byte = leftmost 8 bits ((word >> 8) & 0xFF)
  3. Reverse the byte order (low, then high)
  4. Convert each byte to its ASCII character
  5. Skip non-printable characters (like 0x00 or 0xFFFF terminators)
```

When scripts are uploaded, the MCU receives the already-encoded ASCII bytes (after the Python GUI converts human-readable opcodes via `command_encoder`). They are written to flash verbatim. The decoder is useful when you dump flash contents and wish to confirm the embedded instructions.

### 4.4 Host Protocol
1. PC sends `"N"` to start an upload; MCU replies with `"n"` and transitions to `file_rx_wait_type`.
2. Type byte (`'S'` for script, `'T'` for text) arrives; handshake acknowledges (`'s'` / `'t'`).
3. Name length, name bytes, payload length (LSB/MSB) flow.
4. MCU allocates space, returns `"r"` (ready) or `"E"` (error).
5. Payload arrives in 32-byte chunks; MCU writes to flash.
6. Completion handshake `"K"` signals success.

---

## 5. Script Instruction Execution

Scripts uploaded by the PC consist of newline-delimited hex opcodes (`command_encoder` in Python translates human-readable commands). During execution (`script_fsm()` within `state5`):

| Opcode | Python Name | MCU Action | Peripherals |
|--------|-------------|------------|-------------|
| `0x01` | `inc_lcd` | Increment LCD character display | LCD writes via `lcd_data`
| `0x02` | `dec_lcd` | Decrement LCD char | LCD
| `0x03` | `rra_lcd` | Rotate LCD characters | LCD
| `0x04` | `set_delay` | Update global `d`; reconfigures Timer2 via `TIMER2config()` | Timer2
| `0x05` | `clear_lcd` | Calls `lcd_clear()` | LCD
| `0x06` | `servo_deg angle` | Sets servo to angle, measures distance; responses sent through UART | Timer1 PWM + Timer2 pulse measurement + UART
| `0x07` | `servo_scan a1 a2` | Sweeps between angles, collects 32-step distances | Timer1 PWM, Timer2 capture, UART streaming
| `0x08` | `sleep` | Returns MCU to low-power mode | LPM0/LPMx entry

The script engine uses the same utility functions shared with manual modes, ensuring consistent behavior between direct PC control and stored sequences.

---

## 6. Power and Low-Power Modes

* The main loop and many blocking helpers call `enterLPM(lpm_mode)` to sleep until an interrupt occurs.
* `PBs_handler` (push-button ISR) clears the debounce, performs UI actions, and exits low-power mode using `LPMx_EXIT` macros.
* Timer, ADC, and UART ISRs also invoke `__bic_SR_register_on_exit(LPM0_bits)` to resume foreground processing.

---

## 7. Putting It All Together

1. **Startup**: `main()` initializes globals, runs `fs_init()` to bring up the filesystem, configures hardware, and displays the main menu.
2. **User selects a feature** in the Python GUI → command byte travels over UART.
3. **ISR switches state**, wakes main loop → appropriate routine runs (object detection, telemeter, etc.).
4. **Timers/ADC/LCD operate** according to the mode. Data is streamed back (e.g., distance samples, light readings) with color-coded logging handled by Python.
5. **File mode** allows uploading scripts/text, reading directories, and executing scripts entirely autonomously on the MCU.

This markdown should serve as a reference when onboarding new contributors, preparing documentation, or validating the full software stack against hardware behavior.
