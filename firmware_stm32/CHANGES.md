# Firmware Modification & Implementation Log

**Project:** IoT Irrigation Firmware (STM32F401CCU6)  
**Date:** 2026-11-11  
**Module:** Quectel EC600N 4G LTE AT Command Driver (USART1 2-Way DMA)

---

## 1. Summary of Changes

| Target | File | Action | Purpose / Description |
|---|---|---|---|
| **Linker Script** | [`STM32F401XX_FLASH.ld`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/STM32F401XX_FLASH.ld) | **Fixed** | Removed unsupported `(READONLY)` keyword from `.ARM.extab`, `.ARM`, `.preinit_array`, `.init_array`, and `.fini_array` sections to resolve GCC 8.2 linker failure. |
| **Build System** | [`CMakeLists.txt`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/CMakeLists.txt) | **Updated** | Added `Drivers/EC600N/Src/ec600n.c` and `Drivers/EC600N/Src/ec600n_at.c` to `target_sources`, and `Drivers/EC600N/Inc` to `target_include_directories`. |
| **Driver Config** | [`Drivers/EC600N/Inc/ec600n_config.h`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Drivers/EC600N/Inc/ec600n_config.h) | **Created** | Configured buffer sizes (DMA RX/TX 512B, Ring buffer 2048B, line buffer 512B, response buffer 1024B), timeout limits, and USB CDC / printf debug switches. |
| **Low-Level Header** | [`Drivers/EC600N/Inc/ec600n_at.h`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Drivers/EC600N/Inc/ec600n_at.h) | **Created** | Declared low-level AT command engine, 2-way DMA buffers, software FIFO ring buffer, URC table, error codes, and HAL callback interfaces. |
| **Low-Level Source** | [`Drivers/EC600N/Src/ec600n_at.c`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Drivers/EC600N/Src/ec600n_at.c) | **Created** | Implemented non-blocking DMA TX, DMA RX with IDLE line detection (`HAL_UARTEx_ReceiveToIdle_DMA`), ring buffer, line parser, prompt `>` detector, URC router, UART error/overrun auto-recovery, and USB CDC debug logging. |
| **High-Level Header** | [`Drivers/EC600N/Inc/ec600n.h`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Drivers/EC600N/Inc/ec600n.h) | **Created** | Declared high-level user API: SIM status, 4G network registration, signal quality (dBm/bars), PDP context / APN, RTC time, ping test, TCP sockets, hardware MQTT client, HTTP(S) client, and SMS text mode. |
| **High-Level Source** | [`Drivers/EC600N/Src/ec600n.c`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Drivers/EC600N/Src/ec600n.c) | **Created** | Implemented all Quectel EC600N AT command routines and built-in URC dispatchers (`+QIURC: "recv"`, `+QIURC: "closed"`, `+QMTRECV:`, `+CMTI:`, `+CPIN:`, `+CEREG:`). |
| **Documentation** | [`Drivers/EC600N/README.md`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Drivers/EC600N/README.md) | **Created** | Quick-start guide, hardware wiring pinout, AT command mapping table, and usage examples. |
| **Actuator Control** | [`Core/Inc/irrigation_ctrl.h`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Core/Inc/irrigation_ctrl.h) | **Created** | Declared actuator state structure, safety interlock functions, and REST API processor. |
| **Actuator Source** | [`Core/Src/irrigation_ctrl.c`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Core/Src/irrigation_ctrl.c) | **Created** | Hardware driver for PB4 (pump) and PB5, PB8, PB9 (valves) with safety interlock and JSON REST parser. |
| **Application** | [`Core/Src/main.c`](file:///D:/Project_VSCode/IoT_Irrigation/firmware/Core/Src/main.c) | **Updated** | Integrated EC600N 4G driver, actuator initialization, safety interlock self-test, multi-topic MQTT dispatcher (control, action ACK, sensor sync, sync request), and ADC1 analog sensor reader. |
| **User Documentation** | [`INSTRUCTION_USAGE.md`](file:///D:/Project_VSCode/IoT_Irrigation/firmware/INSTRUCTION_USAGE.md) | **Created** | Comprehensive instruction guide covering hardware pinouts, safety interlock rules, REST payload schemas, driver API reference, multi-topic MQTT routing, and real-time WebSocket telemetry sync. |

---

## 2. Detailed Breakdown of Changes

### 2.1 Linker Script Incompatibility Fix
- **File:** [`STM32F401XX_FLASH.ld`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/STM32F401XX_FLASH.ld#L106-L150)
- **Problem:** When building with ARM GCC 8.2.1, the linker returned error:
  `non constant or forward reference address expression for section .ARM.extab`
- **Cause:** The `(READONLY)` section attribute was introduced in GCC 11+. GCC 8 fails on this keyword.
- **Resolution:** Removed `(READONLY)` from lines 106, 113, 122, 131, and 141 as instructed by ST's own comment inside the linker script.

### 2.2 2-Way DMA Implementation on USART1
- **Files:** [`Drivers/EC600N/Src/ec600n_at.c`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Drivers/EC600N/Src/ec600n_at.c), [`Drivers/EC600N/Inc/ec600n_at.h`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Drivers/EC600N/Inc/ec600n_at.h)
- **Reception (RX DMA + IDLE):**
  - Uses `HAL_UARTEx_ReceiveToIdle_DMA(&huart1, dma_rx_buf, sizeof(dma_rx_buf))`.
  - When the EC600N finishes transmitting a response or URC, the UART IDLE line event fires.
  - In `HAL_UARTEx_RxEventCallback()`, incoming bytes are copied into a 2048-byte circular ring buffer and DMA reception is immediately re-armed.
  - Supports both DMA Normal and DMA Circular modes without code modifications.
- **Transmission (TX DMA):**
  - Uses `HAL_UART_Transmit_DMA(&huart1, dma_tx_buf, len)`.
  - Transfers are hardware-offloaded to DMA2 Stream 7 with completion monitored via `HAL_UART_TxCpltCallback()`.
- **Fault Tolerance:**
  - Implemented `HAL_UART_ErrorCallback()` to clear `ORE` (overrun), `NE` (noise), and `FE` (framing) error flags and automatically restart reception, preventing the UART from hanging.
- **URC Separation:**
  - Asynchronous URC lines (e.g., `+QIURC:`, `+QMTRECV:`, `+CMTI:`) are dispatched directly to registered callbacks and filtered out of AT command response buffers.
- **Data Prompt Handling:**
  - Handles raw prompt `> ` without newlines (required for `AT+QISEND`, `AT+QMTPUBEX`, and `AT+CMGS`).

### 2.3 High-Level Quectel EC600N Features
- **Files:** [`Drivers/EC600N/Src/ec600n.c`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Drivers/EC600N/Src/ec600n.c), [`Drivers/EC600N/Inc/ec600n.h`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Drivers/EC600N/Inc/ec600n.h)
- **Supported Capabilities:**
  1. **System & SIM:** `AT`, `ATE0`, `ATI`, `AT+GSN` (IMEI), `AT+CIMI` (IMSI), `AT+QCCID` (ICCID), `AT+CPIN?` (SIM Ready/PIN/PUK).
  2. **Radio & Network:** `AT+CSQ` (RSSI, BER, dBm, 0–5 bars), `AT+CEREG?` (LTE registration), `AT+COPS?` (Operator name e.g., Viettel).
  3. **Data Connection:** `AT+QICSGP=1` (APN configuration), `AT+QIACT=1` (PDP activation), `AT+QIACT?` (IP query), `AT+QIDEACT=1`.
  4. **Ping & Clock:** `AT+QPING` (Ping 8.8.8.8), `AT+CCLK?` (RTC clock), `AT+QNTP` (Network time sync).
  5. **TCP Sockets:** `AT+QIOPEN`, `AT+QISEND`, `AT+QIRD`, `AT+QICLOSE`, with `+QIURC: "recv"` data notifications.
  6. **Hardware MQTT:** `AT+QMTCFG`, `AT+QMTOPEN`, `AT+QMTCONN`, `AT+QMTPUBEX`, `AT+QMTSUB`, `AT+QMTDISC`.
  7. **HTTP(S) Client:** `AT+QHTTPCFG`, `AT+QHTTPURL`, `AT+QHTTPGET`, `AT+QHTTPPOST`, `AT+QHTTPREAD`.
  8. **SMS (Text Mode):** `AT+CMGF=1`, `AT+CMGS` (Send SMS), `AT+CMGR` (Read SMS), `AT+CMGD` (Delete), `+CMTI:` incoming notification.
  9. **Power Management:** `AT+QPOWD=1` (Graceful power-down), `AT+CFUN=1,1` (Soft reboot).

### 2.4 Application Implementation in `main.c`
- **File:** [`Core/Src/main.c`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Core/Src/main.c#L102-L170)
- Demonstrates a complete sequence:
  1. Initializes the EC600N driver on `huart1`.
  2. Registers MQTT and SMS callbacks.
  3. Tests communication (`AT`) and disables echo (`ATE0`).
  4. Reads module metadata and verifies SIM card status.
  5. Waits for 4G LTE registration and prints signal strength (dBm & bars).
  6. Connects 4G data (PDP context with APN `v-internet`) and retrieves local IP.
  7. Synchronizes and prints network time.
  8. Pings Google DNS (`8.8.8.8`) to verify end-to-end internet connectivity.
  9. Runs `ec600n_process(&ec600n)` inside `while(1)` to service DMA reception and URCs non-blockingly.

### 2.5 Actuator Control (PB4, PB5, PB8, PB9) & Safety Interlock
- **Files:** [`Core/Inc/irrigation_ctrl.h`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Core/Inc/irrigation_ctrl.h), [`Core/Src/irrigation_ctrl.c`](file:///C:/Users/nguye/OneDrive/Desktop/IoT_Irrigation/firmware/Core/Src/irrigation_ctrl.c)
- **Pin Mapping:**
  - **PB4 (`motor_Pin`):** Motor Water Pump.
  - **PB5 (`valve1_Pin`):** Solenoid Valve 1.
  - **PB8 (`valve2_Pin`):** Solenoid Valve 2.
  - **PB9 (`valve3_Pin`):** Solenoid Valve 3.
- **Safety Interlock Rule:**
  - The motor water pump is **ONLY permitted to run when 1, 2, or 3 valves are open**.
  - If a command requests `pump: 1` with `0` valves open, the pump is automatically denied and kept `OFF`.
  - If all open valves are closed while the pump is running, the pump is automatically shut down immediately.
  - Hydraulic switching order is preserved: valves are opened *before* pump turns on; pump is stopped *before* valves close.
- **REST API Payload Processor:**
  - Supports standard backend JSON formats:
    - Object format: `{"pump": 1, "valve1": 1, "valve2": 0, "valve3": 0}` (or booleans `true`/`false`).
    - Array format: `{"pump": 1, "valves": [1, 0, 1]}`.
    - URL query format: `pump=1&valve1=1`.
  - Automatically produces JSON status/response strings for the backend.
- **Backend Communication Helpers:**
  - `irrigation_poll_backend_api()`: Polls backend endpoint using `ec600n_http_get()` and applies received control commands.
  - `irrigation_report_status_to_backend()`: Reports live actuator statuses back to backend using `ec600n_http_post()`.
  - Incoming SMS messages are routed directly to `irrigation_process_rest_payload()`.

### 2.6 Multi-Topic MQTT Architecture & Real-Time Sensor Telemetry
- **File:** [`Core/Src/main.c`](file:///D:/Project_VSCode/IoT_Irrigation/firmware/Core/Src/main.c)
- **Multi-Topic Routing:**
  - `irrigation/{device_id}/control` (Downlink): Receives relay switching commands for the motor pump (PB4) and 3 solenoid valves (PB5, PB8, PB9).
  - `irrigation/{device_id}/ack` (Uplink): Immediately returns the execution confirmation and updated hardware state back to the backend.
  - `irrigation/{device_id}/sensors` (Uplink): Periodically broadcasts (every 10s) live ADC sensor readings (PA0–PA3) and actuator statuses for real-time WebSocket dashboard sync.
  - `irrigation/{device_id}/sync_req` (Downlink): On-demand telemetry sync request from backend or web client.
- **Analog Sensor Acquisition:**
  - Reads 4 soil moisture sensors on ADC1 channels 0 to 3 (`PA0`, `PA1`, `PA2`, `PA3`) with channel switching and single-conversion sampling.
  - Packages sensor readings into JSON alongside cellular signal quality (`rssi_dbm`) and actuator states.
- **Code Refactoring (`ec600n_system_init`):**
  - Encapsulated entire 80+ line EC600N initialization sequence (driver init, callback registration, AT test, SIM verification, 4G registration, PDP activation, RTC sync, ping test, and MQTT multi-topic subscription) into a single clean `void ec600n_system_init(void)` function, streamlining `main()` down to a concise 2-step setup.

---

## 3. Build & Resource Verification

- **Compiler:** `arm-none-eabi-gcc 15.2.1 / 8.2.1`
- **Build System:** `CMake 3.22+` + `Ninja`
- **Build Status:** Clean compilation (`0 errors, 0 warnings`)
- **Memory Consumption:**
  - **Flash:** `64,184 bytes / 262,144 bytes (24.48%)`
  - **RAM:** `11,928 bytes / 65,536 bytes (18.20%)`

---

## 4. Full MQTT Backend Integration (2026-11-13)

### 4.1 Specification & Protocol Alignment
- **File Reference:** [`README_FIRMWARE_MQTT.md`](file:///D:/Project_VSCode/IOT_HVNN_VPS_MQTT/firmware_stm32/README_FIRMWARE_MQTT.md)
- **Broker:** `m12dfadd.ala.asia-southeast1.emqxsl.com:8883` (MQTTS TLS 1.2, SNI enabled)
- **SIM Card:** MobiFone (APN: `m-wap`)
- **Device ID:** `stm32_hvnn_test_01` | **Client ID:** `ec600n_stm32_hvnn_test_01`
- **Topics:**
  - Publish Telemetry: `iot/devices/stm32_hvnn_test_01/data` (QoS 1, retain: false)
  - Subscribe Commands: `iot/devices/stm32_hvnn_test_01/command` (QoS 1)
  - Subscribe Config: `iot/devices/stm32_hvnn_test_01/config` (QoS 1, retain: true)
  - Publish Status: `iot/devices/stm32_hvnn_test_01/status` (QoS 1, retain: true)
  - Publish Events: `iot/devices/stm32_hvnn_test_01/events` (QoS 1, retain: false)

### 4.2 Key Modifications
1. **LWT & Status Management (`ec600n_mqtt.c`, `ec600n.c`):**
   - Implemented `ec600n_mqtt_cfg_will()` using `AT+QMTCFG="will"` for LWT on topic `/status` with payload `"offline"`, QoS 1, retain = 1.
   - Automatically publishes `"online"` with QoS 1, retain = 1 upon connection ready.
2. **Telemetry Payload Formatter (`irrigation_ctrl.c`):**
   - Implemented `irrigation_build_telemetry_json()` formatting 100% compliant JSON containing `device_id`, `seq`, `recorded_at` (ISO 8601 UTC+7), `soil_pct` (4 calibrated values for [B-1, B-3, C-1, C-3]), `temp_c`, `rh_pct`, `vpd_kpa`, `tank_ok`, `pump_on`, `control_mode`, `rssi_dbm`, `rtc_time`, and 3 rows with `daily_l`, `flow_lpm`, and `mode`.
3. **Command Processor with Immediate Feedback (`irrigation_ctrl.c`, `main.c`):**
   - Handles 8 actions (`start`, `stop`, `pump_on`, `pump_off`, `set_mode`, `estop`, `clear_fault`) + `sync_rtc`.
   - Dispatches events to `iot/devices/stm32_hvnn_test_01/events`.
   - Immediately publishes updated telemetry back to `/data` after command execution for real-time Web HMI sync.
4. **Retain Config Parser (`irrigation_ctrl.c`):**
   - Safely parses and updates 16 configuration parameters without dynamic memory allocation.
5. **Memory & Build Status:**
   - Flash: `89,548 bytes / 262,144 bytes (34.16%)`
   - RAM: `14,672 bytes / 65,536 bytes (22.39%)`
   - Status: Clean build, 0 errors, 0 warnings.

