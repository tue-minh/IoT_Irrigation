# Sơ đồ chân & Hướng dẫn hàn mạch (`STM32F401RCT6` + `ESP32` + `EC600N 4G`)

Tài liệu đối chiếu trực tiếp từ mã nguồn firmware hiện tại:
- `firmware_stm32`: [main.h](Core/Inc/main.h), [gpio.c](Core/Src/gpio.c), [adc.c](Core/Src/adc.c), [i2c.c](Core/Src/i2c.c), [usart.c](Core/Src/usart.c), [esp32_link.c](Core/Src/esp32_link.c)
- `ESP_OTA_STM32`: [config.h](../ESP_OTA_STM32/src/config.h)

---

## 1. Sơ đồ khối tổng quan

```mermaid
flowchart LR
    ESP["ESP32-WROOM-32D<br/>(WiFi OTA + SWD Bridge)"]
    STM["STM32F401RCT6<br/>(Controller chính)"]
    EC["Quectel EC600N<br/>(Modem 4G LTE)"]
    SEN["Cảm biến<br/>4x Độ ẩm đất + AHT30"]
    RLY["4x Relay<br/>Bơm + 3 Van"]
    PWR["Nguồn hệ thống<br/>3.3V / 3.8-4.2V (>=2A) / 5V"]

    ESP <-->|"SWDIO (GPIO18-PA13)<br/>SWCLK (GPIO19-PA14)"| STM
    ESP -->|"GPIO26 -> PA5"| STM
    STM -->|"PA4 -> GPIO25"| ESP
    STM -->|"PA6 (OD) -> EN"| ESP

    STM <-->|"USART1 115200<br/>PA9(TX)-RXD, PA10(RX)-TXD"| EC
    STM -->|"PA8 (OD, No-Pull) -> RESET_N"| EC

    SEN -->|"PA0..PA3 (ADC1)<br/>PB6/PB7 (I2C1)"| STM
    STM -->|"PB4, PB5, PB8, PB9"| RLY
    PWR -.->|"Chung GND toàn mạch"| ESP & STM & EC & SEN & RLY
```

---

## 2. Bảng đấu nối `STM32F401RCT6` $\leftrightarrow$ `ESP32`

| STM32F401 Pin | Nhãn / Chế độ STM32 | Hướng | ESP32 Pin | Nhãn / Chế độ ESP32 | Chức năng & Lưu ý hàn |
|---|---|---|---|---|---|
| **PA13** | `SYS_JTMS-SWDIO` | $\leftrightarrow$ | **GPIO18** | `SWD_PIN_SWDIO` | Dữ liệu nạp/verify SWD — **dây càng ngắn càng tốt (< 10–15 cm)** |
| **PA14** | `SYS_JTCK-SWCLK` | $\leftrightarrow$ | **GPIO19** | `SWD_PIN_SWCLK` | Xung nhịp SWD — đi song song sát GND, tránh đi sát dây relay/nguồn |
| **PA4** | `PING_ESP32` (`OUTPUT_PP`, mặc định `LOW`) | $\rightarrow$ | **GPIO25** | `STM32_STATUS` (`INPUT_PULLDOWN`) | `HIGH` = STM32 báo EC600N đang lỗi cần reset; `LOW` = bình thường |
| **PA5** | `ESP32_STATUS` (`EXTI Rising`, `PULLDOWN`) | $\leftarrow$ | **GPIO26** | `PING_STM32` (`OUTPUT`, mặc định `LOW`) | ESP32 phát xung `HIGH` `300ms` để kích STM32 reset EC600N |
| **PA6** | `ESP32_RESET` (`OUTPUT_OD`, `NOPULL`, nghỉ `Hi-Z`) | $\rightarrow$ | **EN** | Reset cứng ESP32 | STM32 kéo `LOW` `80ms` khi cần reset ESP32. **Không gắn kéo lên ngoài của STM32** (dùng kéo lên sẵn trên ESP32) |
| **NRST** | Reset phần cứng STM32 | — | *(Không bắt buộc)* | `STM32_NRST_PIN = -1` | Hiện firmware nạp & reset STM32 qua SWD (`AIRCR.SYSRESETREQ`), không cần nối `GPIO21` |
| **GND** | Ground | $\leftrightarrow$ | **GND** | Ground | **Bắt buộc nối chung mass thật chắc chắn** |

---

## 3. Bảng đấu nối `STM32F401RCT6` $\leftrightarrow$ `Quectel EC600N 4G`

| STM32F401 Pin | Nhãn / Chế độ STM32 | Hướng | EC600N Pin | Chức năng & Lưu ý phần cứng |
|---|---|---|---|---|
| **PA9** | `USART1_TX` (`AF7`, DMA2 Stream 7) | $\rightarrow$ | **UART_RXD** | Gửi lệnh AT (`115200 8N1`). Lưu ý mức logic **1.8V** của EC600N (qua mạch chuyển mức 3.3V $\leftrightarrow$ 1.8V nếu bo EC600N chưa tích hợp sẵn) |
| **PA10** | `USART1_RX` (`AF7`, DMA2 Stream 2) | $\leftarrow$ | **UART_TXD** | Nhận phản hồi AT / URC (`115200 8N1`) |
| **PA8** | `EC600N_RESET` (`OUTPUT_OD`, `NOPULL`, nghỉ `Hi-Z`) | $\rightarrow$ | **RESET_N** | Kéo `LOW` `250ms` để reset cứng EC600N. Nối thẳng an toàn vì `PA8` là Open-Drain + No-Pull (không đẩy 3.3V). **Tuyệt đối KHÔNG câu thêm điện trở kéo lên 3.3V vào dây này!** |
| **VBAT / VCC** | — | — | **VBAT (3.8V–4.2V)** | Cấp nguồn riêng chịu tải đỉnh **$\ge 2\text{A}$**; hàn **tụ lọc $\ge 1000\mu\text{F}$ + tụ gốm $100\text{nF}$** sát chân nguồn EC600N để tránh sụt áp lúc phát sóng 4G |
| **GND** | Ground | $\leftrightarrow$ | **GND** | Nối chung mass sao (star ground) với STM32 và nguồn chính |

---

## 4. Bảng đấu nối `STM32F401RCT6` $\leftrightarrow$ Cảm biến

| STM32F401 Pin | Nhãn / Chế độ STM32 | Kết nối ngoài | Ghi chú kỹ thuật |
|---|---|---|---|
| **PA0** | `humidity_sensor1` (`ADC1_IN0`, Analog `NOPULL`) | Cảm biến ẩm đất **S1 (Hàng B - Chậu B-1)** | Dải 0–3.3V (không đưa quá 3.3V vào chân ADC) |
| **PA1** | `humidity_sensor2` (`ADC1_IN1`, Analog `NOPULL`) | Cảm biến ẩm đất **S2 (Hàng B - Chậu B-3)** | Nt |
| **PA2** | `humidity_sensor3` (`ADC1_IN2`, Analog `NOPULL`) | Cảm biến ẩm đất **S3 (Hàng C - Chậu C-1)** | Nt |
| **PA3** | `humidity_sensor4` (`ADC1_IN3`, Analog `NOPULL`) | Cảm biến ẩm đất **S4 (Hàng C - Chậu C-3)** | Nt |
| **PB6** | `I2C1_SCL` (`AF4_I2C1`, `AF_OD`, `NOPULL`, 100 kHz) | **AHT30 SCL** | Cần trở kéo lên **4.7 kΩ lên 3.3V** (nếu module AHT30 chưa có sẵn) |
| **PB7** | `I2C1_SDA` (`AF4_I2C1`, `AF_OD`, `NOPULL`, 100 kHz) | **AHT30 SDA** | Cần trở kéo lên **4.7 kΩ lên 3.3V** (nếu module AHT30 chưa có sẵn) |

> **Lưu ý:** Cảm biến đất nối chung nguồn/GND sạch (tốt nhất 3.3V ổn định nếu cảm biến hỗ trợ 3.3V) để hạn chế sụt áp tham chiếu khi đóng relay.

---

## 5. Bảng đấu nối `STM32F401RCT6` $\leftrightarrow$ Relay Bơm & Van (`HIGH` = Bật/Mở)

| STM32F401 Pin | Nhãn / Chế độ STM32 | Thiết bị chấp hành | Mức kích hoạt |
|---|---|---|---|
| **PB4** | `motor` (`OUTPUT_PP`, mặc định `LOW`) | **Rơ-le Máy Bơm (Pump)** | `HIGH` = Bật bơm, `LOW` = Tắt |
| **PB5** | `valve1` (`OUTPUT_PP`, mặc định `LOW`) | **Rơ-le Van 1 (Hàng A)** | `HIGH` = Mở van, `LOW` = Đóng |
| **PB8** | `valve2` (`OUTPUT_PP`, mặc định `LOW`) | **Rơ-le Van 2 (Hàng B)** | `HIGH` = Mở van, `LOW` = Đóng |
| **PB9** | `valve3` (`OUTPUT_PP`, mặc định `LOW`) | **Rơ-le Van 3 (Hàng C)** | `HIGH` = Mở van, `LOW` = Đóng |

> Nếu dùng module relay kích mức `LOW` hoặc kích qua transistor/optocoupler cần chú ý logic mạch đệm ngoài phải cho **cuộn relay tắt hoàn toàn khi chân PB4/PB5/PB8/PB9 đang ở mức `LOW` lúc khởi động**. Với tải cảm (van solenoid/bơm), nên gắn diode dập xung ngược (flyback) hoặc mạch snubber RC ở tiếp điểm để tránh nhiễu EMI làm reset/rớt SWD hoặc treo I2C.

---

## 6. Chân hệ thống, Thạch anh, USB & Đèn báo

| MCU | Chân | Chức năng | Ghi chú |
|---|---|---|---|
| **STM32F401** | **PC13** | `LED_MCU` (`OUTPUT_PP`) | LED Heartbeat (nháy lúc boot 1s, sau đó đảo trạng thái mỗi 1s) |
| **STM32F401** | **PA11 / PA12** | `USB_OTG_FS_DM / DP` | Cổng USB CDC xem log debug (`debug`, `status`, `dfu`) & nạp USB DFU |
| **STM32F401** | **PH0 / PH1** | `OSC_IN / OSC_OUT` | Thạch anh ngoài **HSE 25 MHz** |
| **STM32F401** | **PC14 / PC15** | `OSC32_IN / OSC32_OUT` | Thạch anh ngoài **LSE 32.768 kHz** cho RTC |
| **ESP32** | **GPIO2** | `LED_PIN` | Tắt = mất WiFi; sáng 2.5s = vừa nối WiFi; sáng tĩnh = có WiFi chưa có MQTT; nháy chậm 700ms = MQTT OK |

---

## 7. Checklist kiểm tra bằng đồng hồ trước khi cấp điện

1. **Thông mạch & chống chập nguồn:** Đo kiểm `3.3V–GND`, `5V–GND`, `VBAT(EC600N)–GND` không bị chập; kiểm tra **GND giữa STM32, ESP32, EC600N và khối nguồn đã thông mạch**.
2. **An toàn chân Reset (`PA6`, `PA8`):** Đảm bảo không hàn nhầm trở kéo lên `3.3V` vào dây `PA8 ↔ EC600N RESET_N` (miền 1.8V); không chập `PA6` sang `3.3V` trực tiếp.
3. **Đường SWD (`PA13/GPIO18`, `PA14/GPIO19`):** Dây ngắn (< 10–15 cm), không chéo sang dây công suất bơm/van; nếu thường xuyên rớt `verify`, thêm điện trở nối tiếp nhỏ (`22–100 Ω`) trên `SWCLK`/`SWDIO` hoặc đi dây GND bọc sát cặp SWD.
4. **Đường I2C AHT30 (`PB6`, `PB7`):** Đo trở kéo lên `3.3V` đạt khoảng `4.7 kΩ` (từ `2.2 kΩ` đến `10 kΩ`).
5. **Nguồn cấp:**
   - STM32 & ESP32: `3.3V` sạch, dòng cấp $\ge 500\text{mA}$ (khuyên dùng $\ge 1\text{A}$ riêng cho ESP32 + STM32 với tụ $470\mu\text{F} + 100\text{nF}$ ngay sát chân nguồn ESP32 để WiFi phát không gây sụt áp rớt SWD).
   - EC600N: `3.8V–4.2V` dòng đỉnh $\ge 2\text{A}$ + tụ $\ge 1000\mu\text{F}$.
