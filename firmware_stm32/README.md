# Tài liệu Kiến trúc & Chức năng Firmware STM32F401 — Hệ thống IoT Tưới Nông Nghiệp Thông Minh

**Thiết bị:** STM32F401CCU6 (BlackPill Core ARM Cortex-M4 @ 84MHz, 256KB Flash, 64KB RAM)  
**Modem truyền thông:** Quectel EC600N 4G LTE Cat 1 (USART1 DMA 2 chiều)  
**Nền tảng Cloud:** EMQX Cloud MQTT Broker (TLS 1.2 MQTTS, Port 8883)  
**Cảm biến tích hợp:** 4 Cảm biến điện dung độ ẩm đất (PA0..PA3) + AHT30 Nhiệt độ & Độ ẩm không khí (I2C1)  
**Cơ cấu chấp hành:** Động cơ Bơm tưới (PB4) + 3 Van điện từ 3 hàng cây (PB5, PB8, PB9)  
**Giao tiếp máy tính:** USB CDC Virtual COM Port (CLI Terminal & Debugger)  

---

## 1. Sơ đồ phần cứng & Kết nối chân (Pinout Mapping)

| Chân MCU | Chức năng ngoại vi | Thiết bị kết nối | Mô tả hoạt động |
|---|---|---|---|
| **PA0** | ADC1_IN0 | Cảm biến độ ẩm đất Hàng A (S1) | Đo điện dung analog (0 – 3.3V) |
| **PA1** | ADC1_IN1 | Cảm biến độ ẩm đất Hàng A (S2) | Đo điện dung analog (0 – 3.3V) |
| **PA2** | ADC1_IN2 | Cảm biến độ ẩm đất Hàng B (S3) | Đo điện dung analog (0 – 3.3V) |
| **PA3** | ADC1_IN3 | Cảm biến độ ẩm đất Hàng C (S4) | Đo điện dung analog (0 – 3.3V) |
| **PB6** | I2C1_SCL | Cảm biến AHT30 (SCL) | Xung nhịp I2C 100kHz, Pull-up nội |
| **PB7** | I2C1_SDA | Cảm biến AHT30 (SDA) | Đường dữ liệu I2C, Pull-up nội |
| **PA9** | USART1_TX (DMA2_Stream7) | EC600N UART_RXD | Truyền lệnh AT non-blocking qua DMA |
| **PA10** | USART1_RX (DMA2_Stream2) | EC600N UART_TXD | Nhận URC & Response qua DMA IDLE |
| **PB4** | GPIO Output | Rơ-le Động cơ Bơm (Motor) | Mức HIGH = Bật bơm, LOW = Tắt bơm |
| **PB5** | GPIO Output | Rơ-le Van điện từ Hàng 1 (V1) | Mức HIGH = Mở van, LOW = Đóng van |
| **PB8** | GPIO Output | Rơ-le Van điện từ Hàng 2 (V2) | Mức HIGH = Mở van, LOW = Đóng van |
| **PB9** | GPIO Output | Rơ-le Van điện từ Hàng 3 (V3) | Mức HIGH = Mở van, LOW = Đóng van |
| **PA11** | USB_OTG_FS_DM | Cổng Micro-USB (D-) | USB CDC Virtual COM / DFU Bootloader |
| **PA12** | USB_OTG_FS_DP | Cổng Micro-USB (D+) | USB CDC Virtual COM / DFU Bootloader |
| **PA13** | SYS_JTMS-SWDIO | ESP32 GPIO18 (`SWDIO`) | Nạp firmware & debug STM32 qua SWD từ xa |
| **PA14** | SYS_JTCK-SWCLK | ESP32 GPIO19 (`SWCLK`) | Xung nhịp SWD từ ESP32 |
| **PA4** | GPIO Output (`PING_ESP32`) | ESP32 GPIO25 (`STM32_STATUS`) | `LOW` = bình thường; kéo `HIGH` liên tục khi EC600N retry `30s` lần đầu thất bại (chờ ESP32 gửi xung reset) |
| **PA5** | GPIO EXTI9_5 Rising (`ESP32_STATUS`, Pulldown) | ESP32 GPIO26 (`PING_STM32`) | Nhận xung `HIGH` từ ESP32 để kích hoạt reset phần cứng modem EC600N (cooldown `1000ms`) |
| **PA6** | GPIO Output Open-Drain (`ESP32_RESET`) | ESP32 `EN` | Giữ `HIGH` ở chế độ bình thường (chỉ dùng kéo `LOW` `80ms` khi gọi `esp32_link_trigger_esp32_reset()`) |
| **PA8** | GPIO Output Pull-Up (`EC600N_RESET`) | EC600N `RESET_N` (qua IC đệm 3.3V→1.8V) | Mức nghỉ `HIGH`; kéo `LOW` `250ms` để reset cứng modem EC600N rồi re-init driver |
| **PC13** | GPIO Output | LED Tích hợp trên board | Heartbeat LED (nhấp nháy 1s/lần) |
| **PC14** | RCC_OSC32_IN | Thạch anh LSE 32.768kHz | Bộ dao động ngoài chính xác cho RTC phần cứng |
| **PC15** | RCC_OSC32_OUT | Thạch anh LSE 32.768kHz | Bộ dao động ngoài chính xác cho RTC phần cứng |

---

## 2. Hệ thống Chế độ Kép & Giao diện Dòng lệnh (USB CDC CLI)

Firmware hỗ trợ **chuyển đổi động 2 chế độ vận hành** và **chuyển sang nạp code DFU** ngay trong lúc đang chạy thông qua cổng USB ảo mà không cần biên dịch lại hay can thiệp phần cứng.

```
       +-------------------------------------------------------+
       |             STM32F401 Runtime Firmware                |
       |                                                       |
       |   [ Cổng USB CDC Virtual COM: Nhận lệnh từ User ]      |
       +---------------------------+---------------------------+
                                   |
         +-------------------------+-------------------------+
         | Gõ 'debug'              | Gõ 'normal'             | Gõ 'dfu'
         v                         v                         v
+------------------+     +--------------------+     +-------------------+
|  SENSOR DEBUG    |     | NORMAL PRODUCTION  |     |  USB DFU BOOT     |
|  - Tắt 4G EC600N |     | - Bật 4G EC600N    |     | - Set BKP0R Flag  |
|  - Log 4 cảm     |     | - MQTTS EMQX 8883  |     | - System Reset    |
|    biến đất      |     | - Gửi Telemetry    |     | - Nhảy vào ST ROM |
|  - Log AHT30/VPD |     | - Nhận lệnh Web    |     |   để nạp firmware |
+------------------+     +--------------------+     +-------------------+
```

### 2.1 Bảng lệnh CLI tương tác qua Serial Terminal

Mở bất kỳ phần mềm Serial Monitor (VSCode Serial Monitor, Arduino IDE, PuTTY, Tera Term, Hercules,... chọn Baudrate bất kỳ, ví dụ 115200) và gõ lệnh:

| Câu lệnh | Chức năng chi tiết |
|---|---|
| **`debug`** hoặc **`test`** | **Kích hoạt Chế độ Test Cảm biến:** Tạm dừng modem EC600N 4G, bắt đầu đọc và in liên tục thông số 4 cảm biến đất (ADC Raw + %) và cảm biến AHT30 (Nhiệt độ, Độ ẩm, VPD) định kỳ mỗi 1 giây qua USB. |
| **`normal`** hoặc **`run`** | **Kích hoạt Chế độ Chạy thật:** Khởi động modem EC600N 4G LTE, cấu hình APN, kích hoạt PDP context, kết nối MQTT Broker EMQX qua cổng bảo mật 8883 (TLS 1.2), gửi dữ liệu định kỳ và xử lý lệnh điều khiển từ xa. |
| **`dfu`** hoặc **`boot`** | **Reboot sang USB DFU Bootloader:** Ghi mã cờ `0xDEADBEEF` vào thanh ghi `RTC->BKP0R`, thực hiện Software Reset và nhảy thẳng vào ROM Bootloader của ST. Thiết bị nhận diện là `STM32 BOOTLOADER` trên PC để nạp firmware mới. |
| **`status`** | **Xem chẩn đoán hệ thống:** In chế độ đang chạy, thời gian uptime, thời gian RTC phần cứng, thông số AHT30, trạng thái sóng 4G (CSQ / RSSI dBm), trạng thái kết nối MQTT, trạng thái Bơm và 3 Van. |
| **`time [val]`** | **Xem hoặc cài đặt RTC:** Gõ `time` để xem giờ hiện tại; hoặc gõ `time 2026-11-13 15:30:00` / `time 1794531600` để cài đặt thời gian trực tiếp qua cổng USB. |
| **`reboot`** hoặc **`reset`** | Khởi động lại vi điều khiển (Software System Reset). |
| **`help`** hoặc **`?`** | In bảng trợ giúp các câu lệnh trên terminal. |

### 2.2 Cấu hình Chế độ Khởi động mặc định (Boot Mode)
Được cấu hình tại macro `DEFAULT_BOOT_MODE` trong `Core/Src/main.c`:
* `SYS_MODE_DEBUG`: Khi cắm nguồn hoặc bấm nút Reset phần cứng, thiết bị tự động vào chế độ Test cảm biến qua USB.
* `SYS_MODE_NORMAL`: Khi cắm nguồn, thiết bị tự động bật 4G EC600N và kết nối MQTT chạy độc lập ngoài vườn.

---

## 3. Thuật toán Xử lý & Bộ lọc Cảm biến

### 3.1 Bộ lọc 2 tầng & Bảo vệ Nhiễu rơ-le cho 4 Cảm biến độ ẩm đất (PA0..PA3)
Tránh xung nhiễu điện áp cao tần khi modem 4G phát công suất RF hoặc khi cuộn hút rơ-le bơm/van đóng/ngắt làm sụt giá trị cảm biến về `0`:
1. **Cửa sổ làm lặng chuyển mạch rơ-le (Relay Settling Blanking `500ms`):**
   * Ngay khi bất kỳ rơ-le bơm hoặc van nào đóng/ngắt, firmware khóa đọc ADC1 & I2C1 trong `500ms` và giữ nguyên giá trị EMA hợp lệ gần nhất.
   * Chỉ cập nhật đường nền tham chiếu (`s_baseline_raw`) khi **tất cả 4 rơ-le đều tắt**; khi rơ-le bật, firmware đo độ lệch điện áp nguồn/GND giới hạn an toàn trong `[-400 .. +600]` ADC counts.
   * Từ chối các mẫu xung nhiễu cực trị (`raw < 80` hoặc `raw > 4020`) và xung nhảy bậc đột ngột (`> 600` counts) để cảm biến không bao giờ bị kéo về `0%`.
2. **Tầng 1 — Lọc loại bỏ ngoại lai (Trimmed Mean Filter):**
   * Lấy liên tiếp **16 mẫu ADC** cho mỗi kênh (`ADC_SAMPLETIME_480CYCLES`, kèm 2 lần đọc xả tụ Sample & Hold).
   * Sắp xếp 16 mẫu tăng dần, cắt bỏ **2 mẫu nhỏ nhất** và **2 mẫu lớn nhất**, lấy trung bình cộng **12 mẫu ở giữa**.
3. **Tầng 2 — Bộ lọc thông thấp hàm mũ (Exponential Moving Average - EMA):**
   $$\text{Soil}_{\text{filtered}} = 0.30 \times \text{Soil}_{\text{mới}} + 0.70 \times \text{Soil}_{\text{cũ}}$$

### 3.2 Driver Cảm biến AHT30 & Tính toán VPD (I2C1 PB6/PB7)
* Giao tiếp chuẩn I2C tốc độ 100kHz, địa chỉ 7-bit `0x38` (địa chỉ 8-bit HAL `0x70`).
* Tự động kiểm tra trạng thái hiệu chuẩn (`0x08`), gửi lệnh kích hoạt đo `0xAC 0x33 0x00`, chờ 80ms và giải mã 6 bytes dữ liệu thô (20-bit RH và 20-bit Nhiệt độ).
* Bỏ qua chu kỳ đọc trong cửa sổ `500ms` sau khi chuyển mạch rơ-le; nếu bus I2C1 bị treo do nhiễu EMI quá 5 lần liên tiếp, firmware tự động `DeInit` / `Init` lại I2C1 và AHT30 mà vẫn giữ giá trị đo hợp lệ cuối cùng.
* **Tính toán chỉ số thâm hụt áp suất hơi nước VPD (Vapor Pressure Deficit):**
  $$e_s = 0.6108 \times \exp\left(\frac{17.27 \times T}{T + 237.3}\right) \quad (\text{kPa})$$
  $$e_a = e_s \times \left(\frac{RH}{100}\right) \quad (\text{kPa})$$
  $$VPD = e_s - e_a \quad (\text{kPa})$$
  *Chỉ số VPD phản ánh chính xác nhu cầu thoát hơi nước và mức độ căng thẳng nhiệt của cây trồng.*

---

## 4. Khối Đồng Hồ Thời Gian Thực Phần Cứng (Hardware RTC + LSE 32.768kHz)

Firmware tích hợp toàn diện ngoại vi RTC phần cứng độc lập sử dụng thạch anh ngoài LSE 32.768kHz (PC14/PC15) và bộ lịch (Calendar), kèm **cơ chế tự động đồng bộ giờ qua mạng 4G/NTP hoàn toàn tự động**:

1. **Bảo toàn thời gian khi Reset / Khởi động lại (Zero-Time Loss on Reboot):**
   * Sử dụng cờ khởi tạo `RTC_BKP_DR1 = 0x32F2`. Khi MCU khởi động lại (bấm nút reset, software reset, hoặc mất nguồn tạm thời khi có pin backup), hàm `MX_RTC_Init()` kiểm tra cờ này và lập tức bỏ qua bước set giờ mặc định, giúp RTC tiếp tục chạy liên tục không bị reset về 00:00:00.
   * Phân vùng thanh ghi sao lưu Backup Domain an toàn:
     - `RTC_BKP_DR0` (`RTC->BKP0R`): Dành riêng cho cờ kích hoạt DFU Bootloader (`0xDEADBEEF`).
     - `RTC_BKP_DR1` (`RTC->BKP1R`): Cờ xác nhận RTC đã khởi tạo (`0x32F2`).
     - `RTC_BKP_DR2` (`RTC->BKP2R`): Cờ xác nhận đã đồng bộ giờ chuẩn từ Cloud (`0x594E`).
2. **Cơ chế Tự động đồng bộ giờ qua Mạng 4G LTE & NTP Quốc tế (Autonomous Time Sync):**
   * **Đồng bộ qua Trạm BTS Di động (NITZ):** Ngay khi modem EC600N khởi động, lệnh `AT+CTZU=3` được kích hoạt để tự động nhận thông tin múi giờ và thời gian Việt Nam (UTC+7) từ trạm phát sóng nhà mạng (Viettel, Vinaphone, Mobifone).
   * **Đồng bộ qua Máy chủ Thời gian Nguyên tử (NTP):** Khi kích hoạt kết nối Internet 4G (PDP Active), firmware tự động gửi lệnh `AT+QNTP=1,"pool.ntp.org",123,1` để đồng bộ thời gian chính xác tới từng phần nghìn giây.
   * **Tự động cập nhật RTC & Bù sai số trôi (Drift Compensation) định kỳ 1 giờ:**
     - Khi vừa kết nối 4G thành công: STM32 tự động đọc giờ mạng từ EC600N nạp vào RTC phần cứng.
     - Định kỳ mỗi **1 giờ (3600 giây)**: STM32 tự động truy vấn lại giờ mạng để ghi đè vào RTC, triệt tiêu hoàn toàn sai số trôi tự nhiên của thạch anh 32.768kHz (vốn có độ lệch 2–5 giây/ngày).
     - **Bộ lọc bảo vệ an toàn:** Chỉ nạp giờ khi `year >= 2024`, ngăn chặn tuyệt đối việc ghi đè giờ rác (1980/2000) vào RTC khi modem chưa bắt sóng.
3. **Đồng bộ chủ động từ Backend qua MQTT (`sync_rtc`):**
   * Backend và Web HMI có thể gửi lệnh đồng bộ giờ bất kỳ lúc nào qua:
     - **Topic:** `iot/devices/stm32_hvnn_test_01/command`
     - **Payload:** `{"action": "sync_rtc", "epoch": 1794531600, "iso": "2026-11-14T00:06:00+07:00"}`
   * Khi nhận lệnh, hàm chuyển đổi nhanh Howard Hinnant $O(1)$ nạp giá trị vào RTC và phát sự kiện `{"type": "sync_rtc", ...}` xác nhận lên `/events`.

---

## 5. Cơ chế Điều khiển Thủy lực, Khóa liên động An toàn & Mô hình Lưu lượng nước

Để bảo vệ đường ống không bị nổ và máy bơm không bị cháy do chạy quá áp hoặc chạy khô, firmware tích hợp bộ luật khóa liên động cấp phần cứng và mô hình đo lưu lượng:

1. **Luật an toàn Bơm (PB4):**
   * Động cơ bơm **CHỈ ĐƯỢC PHÉP CHẠY** khi thỏa mãn đồng thời:
     1. Bồn nước còn nước (`tank_ok = true`).
     2. Có van đang mở (`1 <= open_valves <= 3` ở chế độ `manual`, và **nghiêm ngặt đúng 1 van mở** ở chế độ `auto`).
   * Nếu tất cả các van đều đóng mà có lệnh bật bơm $\rightarrow$ Firmware từ chối kích hoạt bơm và gửi cảnh báo `ERROR_NO_FLOW`.
2. **Quy chuẩn điều khiển Thủ công (Manual) vs Tự động (Auto):**
   * **Chế độ Thủ công (Manual Mode):** Khi Web gửi lệnh `start` mở van, van sẽ mở ra nhưng **Bơm KHÔNG tự bật**. Người dùng phải gửi riêng lệnh `pump_on` để kích hoạt bơm.
   * **Chế độ Tự động (Auto Mode):** Các lệnh điều khiển van/bơm thủ công (`start`, `stop`, `pump_on`, `pump_off`) bị từ chối với sự kiện `command_rejected` để tránh chen ngang bộ điều phối luân phiên.
3. **Mô hình tính toán Lưu lượng nước từ 12 vòi hiệu chuẩn (`potDripRateLph`):**
   * Firmware không còn dùng hằng số `1.8 L/phút` mà lưu **12 hệ số lưu lượng riêng** (`A-1`…`C-4`, đơn vị L/h, miền `0.1..20.0 L/h`) nhận từ `/config` và áp dụng thống nhất cho cả AUTO và MANUAL.
   * Khi Bơm BẬT và Van hàng $r$ MỞ, tích lũy độ chính xác cao (`double`) cho từng vòi $j \in \{0..3\}$:
     $$\Delta V_{r,j} = \text{potDripRateLph}[r][j] \times \frac{\Delta t_{\text{ms}}}{3{,}600{,}000}, \quad \text{flow\_lpm}[r] = \frac{\sum_{j=0}^3 \text{potDripRateLph}[r][j]}{60}$$
   * Tách riêng bộ đếm đợt (`cycle_l`, `active_ms`) khỏi bộ đếm ngày (`daily_l`). Lệnh `reset_water` hoặc thời điểm qua `00:00:00` (UTC+7) chỉ tác động lên `daily_l` (có phân bổ phần nước vắt qua nửa đêm sang hai ngày), không làm mất tiến độ đợt đang chạy.
   * Khi Bơm TẮT hoặc Van ĐÓNG (kể cả lúc chờ lượt): `flow_lpm = 0.0`, không tăng lít hoặc thời gian tưới.
4. **Trình tự đóng ngắt thủy lực không chặn (Non-blocking Hydraulic Sequencing):**
   * Khi chuyển hàng hoặc bắt đầu/dừng trong AUTO: `Chốt tích lũy → Tắt bơm (chờ 250ms) → Đóng van cũ (chờ 150ms) → Mở van mới (chờ 250ms) → Bật bơm`.
5. **Lưu cấu hình bền vững Flash Sector 5 (`0x08020000`, 128 KB) & Bảo vệ Watchdog (IWDG):**
   * Cấu hình (`autoSliceSeconds`, 12 lưu lượng `potDripRateLph`, lịch tưới, ngưỡng ẩm, VPD, `configVersion`) được lưu dạng nhật ký 512 bản ghi (256 byte/slot) kèm **CRC32** và `commit_magic` ghi sau cùng; tự khôi phục bản hợp lệ gần nhất nếu mất điện giữa lúc ghi.
   * **Independent Watchdog (IWDG):** `Prescaler = IWDG_PRESCALER_256`, `Reload = 4095` (timeout **~32.7 giây**), tự động làm mới trong `while(1)`, `blink()` và vòng chờ AT/MQTT (`ec600n_watchdog_kick()`), giúp MCU tự reset phục hồi nếu bị treo phần mềm.
6. **Cơ chế dừng khẩn cấp (Emergency Stop):**
   * Hàm `irrigation_emergency_stop()` ngay lập tức ngắt bơm trước, đóng toàn bộ van, hủy mọi nhu cầu AUTO đang chờ và chuyển về chế độ `manual`.

---

## 6. Kiến trúc Truyền thông 4G LTE & MQTT (Quectel EC600N)

Firmware tuân thủ 100% tài liệu quy chuẩn tích hợp MQTT tại `docs/README_FIRMWARE_MQTT.md`:

### 6.1 Danh sách Topic MQTT

| Topic | Hướng | QoS | Retain | Nội dung |
|---|---|---|---|---|
| `iot/devices/stm32_hvnn_test_01/status` | Publish | 1 | true | Báo trạng thái kết nối `online` khi vừa kết nối, hoặc `offline` qua LWT (Last Will & Testament) nếu mất sóng. |
| `iot/devices/stm32_hvnn_test_01/data` | Publish | 1 | false | Bản tin Telemetry định kỳ chứa toàn bộ dữ liệu cảm biến thật (AHT30, 4 cảm biến đất, VPD, trạng thái bơm/van, lưu lượng tưới, `rtc_time`). |
| `iot/devices/stm32_hvnn_test_01/events` | Publish | 1 | false | Báo sự kiện phản hồi sau thao tác điều khiển (ví dụ: `command_applied`, `pump_started`, `sync_rtc`). |
| `iot/devices/stm32_hvnn_test_01/command`| Subscribe | 1 | false | Nhận lệnh điều khiển tức thời từ Web/App (bật/tắt bơm, mở van, đổi chế độ auto/manual, và đồng bộ giờ `sync_rtc`). |
| `iot/devices/stm32_hvnn_test_01/config` | Subscribe | 1 | true | Nhận thông số cấu hình tưới (ngưỡng ẩm đất, lịch tưới, thể tích tưới mục tiêu Lít, bù VPD). |

### 6.2 Cơ chế Chống Treo Modem 4G, Chống Xung Đột Tín Hiệu & Tránh Nghẽn Mạng
1. **Tách hàng đợi Downlink & Uplink bất đồng bộ (`s_rx_cmd_queue`, `s_rx_cfg_buf`, `s_event_queue`):**
   * Payload từ `+QMTRECV` (topic `/command` và `/config`) được đẩy vào hàng đợi tĩnh trong `.bss` (`MAX_RX_CMD_JSON_LEN = 256`, `MAX_RX_CFG_JSON_LEN = 1536`) và xử lý tuần tự trong vòng lặp chính, không chạy lồng trong ngữ cảnh parser AT.
   * Các sự kiện phản hồi được đẩy vào `s_event_queue` (`MAX_PENDING_EVENTS = 6`). Khoảng lặng sau nhận tin (`MQTT_POST_RX_QUIET_MS = 200ms`) và giãn cách giữa các lệnh publish (`MQTT_MIN_PUB_GAP_MS = 300ms`) giúp tránh xung đột AT+QMTPUBEX với URC `+QMTRECV`.
2. **Bộ làm nguội chống bắn tin liên tiếp (`MIN_TELEMETRY_INTERVAL_MS = 1500ms`):**
   * Khi có nhiều thay đổi trạng thái liên tiếp, cờ yêu cầu telemetry được gộp lại với chu kỳ tối thiểu `1.5s`, giảm tải băng thông 4G và tránh tràn bộ đệm modem.
3. **Chu kỳ Telemetry định kỳ (`TELEMETRY_INTERVAL_MS = 5000ms`):**
   * Định kỳ 5 giây gửi 1 gói telemetry tổng hợp (dùng buffer tĩnh `s_telemetry_buf[1024]`, xuất độ chính xác 4 chữ số thập phân cho `daily_l`, `cycle_l`, `flow_lpm` cùng trạng thái `slice_sec`, `slice_rem_s`, `active_row`, `cfg_ver`, `cfg_saved`, `calib_ok`, `drip_lph`).
4. **Xử lý Khởi động lại nóng (Hot-Reboot Idempotence):**
   * Khi STM32 bị reset nhưng module EC600N vẫn đang có nguồn, driver tự động phát hiện PDP context đang hoạt động để bỏ qua bước cấu hình lại APN, đồng thời gửi lệnh `AT+QMTCLOSE=1` dọn sạch socket cũ trước khi mở socket mới, giúp hệ thống kết nối lại trong vòng chưa đầy 3 giây.
5. **Tự động Reconnect & Điều khiển Reset EC600N qua ESP32 (`esp32_link.c`, `ec600n.c`):**
   * Khi mất sóng hoặc rớt MQTT (`EC600N_STATE_DISCONNECTED`), driver tự động thử kết nối lại liên tục không ngừng theo chuỗi backoff **`2s → 5s → 10s → 30s`** rồi **lặp vô hạn ở mốc `30s`** (cấu hình tại [ec600n_config.h](Drivers/EC600N/Inc/ec600n_config.h)).
   * Ngay khi **lần thử `30s` đầu tiên thất bại** (hoặc rơi vào `EC600N_STATE_ERROR`), STM32 kéo chân **`PING_ESP32` (`PA4`) lên `HIGH` liên tục** (`EC600N_NeedsResetAlert() == true`) để báo sang ESP32 (`GPIO25`) biết EC600N đang cần reset. Khi EC600N kết nối lại thành công (`READY`), cờ tự động xóa về `LOW`.
   * Khi ESP32 gửi xung **`HIGH` 1 lần** sang chân **`ESP32_STATUS` (`PA5`, ngắt `EXTI9_5`)**, STM32 lập tức tạo xung reset active-LOW **`250ms`** trên **`EC600N_RESET` (`PA8`)** (qua IC đệm 3.3V→1.8V), xóa cảnh báo trên `PA4` và khởi tạo lại toàn bộ module EC600N (`EC600N_Init()`). Không có cơ chế tự động reset chéo giữa ESP32 và STM32.

---

## 7. Hướng dẫn Biên dịch & Nạp Firmware

### 7.1 Yêu cầu công cụ
* Trình biên dịch: `arm-none-eabi-gcc` (phiên bản 10 trở lên).
* Hệ thống sinh mã: `CMake` (tối thiểu 3.22) & `Ninja`.
* Công cụ nạp: `STM32CubeProgrammer` hoặc `dfu-util`.

### 7.2 Lệnh biên dịch
Mở terminal tại thư mục gốc của project:
```powershell
# Biên dịch phiên bản Debug
cmake --build firmware_stm32/build/Debug
```
Đầu ra sau khi biên dịch:
* File ELF: `firmware_stm32/build/Debug/firmware.elf`
* File Binary: `firmware_stm32/build/Debug/firmware.bin`

### 7.3 Hướng dẫn nạp firmware không cần bấm nút (Software DFU Jump)
1. Cắm cáp Micro-USB từ board STM32 vào máy tính.
2. Mở Serial Terminal (Baudrate 115200) kết nối tới cổng COM của board.
3. Gõ lệnh:
   ```text
   dfu
   ```
4. STM32 sẽ tự động khởi động lại và xuất hiện thiết bị `STM32 BOOTLOADER` trên Windows Device Manager.
5. Mở phần mềm **STM32CubeProgrammer**:
   * Mục **Port** chọn **USB**.
   * Bấm nút **Connect**.
   * Chọn file `firmware.bin` và bấm **Download** để nạp code hoàn tất!
   *(Hoặc nạp bằng lệnh: `dfu-util -a 0 -s 0x08000000:leave -D firmware_stm32/build/Debug/firmware.bin`)*

---

## 8. Cơ chế Tưới Tự Động Luân Phiên (Round-Robin Auto Mode Engine)

Khi thiết bị nhận lệnh `{"action": "set_mode", "mode": "auto"}`, bộ điều phối `irrigation_step_physics()` cập nhật nhu cầu và cấp quyền tưới **tối đa 1 van hàng tại một thời điểm** theo vòng tròn **A → B → C → A…**, với thời gian tối đa mỗi lượt là `autoSliceSeconds` (mặc định **300 giây**, chỉnh được `60..3600s` qua `/config`):

1. **Hàng A (Row 1 — Tưới theo Lịch RTC 1..24 mốc):**
   * Hỗ trợ 1–24 mốc lịch (`scheduleSlots` hoặc `scheduleHour`/`scheduleMinute`). Khi đúng phút lịch, tạo nhu cầu (`pending = true`) và đánh dấu mốc đã xử lý ngay (không nhân đôi nếu đang chờ hoặc đang chạy).
   * Nếu Hàng B/C đang tưới, Hàng A tự động xếp hàng chờ lượt.
   * Dừng đợt theo `row1Mode`: `"duration"` (`active_ms >= row1DurationSec * 1000`) hoặc `"volume"` (`cycle_l >= targetL[0]`), kèm giới hạn an toàn `maxSeconds[0]`.
2. **Hàng B (Row 2 — Cảm biến Độ ẩm Đất B-1 + B-3):**
   * Tạo nhu cầu khi độ ẩm trung bình hợp lệ `< low[0]` (xác nhận `2.0s`); giữ nguyên nhu cầu qua các lượt ngay cả khi độ ẩm lên vùng giữa `low[0]` và `high[0]`. Nếu đang chờ lượt mà độ ẩm đã đạt `>= high[0]`, tự kết thúc nhu cầu không cần mở van.
   * Dừng đợt khi `avg_b >= high[0]` (xác nhận `1.5s`), `cycle_l >= targetL[1]`, hoặc vượt `maxSeconds[1]` (`max_time`).
   * Sau khi kết thúc đợt hoàn chỉnh mới chuyển sang `ROW_MODE_SOAKING` đếm lùi `soakSeconds[0]` giây (hết lượt nhường hàng khác không kích hoạt ngấm).
3. **Hàng C (Row 3 — Cảm biến Độ ẩm Đất C-1 + C-3 + Bù Khí Hậu VPD):**
   * Đọc nhiệt độ & độ ẩm không khí từ AHT30, tính $VPD$. Nếu $VPD \ge \text{vpdHot}$, cộng thêm $\text{vpdThresholdBoost}$ vào ngưỡng bật/ngắt và nhân mục tiêu thể tích lên $(1 + \text{vpdVolumeBoost}) \times \text{targetL}[2]$.
   * Áp dụng quy tắc giữ nhu cầu qua các lượt, chờ ngấm `soakSeconds[1]` và giới hạn an toàn `maxSeconds[2]` tương tự Hàng B.
4. **Quy tắc Luân phiên & Kết thúc Sớm:**
   * Hết lượt (`slice_active_ms >= autoSliceSeconds * 1000`): nếu còn hàng khác có nhu cầu hợp lệ thì phát sự kiện `slice_yield`, giữ nguyên tiến độ `cycle_l`/`active_ms` và chuyển lượt; nếu chỉ còn 1 hàng duy nhất có nhu cầu thì tiếp tục tưới qua ranh giới lượt không đóng/mở van vô ích.
   * Đủ mục tiêu trước khi hết lượt: dừng sớm ngay và chuyển sang hàng đang chờ kế tiếp qua trình tự chuyển van không chặn.
   * Bỏ qua cảm biến đất lỗi/đứt dây (`< 0.5%` đồng thời hoặc ngoài miền hợp lệ) — không diễn giải thành đất khô để tưới.

---

## 9. Bộ Công Cụ Kiểm Thử Tự Động Toàn Diện (`test_firmware.py`)

Tất cả các tính năng kiểm thử giao tiếp Backend và kiểm tra hoạt động của STM32 được tích hợp gọn gàng trong **duy nhất 1 file script** [test_firmware.py](file:///D:/Project_VSCode/IOT_HVNN_VPS_MQTT/firmware_stm32/test_firmware.py).

### 9.1 Cách chạy (Chỉ cần 1 lệnh duy nhất)
Mở PowerShell tại thư mục `firmware_stm32/`:
```powershell
python test_firmware.py
```
*(Script sẽ tự động kết nối Broker MQTTS bảo mật 8883, kiểm tra trạng thái STM32, tự động gửi chuỗi test điều khiển và **giữ màn hình Live Dashboard liên tục không bị tắt** để theo dõi dữ liệu thời gian thực).*

### 9.2 Các chức năng tự động kiểm tra:
1. **Kiểm tra trạng thái thiết bị (`/status`):** Xác nhận STM32 `online` hay `offline`.
2. **Thu nhận gói tin Telemetry (`/data`):** Giải mã và in bảng dữ liệu AHT30 (Nhiệt độ, Độ ẩm, VPD), 4 cảm biến độ ẩm đất, trạng thái Động cơ bơm, 3 van và đồng hồ phần cứng RTC.
3. **Kiểm tra đồng bộ giờ (`sync_rtc` qua `/command`):** Bắn giờ máy tính hiện tại xuống STM32 và đón sự kiện xác nhận trên `/events`.
4. **Kiểm tra chuyển chế độ (`set_mode`):** Chuyển đổi giữa `manual` và `auto`.
5. **Kiểm tra bật/tắt van & bơm (`start`/`stop`):** Kiểm tra van mở và khóa an toàn tự động bật/ngắt bơm PB4.

### 9.3 Bảng phím tắt điều khiển trực tiếp trên Terminal:
Trong lúc script đang chạy, bạn có thể gõ các phím sau và nhấn Enter:
* `1` / `2` / `3`: Mở van Hàng 1 / 2 / 3 (PB5, PB8, PB9).
* `p` / `pump`: Bật Bơm PB4 (kèm khóa liên động an toàn: chỉ bật khi có ít nhất 1 van mở).
* `poff`: Tắt Bơm PB4.
* `0` / `stop`: Dừng khẩn cấp / Tắt tất cả các van và Bơm.
* `sim`: **BẬT/TẮT chế độ STM32 giả lập**: Phát dữ liệu liên tục 3s/lần và kích hoạt cỗ máy tưới Auto Physics đầy đủ lên Web HMI.
* `auto`: Đổi sang chế độ Tưới tự động (Auto Mode).
* `manual`: Đổi sang chế độ Thủ công (Manual Mode).
* `sync`: Đồng bộ lại giờ RTC của STM32 tức thời theo giờ PC.
* `cfg`: Gửi gói cấu hình thử nghiệm lịch tưới Hàng 1 (sau 2 phút) & ngưỡng ẩm (`/config`).
* `test`: Chạy chu trình kiểm thử tự động toàn diện 2 chiều.
* `cls`: Xóa sạch màn hình console.
* `q`: Thoát chương trình an toàn.

### 9.4 Chế độ Giả lập STM32 Toàn Diện (Full Autonomous Simulator Engine):
Khi chưa có bo mạch vật lý hoặc muốn test nhanh Frontend Web HMI, bạn chỉ cần gõ `sim` (hoặc chạy `python test_firmware.py sim`):
1. Thiết bị chuyển trạng thái `online` trên topic `/status` (Web HMI lập tức nhận diện thiết bị trực tuyến).
2. Tự động nhận và lưu mọi cấu hình `/config` từ Web HMI gửi xuống.
3. Chạy cỗ máy trạng thái tưới tự động (Auto Physics Engine):
   - So khớp thời gian thực với `scheduleHour`/`scheduleMinute`.
   - Đúng giờ hẹn: Tự động mở Van 1, bật Bơm đồng thời, phát sự kiện `auto_start` lên `/events`.
   - Đếm đủ thời lượng `row1DurationSec` (ví dụ 5s): Tự động đóng Van 1, kích hoạt khóa liên động tự động tắt Bơm an toàn, phát sự kiện `target_volume` và `pump_off`.
4. Đáp ứng tức thời mọi thao tác điều khiển nút bấm trên giao diện Web HMI (`start`, `stop`, `pump_on`, `pump_off`, `set_mode`, `estop`).
