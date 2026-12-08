# Hướng dẫn Nạp Firmware OTA cho ESP32 và STM32 (`ota-self-v4`)

Từ phiên bản **`ota-self-v3`** (và cập nhật **`ota-self-v4`**), firmware `ESP_OTA_STM32` hỗ trợ **tự cập nhật OTA cho chính ESP32** (cả qua Web nội bộ lẫn từ xa qua MQTT), song song với chức năng nạp STM32 qua SWD.

> **Lưu ý quan trọng lần đầu:** Bản ESP32 đang chạy cũ hơn `ota-self-v3` chưa có code Self-OTA, nên **lần đầu tiên bạn bắt buộc phải cắm cáp USB nạp trực tiếp cho ESP32** bằng PlatformIO (hoặc `esptool`). Từ các lần sau trở đi có thể cập nhật hoàn toàn từ xa.

---

## 1. Chuẩn bị file `.bin` đúng loại

| Thiết bị đích | Đường dẫn file `.bin` sau khi build | Byte đầu tiên (Magic) | Dung lượng tối đa |
|---|---|---|---|
| **ESP32** | `build/esp32/firmware.bin` (tự copy từ `ESP_OTA_STM32/.pio/build/esp32dev/firmware.bin`) | `0xE9` | `1,310,720 B` (~1.25 MB) |
| **STM32F401** | `build/stm32/firmware.bin` (tự copy từ `firmware_stm32/build/Debug/firmware.bin`) | Vector SP (`0x2000xxxx`) | `262,144 B` (256 KB) |

> **Cơ chế chống nạp nhầm:** ESP32 tự kiểm tra byte đầu `0xE9` trước khi ghi cho ESP32, và kiểm tra Vector Table SRAM/Flash STM32F401 trước khi xóa Flash STM32. Nếu gửi nhầm file `.bin` của chip này sang chip kia hoặc link trả về HTML, quá trình nạp sẽ tự động từ chối trước khi xóa bộ nhớ.

---

## 2. Cách 1: Nạp ESP32 trực tiếp qua Web nội bộ (Không cần Internet / MQTT)

Phù hợp khi bạn đang ở gần mạch hoặc cùng mạng WiFi / bắt vào SoftAP của ESP32:

1. Kết nối tới trang Web cấu hình của ESP32:
   - Nếu ESP32 đã vào WiFi: mở trình duyệt vào `http://<IP_ESP32>/` (ví dụ `http://10.10.52.21/`).
   - Hoặc bắt vào WiFi phát ra từ ESP32: SSID **`ESP32-SWD-Setup`** (mật khẩu **`12345678`**) $\rightarrow$ mở `http://192.168.4.1/`.
2. Kéo xuống mục **"Cap nhat Firmware ESP32 (OTA Web)"**.
3. Chọn file `build/esp32/firmware.bin` $\rightarrow$ bấm **Upload & Flash ESP32**.
4. ESP32 tự ghi vào phân vùng OTA dự phòng và khởi động lại trong ~10 giây.

---

## 3. Cách 2: Dùng công cụ Web Local trên máy tính (`ESP_OTA_STM32/test_web/`)

Phù hợp khi nạp cả **STM32** lẫn **ESP32** qua mạng LAN + MQTTS:

1. Cài thư viện (chỉ cần 1 lần):
   ```bash
   pip install paho-mqtt
   ```
2. Chạy server local trên máy tính (tắt Firewall cổng `8080` nếu ESP32 không tải được):
   ```bash
   python ESP_OTA_STM32/test_web/server.py
   ```
3. Mở trình duyệt vào `http://127.0.0.1:8080/`.
4. Chọn file `.bin` cần nạp $\rightarrow$ bấm **`1. Nap file .bin len local server`**.
5. Bấm đúng nút thiết bị muốn nạp:
   - Nạp STM32: bấm **`Flash STM32 (esp32/to_stm32/flash)`**
   - Nạp ESP32: bấm **`Flash ESP32 (esp32/to_esp32/flash)`**
6. Theo dõi tiến trình real-time ở khung Log (`esp32 ota: 25% ... 100%` hoặc `flash: ...`).

---

## 4. Cách 3: Nạp từ xa qua Internet bằng MQTT Broker (không cần ở gần mạch)

1. Upload file `.bin` lên một HTTP/HTTPS URL công khai (ví dụ VPS, GitHub Release/Raw, v.v.).
2. Gửi bản tin MQTT (QoS 1, **không** bật Retain) tới EMQX Broker (`m12dfadd.ala.asia-southeast1.emqxsl.com:8883`):
   - **Topic nạp ESP32:** `esp32/to_esp32/flash`
   - **Topic nạp STM32:** `esp32/to_stm32/flash`
   - **Payload:** URL trực tiếp, JSON `{"url": "https://.../firmware.bin"}`, hoặc để trống/chuỗi bất kỳ để dùng URL mặc định trên GitHub Raw:
     - STM32 mặc định: `https://raw.githubusercontent.com/tue-minh/IoT_Irrigation/main/build/stm32/firmware.bin`
     - ESP32 mặc định: `https://raw.githubusercontent.com/tue-minh/IoT_Irrigation/main/build/esp32/firmware.bin`
3. Theo dõi kết quả phản hồi trên topic **`esp32/status`**:
   - Nạp ESP32 thành công: `esp32 ota: OK <bytes> B in <ms> ms; restarting` $\rightarrow$ sau khi reboot và nối lại WiFi + MQTT, ESP32 tự xác nhận bản mới hợp lệ (`esp_ota_mark_app_valid_cancel_rollback`) và gửi `online ... fw=ota-self-v4`.
   - Nếu firmware mới của ESP32 bị lỗi không nối lại được WiFi/MQTT, bootloader có thể rollback về bản ổn định trước đó (nếu bật `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`).

---

## 5. Danh sách Topic MQTT đầy đủ trên ESP32

| Topic | Chiều | Tác dụng |
|---|---|---|
| `esp32/to_stm32/flash` | Server $\rightarrow$ ESP32 | Tải `.bin` và nạp cho STM32 qua SWD |
| `esp32/to_esp32/flash` | Server $\rightarrow$ ESP32 | Tải `.bin` và tự nạp OTA cho chính ESP32 |
| `esp32/to_stm32/check` | Server $\rightarrow$ ESP32 | Kiểm tra kết nối SWD, DEV_ID, Flash, RDP của STM32 |
| `esp32/to_stm32/reset/stm32` | Server $\rightarrow$ ESP32 | Reset STM32 qua SWD |
| `esp32/to_stm32/reset/ec600n` | Server $\rightarrow$ ESP32 | Phát xung `GPIO26 -> PA5` để STM32 reset EC600N |
| `stm32/to_esp32/reset` | Server $\rightarrow$ ESP32 | Khởi động lại ESP32 |
| `esp32/status` | ESP32 $\rightarrow$ Server | Log trạng thái, tiến độ download/flash/verify |
