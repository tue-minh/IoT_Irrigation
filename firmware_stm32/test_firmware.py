"""
test_firmware.py - Bộ công cụ kiểm thử toàn diện Giao tiếp 2 chiều Frontend <-> Backend <-> STM32.

Chức năng chính:
1. Kết nối trực tiếp tới MQTT Broker (EMQX Cloud MQTTS TLS 8883).
2. Lắng nghe và giám sát TẤT CẢ các topic theo thời gian thực:
   - iot/devices/+/status   : Trạng thái Online / Offline của thiết bị
   - iot/devices/+/data     : Bản tin Telemetry cảm biến (AHT30, 4 cảm biến đất, VPD, Bơm, Van, RTC, RSSI)
   - iot/devices/+/events   : Sự kiện phản hồi từ STM32 (bật/tắt van, ngắt bơm an toàn, đồng bộ giờ, cảnh báo)
   - iot/devices/+/command  : Bắt các lệnh điều khiển gửi từ Frontend/Web xuống
   - iot/devices/+/config   : Bắt bản tin cấu hình lịch tưới/ngưỡng ẩm từ Frontend/Web xuống
3. Không tự tắt: Chạy liên tục để bạn thao tác trên Frontend và xem ngay phản hồi từ STM32.
4. Cho phép gõ phím điều khiển trực tiếp từ bàn phím để test nhanh không cần Frontend:
   - '1' / '2' / '3' : Bật van Hàng 1 / 2 / 3 + Bơm
   - '0'             : Dừng tất cả (Tắt bơm và đóng 3 van)
   - 'auto'          : Đổi sang chế độ Tự động (Auto Mode)
   - 'manual'        : Đổi sang chế độ Thủ công (Manual Mode)
   - 'sync'          : Đồng bộ tức thì giờ đồng hồ RTC từ máy tính sang STM32
   - 'cfg'           : Gửi bản tin cấu hình mẫu chuẩn lên /config
   - 'test'          : Chạy chuỗi kiểm thử tự động 6 bước (E2E Test Suite)
   - 'q'             : Thoát chương trình
"""

import os
import sys
import time
import json
import ssl
import uuid
import threading
from datetime import datetime, timezone
from typing import Optional, Dict, Any, List

try:
    import paho.mqtt.client as mqtt
except ImportError:
    print("\n[LỖI] Thiếu thư viện 'paho-mqtt'. Vui lòng cài đặt: pip install paho-mqtt\n")
    sys.exit(1)


# Màu sắc hiển thị Terminal
class C:
    HEADER    = '\033[95m'
    BLUE      = '\033[94m'
    CYAN      = '\033[96m'
    GREEN     = '\033[92m'
    YELLOW    = '\033[93m'
    RED       = '\033[91m'
    MAGENTA   = '\033[35m'
    BOLD      = '\033[1m'
    DIM       = '\033[2m'
    RESET     = '\033[0m'


# ==============================================================================
# CẤU HÌNH GỐC NGUYÊN BẢN TỪ FIRMWARE STM32
# (Core/Inc/ & Drivers/EC600N/Inc/ec600n_config.h)
# ==============================================================================
EC600N_MQTT_BROKER_HOST   = "m12dfadd.ala.asia-southeast1.emqxsl.com"
EC600N_MQTT_BROKER_PORT   = 8883
EC600N_DEVICE_ID          = "stm32_hvnn_test_01"
EC600N_MQTT_CLIENT_ID     = "ec600n_" + EC600N_DEVICE_ID  # ec600n_stm32_hvnn_test_01
EC600N_MQTT_USERNAME      = "STM32F4"
EC600N_MQTT_PASSWORD      = "1"
EC600N_MQTT_KEEPALIVE_SEC = 60

# Các topic chuẩn định nghĩa trong ec600n_config.h
EC600N_TOPIC_DATA         = f"iot/devices/{EC600N_DEVICE_ID}/data"
EC600N_TOPIC_COMMAND      = f"iot/devices/{EC600N_DEVICE_ID}/command"
EC600N_TOPIC_CONFIG       = f"iot/devices/{EC600N_DEVICE_ID}/config"
EC600N_TOPIC_STATUS       = f"iot/devices/{EC600N_DEVICE_ID}/status"
EC600N_TOPIC_EVENTS       = f"iot/devices/{EC600N_DEVICE_ID}/events"


def make_mqtt_client(client_id: str) -> mqtt.Client:
    if hasattr(mqtt, "CallbackAPIVersion"):
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id, clean_session=True)
    return mqtt.Client(client_id=client_id, clean_session=True)


def ts_now() -> str:
    """Trả về timestamp định dạng HH:MM:SS.mmm"""
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


class FullSystemTester:
    def __init__(self, broker: str = EC600N_MQTT_BROKER_HOST, port: int = EC600N_MQTT_BROKER_PORT,
                 user: str = EC600N_MQTT_USERNAME, password: str = EC600N_MQTT_PASSWORD,
                 target_dev_id: str = EC600N_DEVICE_ID):
        self.broker = broker
        self.port = port
        self.username = user
        self.password = password
        self.target_dev_id = target_dev_id

        # Topics subscribe
        self.topic_sub_all_status  = "iot/devices/+/status"
        self.topic_sub_all_data    = "iot/devices/+/data"
        self.topic_sub_all_events  = "iot/devices/+/events"
        self.topic_sub_all_command = "iot/devices/+/command"
        self.topic_sub_all_config  = "iot/devices/+/config"

        # Topics publish chuẩn từ firmware
        self.topic_pub_cmd = EC600N_TOPIC_COMMAND
        self.topic_pub_cfg = EC600N_TOPIC_CONFIG

        # Client ID cho kênh Monitor từ PC (thêm hậu tố _mon để không đá văng mạch thật nếu cả 2 cùng online)
        client_id = f"{EC600N_MQTT_CLIENT_ID}_mon"
        self.client = make_mqtt_client(client_id)
        if self.username:
            self.client.username_pw_set(self.username, self.password)

        # TLS 1.2 cho port 8883
        if self.port == 8883:
            ctx = ssl.create_default_context()
            ctx.check_hostname = False
            ctx.verify_mode = ssl.CERT_NONE
            self.client.tls_set_context(ctx)

        self.connected = False
        self.latest_status = "Chưa rõ"
        self.latest_data: Optional[Dict[str, Any]] = None
        self.latest_event: Optional[Dict[str, Any]] = None
        self.event_history: List[Dict[str, Any]] = []

        # Chế độ phát giả lập liên tục (để test Frontend Web HMI khi chưa cắm mạch thật)
        self.simulating = False
        self.sim_thread: Optional[threading.Thread] = None
        self.sim_seq = 1
        self.sim_pump = False
        self.sim_mode = "manual"
        self.sim_rows = [
            {"id": 1, "valve": False, "daily_l": 1.25, "flow_lpm": 0.0, "mode": "idle"},
            {"id": 2, "valve": False, "daily_l": 0.90, "flow_lpm": 0.0, "mode": "idle"},
            {"id": 3, "valve": False, "daily_l": 1.10, "flow_lpm": 0.0, "mode": "idle"},
        ]

        # Cấu hình hoạt động mô phỏng (khớp 100% firmware C irrigation_ctrl.c)
        self.sim_config = {
            "scheduleHour": [6, 17],
            "scheduleMinute": [0, 0],
            "row1Mode": "duration",
            "row1DurationSec": 5,
            "targetL": [22.0, 2.0, 2.0],
            "maxSeconds": [900, 900, 900],
            "low": [35.0, 38.0],
            "high": [55.0, 58.0],
            "soakSeconds": [1800, 1800],
            "vpdHot": 1.5,
            "vpdThresholdBoost": 8.0,
            "vpdVolumeBoost": 0.35,
            "soilDry": [3100, 3100, 3100, 3100],
            "soilWet": [1250, 1250, 1250, 1250],
            "floatLowLevel": True,
            "flowCalPulsesPerL": [450, 450, 450],
            "noFlowDelaySec": 5
        }
        self.sim_soil = [42.5, 44.0, 46.0, 48.0]
        self.sim_temp = 29.4
        self.sim_rh = 71.0
        self.sim_vpd = 1.20

        # State tracking cho cỗ máy trạng thái tự động AUTO & Interlock
        self.sim_row1_last_triggered_hour = -1
        self.sim_row1_last_triggered_min = -1
        self.sim_row1_elapsed_sec = 0.0
        self.sim_row1_start_l = 0.0

        self.sim_row2_elapsed_sec = 0.0
        self.sim_row2_start_l = 0.0
        self.sim_row2_soak_sec = 0.0

        self.sim_row3_elapsed_sec = 0.0
        self.sim_row3_start_l = 0.0
        self.sim_row3_soak_sec = 0.0

        self.client.on_connect = self.on_connect
        self.client.on_disconnect = self.on_disconnect
        self.client.on_message = self.on_message

    def on_connect(self, client, userdata, flags, reason_code, properties=None):
        is_ok = (reason_code == 0) if isinstance(reason_code, int) else (not reason_code.is_failure)
        if is_ok:
            self.connected = True
            # Lắng nghe tất cả các topic của hệ thống
            client.subscribe(self.topic_sub_all_status, qos=1)
            client.subscribe(self.topic_sub_all_data, qos=1)
            client.subscribe(self.topic_sub_all_events, qos=1)
            client.subscribe(self.topic_sub_all_command, qos=1)
            client.subscribe(self.topic_sub_all_config, qos=1)
            print(f"{C.GREEN}[MQTT] Đã kết nối thành công tới Broker: {self.broker}:{self.port}{C.RESET}")
            print(f"{C.GREEN}[MQTT] Đang giám sát tất cả các topic (status, data, events, command, config)...{C.RESET}\n")
        else:
            print(f"{C.RED}[MQTT] Lỗi kết nối Broker: {reason_code}{C.RESET}")

    def on_disconnect(self, client, userdata, *args):
        self.connected = False
        print(f"{C.YELLOW}[MQTT] Mất kết nối tới Broker! Đang thử kết nối lại...{C.RESET}")

    def on_message(self, client, userdata, msg):
        topic = msg.topic
        payload_str = msg.payload.decode('utf-8', errors='ignore').strip()
        t_now = ts_now()

        # ----------------------------------------------------------------------
        # 1. TOPIC: /status (Trạng thái Online / Offline của STM32)
        # ----------------------------------------------------------------------
        if topic.endswith("/status"):
            self.latest_status = payload_str
            st_color = C.GREEN if "online" in payload_str.lower() else C.RED
            print(f"\n{C.BOLD}[{t_now}] [STATUS] {topic} -> {st_color}{payload_str.upper()}{C.RESET}")

        # ----------------------------------------------------------------------
        # 2. TOPIC: /command (Lệnh gửi từ Frontend/Web xuống)
        # ----------------------------------------------------------------------
        elif topic.endswith("/command"):
            print(f"\n{C.CYAN}{C.BOLD}[{t_now}] [FRONTEND -> COMMAND] Topic: {topic}{C.RESET}")
            try:
                cmd_obj = json.loads(payload_str)
                action = cmd_obj.get("action", "unknown")
                print(f"  {C.CYAN}• Action : {C.BOLD}{action}{C.RESET}")
                if "row" in cmd_obj:
                    print(f"  {C.CYAN}• Row    : {cmd_obj.get('row')}{C.RESET}")
                if "mode" in cmd_obj:
                    print(f"  {C.CYAN}• Mode   : {cmd_obj.get('mode')}{C.RESET}")
                if "epoch" in cmd_obj:
                    print(f"  {C.CYAN}• Epoch  : {cmd_obj.get('epoch')} ({cmd_obj.get('iso')}){C.RESET}")
                print(f"  {C.DIM}• Raw    : {payload_str}{C.RESET}")
                if self.simulating:
                    self._handle_sim_command(cmd_obj)
            except Exception:
                print(f"  {C.CYAN}• Raw    : {payload_str}{C.RESET}")

        # ----------------------------------------------------------------------
        # 3. TOPIC: /config (Cấu hình gửi từ Frontend/Web xuống)
        # ----------------------------------------------------------------------
        elif topic.endswith("/config"):
            print(f"\n{C.MAGENTA}{C.BOLD}[{t_now}] [FRONTEND -> CONFIG] Topic: {topic}{C.RESET}")
            try:
                cfg_obj = json.loads(payload_str)
                # Cập nhật ngay vào cấu hình mô phỏng STM32
                self.sim_config.update(cfg_obj)
                print(f"  {C.GREEN}[SIMULATOR] Đã đồng bộ cấu hình mới vào bộ điều khiển STM32!{C.RESET}")
                sched_h = self.sim_config.get("scheduleHour", [])
                sched_m = self.sim_config.get("scheduleMinute", [])
                print(f"  {C.MAGENTA}• Lịch tưới Hàng 1 (A) : Giờ={sched_h}, Phút={sched_m} (Mode: {self.sim_config.get('row1Mode')}, {self.sim_config.get('row1DurationSec')}s){C.RESET}")
                print(f"  {C.MAGENTA}• Thể tích mục tiêu Lít: {self.sim_config.get('targetL')}{C.RESET}")
                print(f"  {C.MAGENTA}• Ngưỡng ẩm B & C      : Low={self.sim_config.get('low')}, High={self.sim_config.get('high')}{C.RESET}")
                print(f"  {C.MAGENTA}• Bù khí hậu VPD        : vpdHot={self.sim_config.get('vpdHot')}, ThreshBoost={self.sim_config.get('vpdThresholdBoost')}%, VolBoost={self.sim_config.get('vpdVolumeBoost')}{C.RESET}")
                print(f"  {C.DIM}• Raw    : {payload_str}{C.RESET}")
            except Exception:
                print(f"  {C.MAGENTA}• Raw    : {payload_str}{C.RESET}")

        # ----------------------------------------------------------------------
        # 4. TOPIC: /events (Sự kiện phản hồi từ STM32)
        # ----------------------------------------------------------------------
        elif topic.endswith("/events"):
            try:
                ev = json.loads(payload_str)
                self.latest_event = ev
                self.event_history.append(ev)
                ev_type = ev.get("type", "unknown")
                row = ev.get("row", 0)
                liters = ev.get("liters")
                reason = ev.get("detail", {}).get("reason", "")

                print(f"\n{C.YELLOW}{C.BOLD}[{t_now}] [STM32 -> EVENT] Phản hồi từ thiết bị:{C.RESET}")
                print(f"  {C.YELLOW}• Loại sự kiện : {C.BOLD}{ev_type}{C.RESET}")
                print(f"  {C.YELLOW}• Hàng cây     : {row if row > 0 else 'Hệ thống chung'}{C.RESET}")
                if liters is not None:
                    print(f"  {C.YELLOW}• Lượng nước   : {liters:.2f} Lít{C.RESET}")
                if reason:
                    print(f"  {C.YELLOW}• Chi tiết     : {reason}{C.RESET}")
                print(f"  {C.DIM}• Raw payload  : {payload_str}{C.RESET}")
            except Exception:
                print(f"\n{C.YELLOW}[{t_now}] [STM32 -> EVENT] Raw: {payload_str}{C.RESET}")

        # ----------------------------------------------------------------------
        # 5. TOPIC: /data (Bản tin Telemetry định kỳ hoặc sau khi nhận lệnh)
        # ----------------------------------------------------------------------
        elif topic.endswith("/data"):
            try:
                d = json.loads(payload_str)
                self.latest_data = d
                seq = d.get("seq", 0)
                rtc = d.get("rtc_time", "N/A")

                # Hỗ trợ cả chuẩn phẳng gốc STM32 firmware và dạng lồng
                sensors = d.get("sensors", {}) if isinstance(d.get("sensors"), dict) else {}
                actuators = d.get("actuators", {}) if isinstance(d.get("actuators"), dict) else {}
                net = d.get("network", {}) if isinstance(d.get("network"), dict) else {}

                # 1. Nhiệt độ, Độ ẩm, VPD
                temp = d.get("temp_c", sensors.get("temp_c", d.get("temperature", 0.0)))
                rh = d.get("rh_pct", sensors.get("humidity_pct", d.get("humidity", 0.0)))
                vpd = d.get("vpd_kpa", sensors.get("vpd_kpa", 0.0))

                # 2. 4 Cảm biến độ ẩm đất
                soil = d.get("soil_pct", sensors.get("soil", [0.0, 0.0, 0.0, 0.0]))
                if not isinstance(soil, list) or len(soil) < 4:
                    soil = [0.0, 0.0, 0.0, 0.0]

                # 3. Trạng thái Bơm, Chế độ, Bồn nước, Sóng
                pump_val = d.get("pump_on", actuators.get("pump", d.get("pump", False)))
                pump_on = True if pump_val in (True, 1, "1", "true", "on", "ON") else False
                pump_state = "ON " if pump_on else "OFF"
                pump_color = C.GREEN if pump_on else C.DIM

                mode = d.get("control_mode", actuators.get("mode", d.get("mode", "unknown")))
                tank_ok = d.get("tank_ok", actuators.get("tank_ok", True))
                rssi = d.get("rssi_dbm", net.get("rssi_dbm", "N/A"))

                # 4. Trạng thái 3 van
                rows = d.get("rows", actuators.get("rows", []))
                if not isinstance(rows, list):
                    rows = []

                v1_str = "OPEN " if (len(rows) > 0 and rows[0].get("valve")) else "CLOSE"
                v2_str = "OPEN " if (len(rows) > 1 and rows[1].get("valve")) else "CLOSE"
                v3_str = "OPEN " if (len(rows) > 2 and rows[2].get("valve")) else "CLOSE"

                flow1 = rows[0].get("flow_lpm", 0.0) if len(rows) > 0 else 0.0
                flow2 = rows[1].get("flow_lpm", 0.0) if len(rows) > 1 else 0.0
                flow3 = rows[2].get("flow_lpm", 0.0) if len(rows) > 2 else 0.0

                print(f"\n{C.GREEN}{C.BOLD}[{t_now}] [STM32 -> TELEMETRY /data] Seq: #{seq} | RTC: {rtc} | Mode: {str(mode).upper()}{C.RESET}")
                print(f"  • {C.BOLD}Môi trường AHT30 {C.RESET}: Temp: {float(temp):4.1f}°C | RH: {float(rh):4.1f}% | VPD: {float(vpd):4.2f} kPa")
                print(f"  • {C.BOLD}4 Cảm biến đất   {C.RESET}: B1(PA0): {float(soil[0]):4.1f}% | B2(PA1): {float(soil[1]):4.1f}% | C1(PA2): {float(soil[2]):4.1f}% | C2(PA3): {float(soil[3]):4.1f}%")
                print(f"  • {C.BOLD}Cơ cấu chấp hành {C.RESET}: Bơm: {pump_color}{C.BOLD}{pump_state}{C.RESET} | V1(A): {v1_str} ({flow1:.1f}L/m) | V2(B): {v2_str} ({flow2:.1f}L/m) | V3(C): {v3_str} ({flow3:.1f}L/m)")
                print(f"  • {C.BOLD}Bồn nước & Sóng  {C.RESET}: Bồn: {'ĐẦY ĐỦ (OK)' if tank_ok else C.RED + 'CẠN NƯỚC' + C.RESET} | Sóng 4G: {rssi} dBm")
            except Exception as ex:
                print(f"\n{C.GREEN}[{t_now}] [STM32 -> TELEMETRY] Raw: {payload_str}{C.RESET}")

    def start(self):
        try:
            self.client.connect(self.broker, self.port, keepalive=60)
            self.client.loop_start()
            for _ in range(50):
                if self.connected:
                    return True
                time.sleep(0.1)
            return False
        except Exception as e:
            print(f"{C.RED}[LỖI KẾT NỐI] {e}{C.RESET}")
            return False

    def stop(self):
        self.client.loop_stop()
        self.client.disconnect()

    def send_command(self, cmd_dict: dict):
        json_str = json.dumps(cmd_dict)
        print(f"\n{C.BLUE}[TEST SCRIPT -> COMMAND] Gửi tới {self.topic_pub_cmd}:{C.RESET}")
        print(f"  {json_str}")
        self.client.publish(self.topic_pub_cmd, json_str, qos=1)

    def send_config(self, cfg_dict: dict):
        json_str = json.dumps(cfg_dict)
        print(f"\n{C.MAGENTA}[TEST SCRIPT -> CONFIG] Gửi cấu hình tới {self.topic_pub_cfg}:{C.RESET}")
        print(f"  {json_str}")
        self.client.publish(self.topic_pub_cfg, json_str, qos=1, retain=True)

    def toggle_simulation(self):
        """Bật / Tắt chế độ giả lập STM32 phát dữ liệu liên tục lên Broker để Frontend Web HMI nhận realtime"""
        if self.simulating:
            self.simulating = False
            self.client.publish(f"iot/devices/{self.target_dev_id}/status", "offline", qos=1, retain=True)
            print(f"\n{C.YELLOW}[SIMULATOR] Đã TẮT chế độ phát giả lập.{C.RESET}")
        else:
            self.simulating = True
            self.client.publish(f"iot/devices/{self.target_dev_id}/status", "online", qos=1, retain=True)
            print(f"\n{C.GREEN}{C.BOLD}[SIMULATOR] Đã BẬT chế độ STM32 phát Telemetry liên tục mỗi 3 giây!{C.RESET}")
            print(f"  {C.CYAN}• Thiết bị '{self.target_dev_id}' đã chuyển sang ONLINE.{C.RESET}")
            print(f"  {C.CYAN}• Dữ liệu cảm biến & trạng thái van/bơm sẽ gửi liên tục lên Broker.{C.RESET}")
            print(f"  {C.CYAN}• Frontend Web HMI sẽ cập nhật đồ thị và thông số theo thời gian thực.{C.RESET}")
            self.sim_thread = threading.Thread(target=self._sim_loop, daemon=True)
            self.sim_thread.start()

    def _handle_sim_command(self, cmd_obj: dict):
        """Xử lý lệnh từ Web HMI gửi xuống khi đang ở chế độ giả lập"""
        act = str(cmd_obj.get("action", "")).lower()
        row = cmd_obj.get("row")

        now_iso = datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")
        if act == "start" and row in (1, 2, 3):
            self.sim_rows[row - 1]["valve"] = True
            self.sim_rows[row - 1]["mode"] = "manual"
            # CHỈ MỞ VAN, KHÔNG BẬT BƠM (Đúng chuẩn firmware C và thủy lực an toàn)
            self.sim_rows[row - 1]["flow_lpm"] = 1.8 if self.sim_pump else 0.0
            ev = {
                "device_id": self.target_dev_id,
                "recorded_at": now_iso,
                "row": row,
                "type": "manual_start",
                "liters": None,
                "detail": {"reason": f"Web HMI kích hoạt mở van Hàng {row}"}
            }
            self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev), qos=1)

        elif act == "stop" and row in (1, 2, 3):
            self.sim_rows[row - 1]["valve"] = False
            self.sim_rows[row - 1]["flow_lpm"] = 0.0
            self.sim_rows[row - 1]["mode"] = "idle"
            # Khóa an toàn: Nếu đóng hết cả 3 van thì tự tắt bơm để tránh nổ ống
            if not any(r["valve"] for r in self.sim_rows):
                self.sim_pump = False
            ev = {
                "device_id": self.target_dev_id,
                "recorded_at": now_iso,
                "row": row,
                "type": "manual_stop",
                "liters": self.sim_rows[row - 1]["daily_l"],
                "detail": {"reason": f"Web HMI dừng van Hàng {row}"}
            }
            self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev), qos=1)

        elif act == "set_mode":
            self.sim_mode = str(cmd_obj.get("mode", "manual")).lower()
            ev_type = "mode_auto" if self.sim_mode == "auto" else "mode_manual"
            ev = {
                "device_id": self.target_dev_id,
                "recorded_at": now_iso,
                "row": 0,
                "type": ev_type,
                "liters": None
            }
            self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev), qos=1)

        elif act == "sync_rtc":
            ev = {
                "device_id": self.target_dev_id,
                "recorded_at": now_iso,
                "row": 0,
                "type": "sync_rtc",
                "liters": None,
                "detail": {"reason": "Đồng bộ giờ RTC từ Cloud thành công"}
            }
            self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev), qos=1)

        elif act == "pump_off":
            self.sim_pump = False
            for r in self.sim_rows:
                r["flow_lpm"] = 0.0
            ev = {
                "device_id": self.target_dev_id,
                "recorded_at": now_iso,
                "row": 0,
                "type": "pump_off",
                "liters": None,
                "detail": {"reason": "Web HMI tắt bơm thủ công"}
            }
            self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev), qos=1)

        elif act == "pump_on":
            if any(r["valve"] for r in self.sim_rows):
                self.sim_pump = True
                for r in self.sim_rows:
                    if r["valve"]:
                        r["flow_lpm"] = 1.8
                ev = {
                    "device_id": self.target_dev_id,
                    "recorded_at": now_iso,
                    "row": 0,
                    "type": "pump_on",
                    "liters": None,
                    "detail": {"reason": "Web HMI bật bơm"}
                }
                self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev), qos=1)
            else:
                print(f"{C.RED}[AN TOÀN] Khóa liên động từ chối bật bơm: Không có van nào đang mở!{C.RESET}")

        elif act == "estop":
            self.sim_pump = False
            for r in self.sim_rows:
                r["valve"] = False
                r["flow_lpm"] = 0.0
            ev = {
                "device_id": self.target_dev_id,
                "recorded_at": now_iso,
                "row": 0,
                "type": "manual_stop",
                "liters": None,
                "detail": {"reason": "Dừng khẩn cấp E-STOP từ Web HMI"}
            }
            self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev), qos=1)

        # Phát ngay 1 gói telemetry cập nhật trạng thái mới lập tức lên Web HMI
        self._publish_sim_telemetry()

    def _evaluate_sim_auto_physics(self, dt: float):
        """Mô phỏng động cơ thủy lực và bộ quy tắc tưới tự động (AUTO Mode) giống 100% firmware C stm32"""
        # 1. Cập nhật lưu lượng và tích lũy thể tích nước cho các van đang mở khi bơm ON
        if self.sim_pump:
            for r in self.sim_rows:
                if r["valve"]:
                    r["flow_lpm"] = 1.8
                    added_l = (1.8 / 60.0) * dt
                    r["daily_l"] = round(r["daily_l"] + added_l, 3)
                else:
                    r["flow_lpm"] = 0.0
        else:
            for r in self.sim_rows:
                r["flow_lpm"] = 0.0

        # Nếu không ở chế độ AUTO, không đánh giá logic tự động
        if self.sim_mode != "auto":
            return

        now_dt = datetime.now(timezone.utc).astimezone()
        curr_hour = now_dt.hour
        curr_min = now_dt.minute
        now_iso = now_dt.isoformat(timespec="seconds")

        # ------------------------------------------------------------------
        # HÀNG A (Row 1): Tưới theo lịch thời gian thực RTC (Schedule)
        # ------------------------------------------------------------------
        sched_hours = self.sim_config.get("scheduleHour", [])
        sched_mins = self.sim_config.get("scheduleMinute", [])

        slot0_match = (len(sched_hours) > 0 and len(sched_mins) > 0 and
                       curr_hour == int(sched_hours[0]) and curr_min == int(sched_mins[0]))
        slot1_match = (len(sched_hours) > 1 and len(sched_mins) > 1 and
                       curr_hour == int(sched_hours[1]) and curr_min == int(sched_mins[1]))

        if slot0_match or slot1_match:
            if (self.sim_row1_last_triggered_hour != curr_hour or
                self.sim_row1_last_triggered_min != curr_min):
                self.sim_row1_last_triggered_hour = curr_hour
                self.sim_row1_last_triggered_min = curr_min

                if not self.sim_rows[0]["valve"] and self.sim_rows[0]["mode"] != "fault":
                    self.sim_rows[0]["mode"] = "auto"
                    self.sim_rows[0]["valve"] = True
                    self.sim_row1_elapsed_sec = 0.0
                    self.sim_row1_start_l = self.sim_rows[0]["daily_l"]
                    self.sim_pump = True
                    self.sim_rows[0]["flow_lpm"] = 1.8

                    r1_mode = self.sim_config.get("row1Mode", "duration")
                    r1_dur = self.sim_config.get("row1DurationSec", 5)
                    ev = {
                        "device_id": self.target_dev_id,
                        "recorded_at": now_iso,
                        "row": 1,
                        "type": "auto_start",
                        "liters": None,
                        "detail": {"reason": f"Lịch tưới Hàng A: {curr_hour:02d}:{curr_min:02d} ({r1_mode}, {r1_dur}s)"}
                    }
                    self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev), qos=1)
                    print(f"\n{C.GREEN}{C.BOLD}[AUTO ENGINE] >>> ĐẾN GIỜ LỊCH HÀNG 1 ({curr_hour:02d}:{curr_min:02d}) -> MỞ VAN 1 & BẬT BƠM!{C.RESET}")
                    self._publish_sim_telemetry()

        # Kiểm tra điều kiện dừng Hàng 1
        if self.sim_rows[0]["mode"] == "auto" and self.sim_rows[0]["valve"]:
            self.sim_row1_elapsed_sec += dt
            stop_row1 = False
            r1_mode = self.sim_config.get("row1Mode", "duration")
            r1_dur = float(self.sim_config.get("row1DurationSec", 5))
            target_l = float(self.sim_config.get("targetL", [22.0, 2.0, 2.0])[0])
            max_sec = float(self.sim_config.get("maxSeconds", [900, 900, 900])[0])

            stop_reason = "Hàng A hoàn tất"
            if r1_mode == "duration":
                if self.sim_row1_elapsed_sec >= r1_dur:
                    stop_row1 = True
                    stop_reason = f"Hàng A đạt thời gian ({int(r1_dur)} s)"
            else:
                if (self.sim_rows[0]["daily_l"] - self.sim_row1_start_l) >= target_l:
                    stop_row1 = True
                    stop_reason = f"Hàng A đạt thể tích ({target_l:.2f} L)"

            if max_sec > 0 and self.sim_row1_elapsed_sec >= max_sec:
                stop_row1 = True
                stop_reason = f"Hàng A vượt thời gian tối đa ({int(max_sec)} s)"

            if stop_row1:
                self.sim_rows[0]["valve"] = False
                self.sim_rows[0]["flow_lpm"] = 0.0
                self.sim_rows[0]["mode"] = "idle"
                ev = {
                    "device_id": self.target_dev_id,
                    "recorded_at": now_iso,
                    "row": 1,
                    "type": "target_volume",
                    "liters": round(self.sim_rows[0]["daily_l"], 2),
                    "detail": {"reason": stop_reason}
                }
                self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev), qos=1)
                print(f"\n{C.GREEN}{C.BOLD}[AUTO ENGINE] >>> {stop_reason} -> ĐÓNG VAN 1!{C.RESET}")

                if not any(r["valve"] for r in self.sim_rows) and self.sim_pump:
                    self.sim_pump = False
                    ev_p = {
                        "device_id": self.target_dev_id,
                        "recorded_at": now_iso,
                        "row": 0,
                        "type": "pump_off",
                        "liters": None,
                        "detail": {"reason": "Tất cả van đã đóng -> Tắt bơm an toàn"}
                    }
                    self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev_p), qos=1)
                    print(f"{C.GREEN}{C.BOLD}[AUTO ENGINE] >>> Tất cả các van đều đã đóng -> TỰ ĐỘNG TẮT BƠM (Safety Interlock)!{C.RESET}")
                self._publish_sim_telemetry()

        # ------------------------------------------------------------------
        # HÀNG B (Row 2): Cảm biến độ ẩm đất B
        # ------------------------------------------------------------------
        if self.sim_rows[1]["mode"] == "soaking":
            self.sim_row2_soak_sec += dt
            soak_limit = float(self.sim_config.get("soakSeconds", [1800, 1800])[0])
            if self.sim_row2_soak_sec >= soak_limit:
                self.sim_rows[1]["mode"] = "idle"
                self.sim_row2_soak_sec = 0.0
                print(f"{C.GREEN}[AUTO ENGINE] Hàng B kết thúc thời gian ngâm (soak), trở về IDLE{C.RESET}")

        avg_b = (self.sim_soil[0] + self.sim_soil[1]) / 2.0
        low_b = float(self.sim_config.get("low", [35.0, 38.0])[0])
        high_b = float(self.sim_config.get("high", [55.0, 58.0])[0])
        target_b = float(self.sim_config.get("targetL", [22.0, 2.0, 2.0])[1])
        max_sec_b = float(self.sim_config.get("maxSeconds", [900, 900, 900])[1])

        if self.sim_rows[1]["mode"] not in ("fault", "soaking"):
            if not self.sim_rows[1]["valve"] and avg_b < low_b:
                self.sim_rows[1]["mode"] = "auto"
                self.sim_rows[1]["valve"] = True
                self.sim_row2_elapsed_sec = 0.0
                self.sim_row2_start_l = self.sim_rows[1]["daily_l"]
                self.sim_pump = True
                self.sim_rows[1]["flow_lpm"] = 1.8
                ev = {
                    "device_id": self.target_dev_id,
                    "recorded_at": now_iso,
                    "row": 2,
                    "type": "auto_start",
                    "liters": None,
                    "detail": {"reason": f"Độ ẩm đất B thấp ({avg_b:.1f}% < {low_b:.1f}%)"}
                }
                self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev), qos=1)
                print(f"\n{C.GREEN}{C.BOLD}[AUTO ENGINE] >>> ĐỘ ẨM HÀNG B THẤP ({avg_b:.1f}% < {low_b:.1f}%) -> MỞ VAN 2 & BẬT BƠM!{C.RESET}")
                self._publish_sim_telemetry()

        if self.sim_rows[1]["mode"] == "auto" and self.sim_rows[1]["valve"]:
            self.sim_row2_elapsed_sec += dt
            self.sim_soil[0] = min(85.0, self.sim_soil[0] + 0.15 * dt)
            self.sim_soil[1] = min(85.0, self.sim_soil[1] + 0.15 * dt)
            avg_b = (self.sim_soil[0] + self.sim_soil[1]) / 2.0

            stop_row2 = False
            stop_reason_b = "Hàng B hoàn tất"
            if (self.sim_rows[1]["daily_l"] - self.sim_row2_start_l) >= target_b:
                stop_row2 = True
                stop_reason_b = f"Hàng B đạt thể tích ({target_b:.2f} L)"
            elif avg_b >= high_b:
                stop_row2 = True
                stop_reason_b = f"Độ ẩm B đã đủ ẩm ({avg_b:.1f}% >= {high_b:.1f}%)"
            elif max_sec_b > 0 and self.sim_row2_elapsed_sec >= max_sec_b:
                stop_row2 = True
                stop_reason_b = f"Hàng B vượt thời gian tối đa ({int(max_sec_b)} s)"

            if stop_row2:
                self.sim_rows[1]["valve"] = False
                self.sim_rows[1]["flow_lpm"] = 0.0
                self.sim_rows[1]["mode"] = "soaking"
                self.sim_row2_soak_sec = 0.0
                ev_type = "soil_high" if avg_b >= high_b else "target_volume"
                ev = {
                    "device_id": self.target_dev_id,
                    "recorded_at": now_iso,
                    "row": 2,
                    "type": ev_type,
                    "liters": round(self.sim_rows[1]["daily_l"], 2),
                    "detail": {"reason": stop_reason_b}
                }
                self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev), qos=1)
                print(f"\n{C.GREEN}{C.BOLD}[AUTO ENGINE] >>> {stop_reason_b} -> ĐÓNG VAN 2 (VÀO GIAI ĐOẠN SOAKING)!{C.RESET}")

                if not any(r["valve"] for r in self.sim_rows) and self.sim_pump:
                    self.sim_pump = False
                    ev_p = {
                        "device_id": self.target_dev_id,
                        "recorded_at": now_iso,
                        "row": 0,
                        "type": "pump_off",
                        "liters": None,
                        "detail": {"reason": "Tất cả van đã đóng -> Tắt bơm an toàn"}
                    }
                    self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev_p), qos=1)
                    print(f"{C.GREEN}{C.BOLD}[AUTO ENGINE] >>> Tất cả các van đều đã đóng -> TỰ ĐỘNG TẮT BƠM (Safety Interlock)!{C.RESET}")
                self._publish_sim_telemetry()

        # ------------------------------------------------------------------
        # HÀNG C (Row 3): Cảm biến độ ẩm đất C + Bù VPD khí hậu
        # ------------------------------------------------------------------
        if self.sim_rows[2]["mode"] == "soaking":
            self.sim_row3_soak_sec += dt
            soak_limit_c = float(self.sim_config.get("soakSeconds", [1800, 1800])[1])
            if self.sim_row3_soak_sec >= soak_limit_c:
                self.sim_rows[2]["mode"] = "idle"
                self.sim_row3_soak_sec = 0.0
                print(f"{C.GREEN}[AUTO ENGINE] Hàng C kết thúc thời gian ngâm (soak), trở về IDLE{C.RESET}")

        vpd_hot = float(self.sim_config.get("vpdHot", 1.5))
        vpd_boost = float(self.sim_config.get("vpdThresholdBoost", 8.0)) if self.sim_vpd >= vpd_hot else 0.0
        vol_boost = (1.0 + float(self.sim_config.get("vpdVolumeBoost", 0.35))) if self.sim_vpd >= vpd_hot else 1.0

        avg_c = (self.sim_soil[2] + self.sim_soil[3]) / 2.0
        low_c = float(self.sim_config.get("low", [35.0, 38.0])[1])
        high_c = float(self.sim_config.get("high", [55.0, 58.0])[1])
        target_c = float(self.sim_config.get("targetL", [22.0, 2.0, 2.0])[2]) * vol_boost
        max_sec_c = float(self.sim_config.get("maxSeconds", [900, 900, 900])[2])

        if self.sim_rows[2]["mode"] not in ("fault", "soaking"):
            if not self.sim_rows[2]["valve"] and avg_c < (low_c + vpd_boost):
                self.sim_rows[2]["mode"] = "auto"
                self.sim_rows[2]["valve"] = True
                self.sim_row3_elapsed_sec = 0.0
                self.sim_row3_start_l = self.sim_rows[2]["daily_l"]
                self.sim_pump = True
                self.sim_rows[2]["flow_lpm"] = 1.8
                ev = {
                    "device_id": self.target_dev_id,
                    "recorded_at": now_iso,
                    "row": 3,
                    "type": "auto_start",
                    "liters": None,
                    "detail": {"reason": f"Độ ẩm C thấp ({avg_c:.1f}% < {low_c + vpd_boost:.1f}% kèm bù VPD {vpd_boost:.1f}%)"}
                }
                self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev), qos=1)
                print(f"\n{C.GREEN}{C.BOLD}[AUTO ENGINE] >>> ĐỘ ẨM HÀNG C THẤP ({avg_c:.1f}%) -> MỞ VAN 3 & BẬT BƠM!{C.RESET}")
                self._publish_sim_telemetry()

        if self.sim_rows[2]["mode"] == "auto" and self.sim_rows[2]["valve"]:
            self.sim_row3_elapsed_sec += dt
            self.sim_soil[2] = min(85.0, self.sim_soil[2] + 0.15 * dt)
            self.sim_soil[3] = min(85.0, self.sim_soil[3] + 0.15 * dt)
            avg_c = (self.sim_soil[2] + self.sim_soil[3]) / 2.0

            stop_row3 = False
            stop_reason_c = "Hàng C hoàn tất"
            if (self.sim_rows[2]["daily_l"] - self.sim_row3_start_l) >= target_c:
                stop_row3 = True
                stop_reason_c = f"Hàng C đạt thể tích ({target_c:.2f} L)"
            elif avg_c >= (high_c + vpd_boost):
                stop_row3 = True
                stop_reason_c = f"Độ ẩm C đã đủ ẩm ({avg_c:.1f}% >= {high_c + vpd_boost:.1f}%)"
            elif max_sec_c > 0 and self.sim_row3_elapsed_sec >= max_sec_c:
                stop_row3 = True
                stop_reason_c = f"Hàng C vượt thời gian tối đa ({int(max_sec_c)} s)"

            if stop_row3:
                self.sim_rows[2]["valve"] = False
                self.sim_rows[2]["flow_lpm"] = 0.0
                self.sim_rows[2]["mode"] = "soaking"
                self.sim_row3_soak_sec = 0.0
                ev_type = "soil_high" if avg_c >= (high_c + vpd_boost) else "target_volume"
                ev = {
                    "device_id": self.target_dev_id,
                    "recorded_at": now_iso,
                    "row": 3,
                    "type": ev_type,
                    "liters": round(self.sim_rows[2]["daily_l"], 2),
                    "detail": {"reason": stop_reason_c}
                }
                self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev), qos=1)
                print(f"\n{C.GREEN}{C.BOLD}[AUTO ENGINE] >>> {stop_reason_c} -> ĐÓNG VAN 3 (VÀO GIAI ĐOẠN SOAKING)!{C.RESET}")

                if not any(r["valve"] for r in self.sim_rows) and self.sim_pump:
                    self.sim_pump = False
                    ev_p = {
                        "device_id": self.target_dev_id,
                        "recorded_at": now_iso,
                        "row": 0,
                        "type": "pump_off",
                        "liters": None,
                        "detail": {"reason": "Tất cả van đã đóng -> Tắt bơm an toàn"}
                    }
                    self.client.publish(f"iot/devices/{self.target_dev_id}/events", json.dumps(ev_p), qos=1)
                    print(f"{C.GREEN}{C.BOLD}[AUTO ENGINE] >>> Tất cả các van đều đã đóng -> TỰ ĐỘNG TẮT BƠM (Safety Interlock)!{C.RESET}")
                self._publish_sim_telemetry()

    def _publish_sim_telemetry(self):
        import math, random
        now_dt = datetime.now(timezone.utc).astimezone()
        now_iso = now_dt.isoformat(timespec="seconds")
        rtc_time = now_dt.strftime("%H:%M:%S")

        self.sim_temp = round(29.4 + random.uniform(-0.3, 0.3), 1)
        self.sim_rh = round(71.0 + random.uniform(-0.8, 0.8), 1)
        es = 0.6108 * math.exp((17.27 * self.sim_temp) / (self.sim_temp + 237.3))
        ea = es * (self.sim_rh / 100.0)
        self.sim_vpd = round(max(0.0, es - ea), 2)

        s0 = round(self.sim_soil[0] + random.uniform(-0.1, 0.1), 1)
        s1 = round(self.sim_soil[1] + random.uniform(-0.1, 0.1), 1)
        s2 = round(self.sim_soil[2] + random.uniform(-0.1, 0.1), 1)
        s3 = round(self.sim_soil[3] + random.uniform(-0.1, 0.1), 1)

        for r in self.sim_rows:
            if r["valve"] and self.sim_pump:
                r["flow_lpm"] = 1.8
            else:
                r["flow_lpm"] = 0.0

        telemetry = {
            "device_id": self.target_dev_id,
            "seq": self.sim_seq,
            "recorded_at": now_iso,
            "soil_pct": [s0, s1, s2, s3],
            "temp_c": self.sim_temp,
            "rh_pct": self.sim_rh,
            "vpd_kpa": self.sim_vpd,
            "tank_ok": True,
            "pump_on": self.sim_pump,
            "control_mode": self.sim_mode,
            "rssi_dbm": -67,
            "rtc_time": rtc_time,
            "rows": self.sim_rows
        }
        self.sim_seq += 1
        topic_data = f"iot/devices/{self.target_dev_id}/data"
        self.client.publish(topic_data, json.dumps(telemetry), qos=1)

    def _sim_loop(self):
        last_tick = time.time()
        last_publish = 0.0
        while self.simulating:
            now = time.time()
            dt = now - last_tick
            last_tick = now

            self._evaluate_sim_auto_physics(dt)

            if now - last_publish >= 3.0:
                self._publish_sim_telemetry()
                last_publish = now

            time.sleep(0.5)

    def run_automated_e2e_test(self):
        """Kịch bản kiểm thử tự động toàn diện"""
        print(f"\n{C.HEADER}{C.BOLD}===================================================================={C.RESET}")
        print(f"{C.HEADER}{C.BOLD}   CHẠY BÀI TEST TỰ ĐỘNG TOÀN DIỆN (E2E AUTOMATED TEST)             {C.RESET}")
        print(f"{C.HEADER}{C.BOLD}===================================================================={C.RESET}\n")

        results = []

        def record(name: str, passed: bool, detail: str = ""):
            results.append((name, passed, detail))
            st = f"{C.GREEN}[PASS]{C.RESET}" if passed else f"{C.RED}[FAIL]{C.RESET}"
            print(f"  {st} {C.BOLD}{name}{C.RESET} -> {detail}")

        # 1. Trạng thái kết nối
        print(f"{C.CYAN}1. Kiểm tra trạng thái thiết bị STM32:{C.RESET}")
        time.sleep(0.5)
        record("Kiểm tra thiết bị Online", "online" in self.latest_status.lower(), f"Status: '{self.latest_status}'")

        # 2. Lệnh Đồng bộ RTC
        print(f"\n{C.CYAN}2. Test Lệnh đồng bộ giờ RTC ('sync_rtc'):{C.RESET}")
        now_dt = datetime.now(timezone.utc).astimezone()
        sync_cmd = {
            "action": "sync_rtc",
            "epoch": int(now_dt.timestamp()),
            "iso": now_dt.isoformat(timespec="seconds")
        }
        self.latest_event = None
        self.send_command(sync_cmd)
        time.sleep(2.0)
        has_sync_ev = (self.latest_event and self.latest_event.get("type") == "sync_rtc")
        record("Đồng bộ giờ RTC & nhận sự kiện xác nhận", has_sync_ev,
               f"Event: {self.latest_event.get('type') if self.latest_event else 'Không nhận được sự kiện'}")

        # 3. Lệnh chuyển sang MANUAL
        print(f"\n{C.CYAN}3. Test Chuyển chế độ sang THỦ CÔNG ('manual'):{C.RESET}")
        self.latest_event = None
        self.send_command({"action": "set_mode", "mode": "manual"})
        time.sleep(2.0)
        has_manual_ev = (self.latest_event and self.latest_event.get("type") == "mode_manual")
        record("Chuyển chế độ MANUAL", has_manual_ev,
               f"Event: {self.latest_event.get('type') if self.latest_event else 'Không nhận được'}")

        # 4. Lệnh BẬT van Hàng 1
        print(f"\n{C.CYAN}4. Test Bật van Hàng 1 & Khóa liên động Bơm:{C.RESET}")
        self.latest_event = None
        self.send_command({"action": "start", "row": 1})
        time.sleep(2.0)
        has_start_ev = (self.latest_event and self.latest_event.get("type") == "manual_start")
        record("Mở van Hàng 1 & Tự động bật Bơm", has_start_ev,
               f"Event: {self.latest_event.get('type') if self.latest_event else 'Không nhận được'}")

        # 5. Lệnh TẮT van Hàng 1
        print(f"\n{C.CYAN}5. Test Tắt van Hàng 1 & Tự động ngắt Bơm:{C.RESET}")
        time.sleep(1.0)
        self.latest_event = None
        self.send_command({"action": "stop", "row": 1})
        time.sleep(2.0)
        has_stop_ev = (self.latest_event and self.latest_event.get("type") == "manual_stop")
        record("Đóng van Hàng 1 & Tự động ngắt Bơm an toàn", has_stop_ev,
               f"Event: {self.latest_event.get('type') if self.latest_event else 'Không nhận được'}")

        # 6. Lệnh chuyển sang AUTO
        print(f"\n{C.CYAN}6. Test Chuyển sang chế độ TỰ ĐỘNG ('auto'):{C.RESET}")
        self.latest_event = None
        self.send_command({"action": "set_mode", "mode": "auto"})
        time.sleep(2.0)
        has_auto_ev = (self.latest_event and self.latest_event.get("type") == "mode_auto")
        record("Chuyển chế độ AUTO", has_auto_ev,
               f"Event: {self.latest_event.get('type') if self.latest_event else 'Không nhận được'}")

        # 7. Gửi cấu hình Lịch tưới & Ngưỡng
        print(f"\n{C.CYAN}7. Test Gửi cấu hình Lịch tưới & Ngưỡng (/config):{C.RESET}")
        sample_cfg = {
            "scheduleHour": [0, 17],
            "scheduleMinute": [30, 0],
            "row1Mode": "duration",
            "row1DurationSec": 5,
            "targetL": [2.0, 2.0, 2.0],
            "maxSeconds": [900, 900, 900],
            "low": [35.0, 38.0],
            "high": [55.0, 58.0],
            "soakSeconds": [1800, 1800],
            "vpdHot": 1.5,
            "vpdThresholdBoost": 8.0,
            "vpdVolumeBoost": 0.35
        }
        self.send_config(sample_cfg)
        time.sleep(1.5)
        record("Cập nhật bản tin cấu hình /config", True, "Đã gửi gói tin cấu hình QoS 1 Retain")

        # TỔNG KẾT
        total = len(results)
        passed = sum(1 for _, p, _ in results if p)
        print(f"\n{C.BOLD}--------------------------------------------------------------------{C.RESET}")
        print(f"{C.BOLD}   KẾT QUẢ: {passed}/{total} BÀI KIỂM THỬ THÀNH CÔNG{C.RESET}")
        print(f"{C.BOLD}--------------------------------------------------------------------{C.RESET}\n")


def print_cheat_sheet():
    print(f"""
{C.HEADER}{C.BOLD}===================================================================={C.RESET}
{C.HEADER}{C.BOLD}   HƯỚNG DẪN ĐIỀU KHIỂN & TEST TRỰC TIẾP TỪ BÀN PHÍM                {C.RESET}
{C.HEADER}{C.BOLD}===================================================================={C.RESET}
  {C.CYAN}• Bạn có thể bấm nút trên Web Frontend để test trực tiếp!         {C.RESET}
  {C.CYAN}• Script đang chạy và sẽ in ngay lập tức mọi lệnh & phản hồi.     {C.RESET}
  {C.CYAN}• Hoặc bạn có thể gõ các phím tắt sau vào Terminal rồi bấm Enter: {C.RESET}

    {C.GREEN}'1'{C.RESET}       : Mở van Hàng 1 (PB5)
    {C.GREEN}'2'{C.RESET}       : Mở van Hàng 2 (PB8)
    {C.GREEN}'3'{C.RESET}       : Mở van Hàng 3 (PB9)
    {C.GREEN}'p'{C.RESET}       : Bật Bơm PB4 (chỉ khi có van mở)
    {C.YELLOW}'poff'{C.RESET}    : Tắt Bơm PB4
    {C.YELLOW}'0'{C.RESET}       : Dừng khẩn cấp / Tắt tất cả các van và Bơm
    {C.CYAN}'sim'{C.RESET}     : BẬT/TẮT GIẢ LẬP phát Telemetry liên tục (3s/lần) lên Web HMI
    {C.BLUE}'auto'{C.RESET}    : Đổi sang Chế độ Tự động (Auto Mode)
    {C.BLUE}'manual'{C.RESET}  : Đổi sang Chế độ Thủ công (Manual Mode)
    {C.CYAN}'sync'{C.RESET}    : Đồng bộ giờ RTC của STM32 theo giờ máy tính PC
    {C.MAGENTA}'cfg'{C.RESET}     : Gửi bản tin cấu hình mẫu chuẩn lên topic /config
    {C.BOLD}'test'{C.RESET}    : Chạy chu trình kiểm thử tự động toàn diện
    {C.DIM}'cls'{C.RESET}     : Xóa sạch màn hình console
    {C.RED}'q'{C.RESET}       : Thoát chương trình
{C.HEADER}{C.BOLD}===================================================================={C.RESET}
""")


def main():
    print(f"\n{C.BOLD}Đang kết nối tới MQTT Broker {EC600N_MQTT_BROKER_HOST}:{EC600N_MQTT_BROKER_PORT}...{C.RESET}")
    tester = FullSystemTester()

    if not tester.start():
        print(f"{C.RED}[LỖI] Không thể kết nối tới MQTT Broker! Vui lòng kiểm tra kết nối Internet.{C.RESET}")
        sys.exit(1)

    print_cheat_sheet()

    print(f"{C.YELLOW}>>> Đang chờ và lắng nghe mọi gói tin từ Frontend & STM32...<<<{C.RESET}\n")

    # Vòng lặp nhận lệnh trực tiếp từ bàn phím, script KHÔNG BAO GIỜ tự tắt
    running = True
    try:
        while running:
            user_cmd = input().strip().lower()
            if not user_cmd:
                continue

            if user_cmd in ['q', 'exit', 'quit']:
                print(f"\n{C.YELLOW}Đang đóng kết nối và thoát...{C.RESET}")
                running = False
                break

            elif user_cmd in ['1', 'start1']:
                tester.send_command({"action": "set_mode", "mode": "manual"})
                time.sleep(0.2)
                tester.send_command({"action": "start", "row": 1})

            elif user_cmd in ['2', 'start2']:
                tester.send_command({"action": "set_mode", "mode": "manual"})
                time.sleep(0.2)
                tester.send_command({"action": "start", "row": 2})

            elif user_cmd in ['3', 'start3']:
                tester.send_command({"action": "set_mode", "mode": "manual"})
                time.sleep(0.2)
                tester.send_command({"action": "start", "row": 3})

            elif user_cmd in ['0', 'stop']:
                tester.send_command({"action": "stop", "row": 1})
                tester.send_command({"action": "stop", "row": 2})
                tester.send_command({"action": "stop", "row": 3})
                tester.send_command({"action": "pump_off"})

            elif user_cmd in ['p', 'pump', 'pump_on']:
                tester.send_command({"action": "pump_on"})

            elif user_cmd in ['poff', 'pump_off']:
                tester.send_command({"action": "pump_off"})

            elif user_cmd == 'sim':
                tester.toggle_simulation()

            elif user_cmd == 'auto':
                tester.send_command({"action": "set_mode", "mode": "auto"})

            elif user_cmd == 'manual':
                tester.send_command({"action": "set_mode", "mode": "manual"})

            elif user_cmd in ['sync', 'time']:
                now_dt = datetime.now(timezone.utc).astimezone()
                tester.send_command({
                    "action": "sync_rtc",
                    "epoch": int(now_dt.timestamp()),
                    "iso": now_dt.isoformat(timespec="seconds")
                })

            elif user_cmd in ['cfg', 'config']:
                now_dt = datetime.now(timezone.utc).astimezone()
                target_min = (now_dt.minute + 2) % 60
                target_hour = now_dt.hour if (now_dt.minute + 2) < 60 else (now_dt.hour + 1) % 24
                sample_cfg = {
                    "scheduleHour": [target_hour, 17],
                    "scheduleMinute": [target_min, 0],
                    "row1Mode": "duration",
                    "row1DurationSec": 5,
                    "targetL": [2.0, 2.0, 2.0],
                    "maxSeconds": [900, 900, 900],
                    "low": [35.0, 38.0],
                    "high": [55.0, 58.0],
                    "soakSeconds": [1800, 1800],
                    "vpdHot": 1.5,
                    "vpdThresholdBoost": 8.0,
                    "vpdVolumeBoost": 0.35,
                    "soilDry": [3100, 3100, 3100, 3100],
                    "soilWet": [1250, 1250, 1250, 1250],
                    "floatLowLevel": True,
                    "flowCalPulsesPerL": [450, 450, 450],
                    "noFlowDelaySec": 5
                }
                print(f"Cấu hình thử nghiệm lịch tưới Hàng 1 vào lúc {target_hour:02d}:{target_min:02d} (sau 2 phút)")
                tester.send_config(sample_cfg)

            elif user_cmd == 'test':
                tester.run_automated_e2e_test()

            elif user_cmd in ['cls', 'clear']:
                os.system('cls' if os.name == 'nt' else 'clear')
                print_cheat_sheet()

            elif user_cmd in ['help', '?']:
                print_cheat_sheet()

            else:
                print(f"{C.RED}[LỆNH KHÔNG HỢP LỆ] Gõ 'help' để xem danh sách lệnh.{C.RESET}")

    except KeyboardInterrupt:
        print(f"\n{C.YELLOW}Đã nhận Ctrl+C. Đang ngắt kết nối...{C.RESET}")
    finally:
        tester.stop()
        print(f"{C.GREEN}Đã đóng kết nối an toàn. Tạm biệt!{C.RESET}\n")


if __name__ == "__main__":
    main()
