/*
 * CODE CHO ESP32-S3: ĐỌC DỮ LIỆU YDLIDAR X2 + TỰ BUNG CỬA SỔ WIFI & ĐỒNG BỘ KÉP 2 ESP
 * Đã trang bị:
 * 1. Tự động kiểm tra cả 2 chiều dây Xanh/Vàng (GPIO 16 = RX / GPIO 15 = M_EN và ngược lại GPIO 15 = RX / GPIO 16 = M_EN) + Lệnh kích 0xA5 0x60.
 * 2. Khi đã nhận được luồng byte Laser từ YDLidar X2 -> Khóa cứng cấu hình chân đó để truyền 100% tốc độ cao!
 * 3. Đường ống WebSocket 2 chiều (/ws/push_lidar): Quét Radar 360° không biên & nhận lệnh W, A, S, D, G, X tức thì!
 * 4. Lưu Wi-Fi vĩnh viễn vào bộ nhớ Flash + Captive Portal DNS: Vừa bắt Wi-Fi "AGV_S3_WIFI"
 *    trên điện thoại là TỰ ĐỘNG BUNG TRANG CÀI ĐẶT lên màn hình (không cần gõ 192.168.4.1)!
 * 5. Đồng bộ kép P2P: Nhập Wi-Fi 1 lần trên 1 mạch là cả 2 mạch cùng lưu và cùng kết nối!
 * 6. [MỚI NÂNG CẤP] Nút "XÓA MẠNG ĐÃ LƯU" trên cả Web điện thoại lẫn Web Dashboard để quay về mạng mặc định!
 */

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <esp_system.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <math.h>
#include <stdarg.h>

// ================= 1. DANH SÁCH WIFI 2.4GHz TỰ ĐỘNG KẾT NỐI =================
struct WiFiCred {
  const char* ssid;
  const char* pass;
};
// Thêm/sửa mạng Wi-Fi 2.4GHz tại đây (xe tự quét và bắt mạng khớp có sóng mạnh nhất)
const WiFiCred KNOWN_WIFIS[] = {
  {"superidol",     "333335555555333331"}, 
  {"cuong",         "3007322006"},  // Hotspot điện thoại
  {"TP-Link_2726",  "40363455"},    // Wi-Fi cố định
  //{"Anh Hoa",       "88888888"},    // Wi-Fi Anh Hoa
};
const int KNOWN_WIFI_COUNT = sizeof(KNOWN_WIFIS) / sizeof(KNOWN_WIFIS[0]);

Preferences wifiPrefs;
WebServer portalServer(80);
DNSServer dnsServer;
const byte DNS_PORT = 53;
String saved_ssid = "";
String saved_pass = "";
bool portal_saved_new_wifi = false;
bool received_from_peer    = false;
const char* ap_setup_name  = "AGV_S3_WIFI";
const char* peer_ap_name   = "AGV_CAM_WIFI";
// === [MỚI NÂNG CẤP - MẬT KHẨU BẢO VỆ WIFI CỨU HỘ CỦA 2 ESP32 (Tối thiểu 8 ký tự)] ===
const char* ap_password    = "12345678";        // Bạn có thể đổi mật khẩu này theo ý muốn!
// ===================================================================================

// ================= 2. ĐỊA CHỈ ĐƯỜNG HẦM & TỰ ĐỘNG ĐỒNG BỘ =================
String tunnel_host            = "resolve-extends-agreement-imagination.trycloudflare.com";
const char* tunnel_sync_topic = "cuong_agv_tunnel_2026_secret";
const char* agv_secret_key    = "Cuong_AGV_Secret_2026";

// ================= 3. CẤU HÌNH CHÂN KẾT NỐI YDLIDAR X2 & 4 ĐỘNG CƠ TB6612FNG =================
int active_lidar_rx_pin    = 11;
int active_lidar_motor_pin = 12;
bool lidar_pin_locked      = false;

// Chân 4 Động cơ TB6612FNG theo đúng sơ đồ mạch PCB AGV (Lưu ý: Chọn Tools -> PSRAM -> Disabled)
#define M1_PWM_PIN  21   // Trước - Trái
#define M1_IN1_PIN  48
#define M1_IN2_PIN  47

#define M2_PWM_PIN  36   // Trước - Phải
#define M2_IN1_PIN  45
#define M2_IN2_PIN  35

#define M3_PWM_PIN  38   // Sau - Trái
#define M3_IN1_PIN  40
#define M3_IN2_PIN  39

#define M4_PWM_PIN  2    // Sau - Phải
#define M4_IN1_PIN  41
#define M4_IN2_PIN  42

int MOTOR_SPEED_PWM = 145; // Tốc độ đi thẳng/lùi (0..255) - giảm nhẹ để phanh chuẩn, tránh trượt quán tính
int TURN_SPEED_PWM  = 230; // Tốc độ xoay tại chỗ & đi ngang Mecanum (cần lực lớn để thắng ma sát con lăn)
int CURVE_INNER_PWM = 65;  // Tốc độ bánh bên trong khi vừa đi vừa cua (W+A, W+D, S+A, S+D)
int CURVE_OUTER_PWM = 230; // Tốc độ bánh bên ngoài khi vừa đi vừa cua

// ================= 4. CẢM BIẾN SIÊU ÂM HC-SR05 (CHỐNG VA CHẠM ĐẦU XE) =================
#define SONAR_TRIG_PIN   14
#define SONAR_ECHO_PIN   13
#define SONAR_STOP_MM       300  // Tự động phanh dừng ngay lập tức nếu vật cản trước mũi <= 30 cm (300 mm)
#define SONAR_CONFIRM_COUNT 3    // Cần 3 lần đọc liên tiếp (120ms) mới xác nhận vật cản thật, chống nhiễu EMI motor
#define CMD_WATCHDOG_MS     2500 // Tự động phanh nếu quá 2500ms không có lệnh mới (chống trôi khi lag/mất kết nối)

uint16_t latest_sonar_mm = 0;
uint8_t  sonar_danger_streak = 0;
unsigned long last_sonar_read_ms = 0;
unsigned long last_sonar_send_ms = 0;
unsigned long last_drive_cmd_ms = 0;
char current_drive_cmd = 'X';
int target_pwm[4]  = {0, 0, 0, 0};
int current_pwm[4] = {0, 0, 0, 0};
unsigned long last_ramp_ms = 0;

WiFiClientSecure secureClient;
bool ws_connected = false;

// ================= 5. ĐỊNH VỊ TRẠM KHO DI ĐỘNG (WI-FI FTM 802.11mc + BLE BEACON 2.0m) =================
const char* BEACON_PREFIX = "AGV_BEACON";
volatile uint8_t  beacon_zone_id        = 1;
volatile uint16_t beacon_radius_cm      = 200;   // Bán kính vùng kho mặc định: 200 cm (2.0m)
volatile int8_t   beacon_tx_power_1m    = -59;   // RSSI tham chiếu tại 1m (dBm)
volatile uint8_t  beacon_ftm_channel    = 6;
uint8_t  beacon_bssid[6]       = {0};
volatile bool beacon_bssid_found = false;

volatile float    ble_rssi_ema       = 0.0f;
int8_t            ble_rssi_ring[7]   = {0};
uint8_t           ble_rssi_ring_idx  = 0;
uint8_t           ble_rssi_ring_count = 0;
volatile uint16_t ble_dist_cm        = 0;
volatile unsigned long last_ble_ms   = 0;
volatile int8_t   latest_ble_rssi    = 0;

volatile uint16_t ftm_dist_cm        = 0;
uint16_t          ftm_dist_ring[5]   = {0};
uint8_t           ftm_ring_idx       = 0;
uint8_t           ftm_ring_count     = 0;
volatile unsigned long last_ftm_ms   = 0;
volatile bool     ftm_in_progress    = false;
volatile uint8_t  ftm_fail_streak    = 0;
unsigned long     last_ftm_diag_ms   = 0;
bool              ftm_disabled_for_stability = false;
uint8_t           ftm_ws_drop_count  = 0;

uint16_t beacon_fused_dist_cm  = 0;
bool     beacon_in_zone        = false;
uint8_t  beacon_src_mode       = 0;     // 0=Chưa thấy, 1=BLE, 2=FTM, 3=FTM+BLE
volatile bool     ble_scan_running      = false;
volatile bool     ble_scan_completed    = false;
volatile unsigned long last_ble_scan_done_ms = 0;
bool              beacon_state_changed  = false;
unsigned long last_ble_scan_ms = 0;
unsigned long last_ftm_req_ms  = 0;
unsigned long last_beacon_send_ms = 0;
BLEScan* pBeaconBLEScan        = nullptr;

void onBleScanDone(BLEScanResults results) {
  ble_scan_running = false;
  ble_scan_completed = true;
  last_ble_scan_done_ms = millis();
}

class AGVBeaconBLECallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) override {
    bool matched = false;

    if (advertisedDevice.haveManufacturerData()) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
      String mfg = advertisedDevice.getManufacturerData();
      const uint8_t* ptr = (const uint8_t*)mfg.c_str();
      size_t len = mfg.length();
#else
      std::string mfg = advertisedDevice.getManufacturerData();
      const uint8_t* ptr = (const uint8_t*)mfg.data();
      size_t len = mfg.size();
#endif
      if (len >= 10 && ptr[2] == 'A' && ptr[3] == 'G' && ptr[4] == 'V') {
        matched = true;
        beacon_zone_id     = ptr[5];
        uint16_t adv_rad   = (uint16_t)(ptr[6] | ((uint16_t)ptr[7] << 8));
        if (adv_rad >= 100 && adv_rad <= 1000) {
          beacon_radius_cm = adv_rad;
        }
        beacon_ftm_channel = ptr[8];
        beacon_tx_power_1m = -(int8_t)ptr[9];
        if (len >= 16) {
          memcpy(beacon_bssid, &ptr[10], 6);
          beacon_bssid_found = true;
        }
      }
    }

    if (!matched && advertisedDevice.haveName()) {
      String devName = advertisedDevice.getName().c_str();
      if (devName.startsWith(BEACON_PREFIX) || devName.startsWith("AGV_B")) {
        matched = true;
      }
    }

    if (!matched) return;

    unsigned long now_cb = millis();
    if (last_ble_ms > 0 && (now_cb - last_ble_ms) < 120) return;

    int rssi = advertisedDevice.getRSSI();
    if (ble_rssi_ema == 0.0f || (now_cb - last_ble_ms) > 2500) {
      ble_rssi_ring_count = 0;
      ble_rssi_ring_idx = 0;
      ble_rssi_ema = 0.0f;
    }

    ble_rssi_ring[ble_rssi_ring_idx] = (int8_t)rssi;
    ble_rssi_ring_idx = (ble_rssi_ring_idx + 1) % 7;
    if (ble_rssi_ring_count < 7) ble_rssi_ring_count++;

    uint8_t n = ble_rssi_ring_count;
    int8_t s[7];
    for (uint8_t i = 0; i < n; i++) s[i] = ble_rssi_ring[i];
    for (uint8_t i = 1; i < n; i++) {
      int8_t key = s[i];
      int j = (int)i - 1;
      while (j >= 0 && s[j] > key) {
        s[j + 1] = s[j];
        j--;
      }
      s[j + 1] = key;
    }

    // Lấy vùng 60th-65th percentile để bỏ qua các gói bị suy hao sâu do khung kim loại / đa đường
    float med_rssi = (n >= 3) ? (0.5f * (float)(s[n / 2] + s[(n * 2) / 3])) : (float)s[n / 2];
    if (ble_rssi_ema == 0.0f) {
      ble_rssi_ema = med_rssi;
    } else {
      float delta = constrain(med_rssi - ble_rssi_ema, -3.5f, 4.5f);
      ble_rssi_ema += 0.30f * delta;
    }
    latest_ble_rssi = (int8_t)lroundf(ble_rssi_ema);

    // Mô hình suy hao sóng trong nhà: d(m) = 10 ^ ((TxPower_1m - RSSI) / (10 * n)), n = 2.4
    float dist_m = powf(10.0f, ((float)beacon_tx_power_1m - ble_rssi_ema) / 24.0f);
    if (dist_m < 0.15f) dist_m = 0.15f;
    if (dist_m > 12.0f) dist_m = 12.0f;
    ble_dist_cm = (uint16_t)(dist_m * 100.0f);
    last_ble_ms = now_cb;
  }
};

void onWiFiFtmEvent(arduino_event_id_t event, arduino_event_info_t info) {
  if (event == ARDUINO_EVENT_WIFI_FTM_REPORT) {
    ftm_in_progress = false;
    if (info.wifi_ftm_report.status == FTM_STATUS_SUCCESS) {
      uint32_t d_cm = info.wifi_ftm_report.dist_est;
      if (d_cm > 0 && d_cm < 5000) {
        unsigned long now_ftm = millis();
        if (ftm_dist_cm == 0 || (now_ftm - last_ftm_ms) > 5000) {
          ftm_ring_count = 0;
          ftm_ring_idx = 0;
          ftm_dist_cm = 0;
        }
        ftm_dist_ring[ftm_ring_idx] = (uint16_t)d_cm;
        ftm_ring_idx = (ftm_ring_idx + 1) % 5;
        if (ftm_ring_count < 5) ftm_ring_count++;

        uint8_t fn = ftm_ring_count;
        uint16_t f[5];
        for (uint8_t i = 0; i < fn; i++) f[i] = ftm_dist_ring[i];
        for (uint8_t i = 1; i < fn; i++) {
          uint16_t key = f[i];
          int j = (int)i - 1;
          while (j >= 0 && f[j] > key) {
            f[j + 1] = f[j];
            j--;
          }
          f[j + 1] = key;
        }
        uint16_t med_ftm = f[fn / 2];
        if (ftm_dist_cm == 0) {
          ftm_dist_cm = med_ftm;
        } else {
          ftm_dist_cm = (uint16_t)(0.55f * (float)med_ftm + 0.45f * (float)ftm_dist_cm);
        }
        last_ftm_ms = now_ftm;
        ftm_fail_streak = 0;
      }
    } else {
      if (ftm_fail_streak < 10) ftm_fail_streak++;
    }
#if defined(ESP_IDF_VERSION) && ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
    if (info.wifi_ftm_report.ftm_report_data != nullptr) {
      free(info.wifi_ftm_report.ftm_report_data);
      info.wifi_ftm_report.ftm_report_data = nullptr;
    }
#endif
  }
}

void initBeaconLocator() {
  WiFi.onEvent(onWiFiFtmEvent, ARDUINO_EVENT_WIFI_FTM_REPORT);

  BLEDevice::init("");
  pBeaconBLEScan = BLEDevice::getScan();
  pBeaconBLEScan->setAdvertisedDeviceCallbacks(new AGVBeaconBLECallbacks(), true);
  pBeaconBLEScan->setActiveScan(false); // Passive scan giúp không ảnh hưởng tới Wi-Fi WebSocket
  pBeaconBLEScan->setInterval(120);
  pBeaconBLEScan->setWindow(30);        // 25% BLE / 75% Wi-Fi để điều khiển xe không bị trễ
  Serial.println("[BEACON-LOCATOR] ✅ Đã khởi tạo bộ định vị Wi-Fi FTM (802.11mc) + BLE Beacon!");
}

void triggerWiFiFtmMeasurement() {
  if (ftm_disabled_for_stability || !beacon_bssid_found || ftm_in_progress || ble_scan_running || !ws_connected) return;
  // Chỉ chạy FTM nếu trùng kênh Wi-Fi hiện tại để tránh nhảy kênh làm trễ WebSocket điều khiển
  if (WiFi.channel() != beacon_ftm_channel) return;
  wifi_ftm_initiator_cfg_t ftm_cfg = {};
  memcpy(ftm_cfg.resp_mac, beacon_bssid, 6);
  ftm_cfg.channel = beacon_ftm_channel;
  ftm_cfg.frm_count = 8;
  ftm_cfg.burst_period = 2;
#if defined(ESP_IDF_VERSION) && ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
  ftm_cfg.use_get_report_api = true;
#endif
  if (esp_wifi_ftm_initiate_session(&ftm_cfg) == ESP_OK) {
    ftm_in_progress = true;
  } else {
    if (ftm_fail_streak < 10) ftm_fail_streak++;
  }
}

void serviceBeaconLocator() {
  unsigned long now = millis();

  if (ble_scan_completed) {
    ble_scan_completed = false;
    if (pBeaconBLEScan) {
      pBeaconBLEScan->clearResults();
    }
  }

  // Watchdog: tự phục hồi nếu quét BLE bị kẹt quá 5.5s (do rớt Wi-Fi hoặc mất callback)
  if (ble_scan_running && (now - last_ble_scan_ms >= 5500)) {
    ble_scan_running = false;
    last_ble_scan_done_ms = now;
    if (pBeaconBLEScan) {
      pBeaconBLEScan->stop();
      pBeaconBLEScan->clearResults();
    }
  }

  // 1. Quét BLE nền bất đồng bộ (chỉ chạy khi FTM rảnh để tránh xung đột 2.4GHz)
  bool is_driving = (current_drive_cmd != 'X' && current_drive_cmd != 'G');
  unsigned long ble_rest_ms = is_driving ? 1200UL : 500UL;
  if (pBeaconBLEScan && !ftm_in_progress && !ble_scan_running && (now - last_ble_scan_done_ms >= ble_rest_ms)) {
    last_ble_scan_ms = now;
    ble_scan_running = pBeaconBLEScan->start(1, onBleScanDone, false);
    if (!ble_scan_running) last_ble_scan_done_ms = now;
  }

  // 2. Đo Wi-Fi FTM đồng kênh: chỉ chạy khi đứng yên, BLE rảnh, WebSocket ổn định, cách nhau >= 2.2s
  unsigned long ftm_interval_ms = (ftm_fail_streak >= 3) ? 6000UL : 2200UL;
  if (!ftm_disabled_for_stability && beacon_bssid_found && !ftm_in_progress && !ble_scan_running &&
      ws_connected && secureClient.connected() &&
      current_drive_cmd == 'X' && (now - last_drive_cmd_ms >= 1000) &&
      WiFi.channel() == beacon_ftm_channel &&
      (now - last_ftm_req_ms >= ftm_interval_ms)) {
    last_ftm_req_ms = now;
    triggerWiFiFtmMeasurement();
  }
  if (ftm_in_progress && (now - last_ftm_req_ms > 1500)) {
    esp_wifi_ftm_end_session();
    ftm_in_progress = false;
    if (ftm_fail_streak < 10) ftm_fail_streak++;
  }

  // 3. Ưu tiên Wi-Fi FTM thuần khi đo được; tự lùi về BLE nếu chưa có FTM
  bool prev_in_zone = beacon_in_zone;
  uint8_t prev_src_mode = beacon_src_mode;
  bool ftm_ok = !ftm_disabled_for_stability && (ftm_dist_cm > 0) && (now - last_ftm_ms < 7500);
  bool ble_ok = (ble_dist_cm > 0) && (now - last_ble_ms < 4000);

  if (ftm_ok) {
    beacon_fused_dist_cm = ftm_dist_cm;
    beacon_src_mode = 2; // Wi-Fi FTM thuần (không bị BLE che khung làm nhiễu)
  } else if (ble_ok) {
    beacon_fused_dist_cm = ble_dist_cm;
    beacon_src_mode = 1; // Dự phòng BLE Beacon
  } else {
    beacon_fused_dist_cm = 0;
    beacon_src_mode = 0;
  }

  if (now - last_ftm_diag_ms >= 5000) {
    last_ftm_diag_ms = now;
    s3Printf("[BEACON-STATUS] RouterCh=%d | BeaconCh=%d | BSSID=%d | Mode=%d | FTM=%ucm | BLE=%ucm | GuardOff=%d\n",
             (int)WiFi.channel(), (int)beacon_ftm_channel, beacon_bssid_found ? 1 : 0,
             (int)beacon_src_mode, ftm_dist_cm, ble_dist_cm, ftm_disabled_for_stability ? 1 : 0);
  }

  if (beacon_fused_dist_cm == 0) {
    beacon_in_zone = false;
  } else if (beacon_in_zone) {
    beacon_in_zone = (beacon_fused_dist_cm <= (uint16_t)(beacon_radius_cm + 30));
  } else {
    beacon_in_zone = (beacon_fused_dist_cm <= beacon_radius_cm);
  }
  if (beacon_in_zone != prev_in_zone || ((prev_src_mode == 0) != (beacon_src_mode == 0))) {
    beacon_state_changed = true;
  }
}

void initUltrasonicHCSR05() {
  pinMode(SONAR_TRIG_PIN, OUTPUT);
  digitalWrite(SONAR_TRIG_PIN, LOW);
  pinMode(SONAR_ECHO_PIN, INPUT);
}

uint16_t readUltrasonicMM() {
  digitalWrite(SONAR_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(SONAR_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(SONAR_TRIG_PIN, LOW);

  unsigned long dur = pulseIn(SONAR_ECHO_PIN, HIGH, 12000); // Timeout 12ms (~2m) để phản hồi siêu nhanh
  if (dur == 0) return 0;
  return (uint16_t)((dur * 343UL) / 2000UL);
}

// Phanh cứng TB6612FNG (Short Brake) giúp xe khựng lại ngay lập tức không bị trôi quán tính
void brakeMotorsImmediate() {
  for (int i = 0; i < 4; i++) {
    target_pwm[i] = 0;
    current_pwm[i] = 0;
  }
  digitalWrite(M1_IN1_PIN, HIGH); digitalWrite(M1_IN2_PIN, HIGH); analogWrite(M1_PWM_PIN, 0);
  digitalWrite(M2_IN1_PIN, HIGH); digitalWrite(M2_IN2_PIN, HIGH); analogWrite(M2_PWM_PIN, 0);
  digitalWrite(M3_IN1_PIN, HIGH); digitalWrite(M3_IN2_PIN, HIGH); analogWrite(M3_PWM_PIN, 0);
  digitalWrite(M4_IN1_PIN, HIGH); digitalWrite(M4_IN2_PIN, HIGH); analogWrite(M4_PWM_PIN, 0);
}

void initMotorsTB6612() {
  int pins[] = {
    M1_PWM_PIN, M1_IN1_PIN, M1_IN2_PIN,
    M2_PWM_PIN, M2_IN1_PIN, M2_IN2_PIN,
    M3_PWM_PIN, M3_IN1_PIN, M3_IN2_PIN,
    M4_PWM_PIN, M4_IN1_PIN, M4_IN2_PIN
  };
  for (int i = 0; i < 12; i++) {
    pinMode(pins[i], OUTPUT);
    digitalWrite(pins[i], LOW);
  }
}

// speed: -255..+255 (Dương = Tiến, Âm = Lùi, 0 = Dừng)
void setSingleMotor(int pwmPin, int in1Pin, int in2Pin, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(in1Pin, HIGH);
    digitalWrite(in2Pin, LOW);
    analogWrite(pwmPin, speed);
  } else if (speed < 0) {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, HIGH);
    analogWrite(pwmPin, -speed);
  } else {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, LOW);
    analogWrite(pwmPin, 0);
  }
}

void updateMotorsSoftStart() {
  unsigned long now = millis();
  if (last_ramp_ms != 0 && (now - last_ramp_ms < 15)) return;
  last_ramp_ms = now;

  bool changed = false;
  const int MAX_STEP = 40;
  for (int i = 0; i < 4; i++) {
    int diff = target_pwm[i] - current_pwm[i];
    if (diff == 0) continue;
    changed = true;
    if (abs(diff) <= MAX_STEP) {
      current_pwm[i] = target_pwm[i];
    } else {
      current_pwm[i] += (diff > 0) ? MAX_STEP : -MAX_STEP;
    }
  }
  if (!changed) return;

  setSingleMotor(M1_PWM_PIN, M1_IN1_PIN, M1_IN2_PIN, current_pwm[0]);
  setSingleMotor(M2_PWM_PIN, M2_IN1_PIN, M2_IN2_PIN, current_pwm[1]);
  setSingleMotor(M3_PWM_PIN, M3_IN1_PIN, M3_IN2_PIN, current_pwm[2]);
  setSingleMotor(M4_PWM_PIN, M4_IN1_PIN, M4_IN2_PIN, current_pwm[3]);
}

void setMecanumMotors(int m1, int m2, int m3, int m4) {
  target_pwm[0] = constrain(m1, -255, 255);
  target_pwm[1] = constrain(m2, -255, 255);
  target_pwm[2] = constrain(m3, -255, 255);
  target_pwm[3] = constrain(m4, -255, 255);

  if (target_pwm[0] == 0 && target_pwm[1] == 0 && target_pwm[2] == 0 && target_pwm[3] == 0) {
    for (int i = 0; i < 4; i++) current_pwm[i] = 0;
    setSingleMotor(M1_PWM_PIN, M1_IN1_PIN, M1_IN2_PIN, 0);
    setSingleMotor(M2_PWM_PIN, M2_IN1_PIN, M2_IN2_PIN, 0);
    setSingleMotor(M3_PWM_PIN, M3_IN1_PIN, M3_IN2_PIN, 0);
    setSingleMotor(M4_PWM_PIN, M4_IN1_PIN, M4_IN2_PIN, 0);
    return;
  }

  last_ramp_ms = 0;
  updateMotorsSoftStart();
}

#define BUF_SIZE 1024
uint8_t lidar_buf[BUF_SIZE];
uint8_t ws_pkt_buf[BUF_SIZE + 16];
unsigned long pkt_count = 0;
unsigned long last_heartbeat_ms = 0;
unsigned long last_pin_check_ms = 0;

void s3Printf(const char* format, ...) {
  char buf[256];
  va_list args;
  va_start(args, format);
  vsnprintf(buf, sizeof(buf), format, args);
  va_end(args);

  Serial.print(buf);
  ets_printf("%s", buf);
}

void s3Println(const char* msg) {
  s3Printf("%s\n", msg);
}

void loadWiFiFromFlash() {
  wifiPrefs.begin("agv_wifi", true);
  saved_ssid = wifiPrefs.getString("ssid", "");
  saved_pass = wifiPrefs.getString("pass", "");
  wifiPrefs.end();
  if (saved_ssid.length() > 0) {
    s3Printf("[FLASH-WIFI] Đã đọc Wi-Fi lưu trong bộ nhớ Flash: '%s'\n", saved_ssid.c_str());
  }
}

void saveWiFiToFlash(const String& new_ssid, const String& new_pass) {
  wifiPrefs.begin("agv_wifi", false);
  wifiPrefs.putString("ssid", new_ssid);
  wifiPrefs.putString("pass", new_pass);
  wifiPrefs.end();
  saved_ssid = new_ssid;
  saved_pass = new_pass;
  s3Printf("[FLASH-WIFI] --> ĐÃ LƯU VĨNH VIỄN WIFI MỚI VÀO FLASH: '%s'\n", new_ssid.c_str());
}

// Xóa sạch Wi-Fi trong Flash để trở về mạng mặc định
void clearWiFiFromFlash() {
  wifiPrefs.begin("agv_wifi", false);
  wifiPrefs.clear();
  wifiPrefs.end();
  saved_ssid = "";
  saved_pass = "";
  s3Println("\n[FLASH-WIFI] 🗑️ ĐÃ XÓA SẠCH WIFI TRONG FLASH! TRỞ VỀ MẠNG GỐC (cuong / TP-Link_2726)!");
}

// Bắn lệnh xóa Wi-Fi sang mạch ESP32-CAM còn lại
void syncClearToSiblingESP() {
  s3Printf("\n[PEER-SYNC] 🔄 Đang truyền lệnh XÓA WIFI sang mạch '%s'...\n", peer_ap_name);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  WiFi.begin(peer_ap_name, ap_password);
  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 12) {
    delay(400);
    s3Printf("*");
    tries++;
  }
  s3Println("");
  if (WiFi.status() == WL_CONNECTED) {
    HTTPClient http;
    if (http.begin("http://192.168.4.1/peer_clear")) {
      http.POST("");
      http.end();
      s3Printf("[PEER-SYNC] ✅ Đã báo mạch '%s' cùng XÓA FLASH thành công!\n", peer_ap_name);
    }
  }
  WiFi.disconnect();
  delay(150);
}

void syncWiFiToSiblingESP(const String& ssid_to_send, const String& pass_to_send) {
  s3Printf("\n[PEER-SYNC] 🔄 Đang tự động truyền Wi-Fi '%s' sang mạch '%s'...\n", ssid_to_send.c_str(), peer_ap_name);
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true, true);
  WiFi.config(INADDR_NONE, INADDR_NONE, INADDR_NONE); // Xóa sạch IP/DNS tĩnh cũ để nhận DHCP từ 192.168.4.1
  delay(350);

  bool synced_ok = false;
  for (int attempt = 1; attempt <= 3 && !synced_ok; attempt++) {
    s3Printf("[PEER-SYNC] Vòng %d/3: Đang dò sóng '%s'...\n", attempt, peer_ap_name);
    bool peer_found = false;
    int n = WiFi.scanNetworks();
    for (int i = 0; i < n; i++) {
      if (WiFi.SSID(i) == peer_ap_name) {
        peer_found = true;
        break;
      }
    }
    WiFi.scanDelete();

    if (!peer_found) {
      s3Printf("[PEER-SYNC] Chưa thấy '%s' phát AP, đợi 3 giây thử lại...\n", peer_ap_name);
      delay(3000);
      continue;
    }

    WiFi.begin(peer_ap_name, ap_password);
    int tries = 0;
    while (WiFi.status() != WL_CONNECTED && tries < 20) {
      delay(400);
      s3Printf("*");
      tries++;
    }
    s3Println("");

    if (WiFi.status() == WL_CONNECTED) {
      delay(400); // Đợi DHCP & bảng định tuyến 192.168.4.1 ổn định hoàn toàn
      for (int post_try = 1; post_try <= 2 && !synced_ok; post_try++) {
        WiFiClient peerClient;
        HTTPClient http;
        http.setTimeout(4000);
        if (http.begin(peerClient, "http://192.168.4.1/peer_sync")) {
          http.addHeader("Content-Type", "text/plain");
          String payload = ssid_to_send + "\n" + pass_to_send;
          int code = http.POST(payload);
          if (code == 200) {
            s3Printf("[PEER-SYNC] ✅ ĐÃ ĐỒNG BỘ WI-FI '%s' SANG '%s' THÀNH CÔNG! CẢ 2 MẠCH CÙNG KẾT NỐI!\n",
                     ssid_to_send.c_str(), peer_ap_name);
            synced_ok = true;
          } else {
            s3Printf("[PEER-SYNC] ⚠️ Lần gửi %d tới '%s' trả về HTTP %d\n", post_try, peer_ap_name, code);
          }
          http.end();
        }
        if (!synced_ok) delay(300);
      }
    }
    WiFi.disconnect(true, false);
    delay(250);
  }

  if (!synced_ok) {
    s3Printf("[PEER-SYNC] ℹ️ Không đồng bộ được sang '%s' (mạch kia có thể đang ở mạng khác hoặc chưa bật AP).\n", peer_ap_name);
  }
}

void handlePeerSync() {
  String body = portalServer.arg("plain");
  int nl = body.indexOf('\n');
  if (nl > 0) {
    String s = body.substring(0, nl);
    String p = body.substring(nl + 1);
    s.trim();
    p.trim();
    if (s.length() > 0) {
      s3Printf("\n[PEER-SYNC] 📥 Đã nhận Wi-Fi '%s' từ mạch ESP32-CAM truyền sang!\n", s.c_str());
      saveWiFiToFlash(s, p);
      portalServer.send(200, "text/plain", "OK_SYNCED");
      for (int k = 0; k < 10; k++) {
        portalServer.handleClient();
        delay(50);
      }
      received_from_peer = true;
      portal_saved_new_wifi = true;
      return;
    }
  }
  portalServer.send(400, "text/plain", "BAD_SYNC");
}

void handlePeerClear() {
  s3Println("\n[PEER-SYNC] 📥 Đã nhận lệnh XÓA WIFI từ mạch ESP32-CAM!");
  clearWiFiFromFlash();
  portalServer.send(200, "text/plain", "OK_CLEARED");
  delay(300);
  received_from_peer = true;
  portal_saved_new_wifi = true;
}

void handlePortalRoot() {
  int n = WiFi.scanNetworks();
  String html = "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<title>Cài Đặt Wi-Fi AGV (Đồng Bộ 2 ESP)</title>";
  html += "<style>body{font-family:sans-serif;background:#1e272e;color:#fff;padding:18px;text-align:center;}";
  html += ".box{max-width:380px;margin:auto;background:#2f3640;padding:20px;border-radius:12px;border:2px solid #0fbcf9;}";
  html += "input,button{width:92%;padding:12px;margin:8px 0;border-radius:6px;border:none;font-size:15px;}";
  html += "button{background:#0fbcf9;color:#1e272e;font-weight:bold;cursor:pointer;}";
  html += ".net{background:#1e272e;padding:10px;margin:5px 0;border-radius:6px;cursor:pointer;text-align:left;border:1px solid #485460;}";
  html += "</style></head><body><div class='box'>";
  html += "<h2 style='color:#0fbcf9;margin-top:0;'>🧭 CÀI ĐẶT WI-FI XE AGV</h2>";
  html += "<p style='font-size:13px;color:#0be881;'>✨ Nhập 1 lần tại đây sẽ tự động đồng bộ cho cả <b>ESP32-S3</b> và <b>ESP32-CAM</b>!</p>";

  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    if (s == ap_setup_name || s == peer_ap_name) continue;
    html += "<div class='net' onclick=\"document.getElementById('s').value='" + s + "'\">📶 <b>" + s + "</b> (" + String(WiFi.RSSI(i)) + " dBm)</div>";
  }
  WiFi.scanDelete();

  html += "<form action='/save' method='POST'>";
  html += "<input id='s' name='ssid' placeholder='Tên Wi-Fi (2.4GHz)' required value='" + saved_ssid + "'>";
  html += "<input name='pass' type='text' placeholder='Mật khẩu Wi-Fi'>";
  html += "<button type='submit'>💾 LƯU & ĐỒNG BỘ CẢ 2 ESP32</button>";
  html += "</form>";

  if (saved_ssid.length() > 0) {
    html += "<div style='margin-top:16px;padding-top:12px;border-top:1px dashed #57606f;'>";
    html += "<p style='font-size:12px;color:#ffa801;margin:4px 0;'>Mạng đang lưu trong Flash: <b>" + saved_ssid + "</b></p>";
    html += "<form action='/clear' method='POST' onsubmit='return confirm(\"Xóa mạng đã lưu để 2 ESP quay về Wi-Fi mặc định?\");'>";
    html += "<button type='submit' style='background:#ff3f34;color:white;'>🗑️ XÓA MẠNG ĐÃ LƯU (VỀ MẶC ĐỊNH)</button></form></div>";
  }

  html += "</div></body></html>";
  portalServer.send(200, "text/html", html);
}

void handleCaptiveRedirect() {
  portalServer.sendHeader("Location", "http://192.168.4.1/", true);
  portalServer.send(302, "text/plain", "");
}

void handlePortalSave() {
  String s = portalServer.arg("ssid");
  String p = portalServer.arg("pass");
  s.trim();
  p.trim();
  if (s.length() > 0) {
    saveWiFiToFlash(s, p);
    String resp = "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'></head>";
    resp += "<body style='background:#1e272e;color:#0be881;font-family:sans-serif;text-align:center;padding:40px;'>";
    resp += "<h2>✅ ĐÃ LƯU WI-FI MỚI: " + s + "</h2>";
    resp += "<p>Đang tự động truyền Wi-Fi sang mạch <b>ESP32-CAM</b> và kết nối vào mạng mới...</p></body></html>";
    portalServer.send(200, "text/html", resp);
    delay(800);
    received_from_peer = false;
    portal_saved_new_wifi = true;
  }
}

void handlePortalClear() {
  clearWiFiFromFlash();
  String resp = "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'></head>";
  resp += "<body style='background:#1e272e;color:#ff4757;font-family:sans-serif;text-align:center;padding:40px;'>";
  resp += "<h2>🗑️ ĐÃ XÓA MẠNG ĐÃ LƯU!</h2>";
  resp += "<p>Đang đồng bộ xóa sang <b>ESP32-CAM</b> và kết nối lại mạng mặc định (cuong / TP-Link_2726)...</p></body></html>";
  portalServer.send(200, "text/html", resp);
  delay(800);
  syncClearToSiblingESP();
  received_from_peer = false;
  portal_saved_new_wifi = true;
}

void startSmartWiFiPortal() {
  s3Println("\n=======================================================");
  s3Printf("[AP-PORTAL] Không tìm thấy Wi-Fi quen thuộc! Đang phát Wi-Fi: '%s' (Mật khẩu: '%s')\n", ap_setup_name, ap_password);
  s3Println("[AP-PORTAL] Nhập Wi-Fi 1 lần trên 1 mạch là CẢ 2 ESP CÙNG KẾT NỐI (Được bảo vệ mật khẩu)!");
  s3Println("=======================================================");

  WiFi.mode(WIFI_AP_STA);
  IPAddress apIP(192, 168, 4, 1);
  WiFi.softAPConfig(apIP, apIP, IPAddress(255, 255, 255, 0));
  WiFi.softAP(ap_setup_name, ap_password);

  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
  dnsServer.start(DNS_PORT, "*", apIP);

  portal_saved_new_wifi = false;
  received_from_peer = false;
  portalServer.on("/", HTTP_GET, handlePortalRoot);
  portalServer.on("/save", HTTP_POST, handlePortalSave);
  portalServer.on("/clear", HTTP_POST, handlePortalClear);
  portalServer.on("/peer_sync", HTTP_POST, handlePeerSync);
  portalServer.on("/peer_clear", HTTP_POST, handlePeerClear);
  portalServer.on("/generate_204", HTTP_GET, handlePortalRoot);
  portalServer.on("/gen_204", HTTP_GET, handlePortalRoot);
  portalServer.on("/hotspot-detect.html", HTTP_GET, handlePortalRoot);
  portalServer.on("/connecttest.txt", HTTP_GET, handleCaptiveRedirect);
  portalServer.on("/redirect", HTTP_GET, handlePortalRoot);
  portalServer.onNotFound(handlePortalRoot);
  portalServer.begin();

  unsigned long portal_start = millis();
  while (!portal_saved_new_wifi && (millis() - portal_start < 180000)) {
    dnsServer.processNextRequest();
    portalServer.handleClient();
    delay(5);
  }

  dnsServer.stop();
  portalServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  delay(150);

  if (portal_saved_new_wifi && !received_from_peer && saved_ssid.length() > 0) {
    syncWiFiToSiblingESP(saved_ssid, saved_pass);
  }
}

void enableVietnamWiFiChannels() {
  wifi_country_t cfg = {"VN", 1, 13, 20, WIFI_COUNTRY_POLICY_AUTO};
  esp_wifi_set_country(&cfg);
}

String sanitizeHeaderValue(const String& s) {
  String out = "";
  for (size_t i = 0; i < s.length(); ++i) {
    unsigned char ch = (unsigned char)s[i];
    if (ch >= 0x20 && ch <= 0x7E) {
      out += (char)ch;
    }
  }
  return out;
}

void connectToWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  loadWiFiFromFlash();

  WiFi.mode(WIFI_STA);
  delay(150);
  enableVietnamWiFiChannels();
  WiFi.setSleep(false);
  WiFi.setMinSecurity(WIFI_AUTH_WPA_PSK);

  String chosen_ssid = "";
  String chosen_pass = "";
  String list_ssid = "";
  String list_pass = "";
  bool used_flash = false;

  s3Println("\n[WiFi] Đang quét các mạng Wi-Fi 2.4GHz (kênh 1-13) xung quanh...");
  int n = WiFi.scanNetworks();
  if (n > 0) {
    // Tiện đường quét Wi-Fi: lưu ngay BSSID & Channel của Trạm Định Vị AGV_BEACON để đo Wi-Fi FTM
    for (int i = 0; i < n; ++i) {
      String scanned = WiFi.SSID(i);
      if (scanned.startsWith(BEACON_PREFIX)) {
        uint8_t* bssid = WiFi.BSSID(i);
        if (bssid) {
          memcpy(beacon_bssid, bssid, 6);
          beacon_ftm_channel = (uint8_t)WiFi.channel(i);
          beacon_bssid_found = true;
          s3Printf("   --> [PHÁT HIỆN TRẠM FTM BEACON]: '%s' | Ch: %d | RSSI: %d dBm\n",
                   scanned.c_str(), beacon_ftm_channel, WiFi.RSSI(i));
          break;
        }
      }
    }

    int best_exact_rssi = -999;
    int best_sub_rssi = -999;
    String sub_ssid = "";
    String sub_pass = "";
    for (int i = 0; i < n; ++i) {
      String scanned = WiFi.SSID(i);
      String s_low = scanned;
      s_low.toLowerCase();
      int rssi = WiFi.RSSI(i);
      for (int k = 0; k < KNOWN_WIFI_COUNT; ++k) {
        if (scanned.equalsIgnoreCase(KNOWN_WIFIS[k].ssid) && rssi > best_exact_rssi) {
          best_exact_rssi = rssi;
          list_ssid = scanned;
          list_pass = String(KNOWN_WIFIS[k].pass);
        } else {
          String k_low = String(KNOWN_WIFIS[k].ssid);
          k_low.toLowerCase();
          if (s_low.indexOf(k_low) != -1 && rssi > best_sub_rssi) {
            best_sub_rssi = rssi;
            sub_ssid = scanned;
            sub_pass = String(KNOWN_WIFIS[k].pass);
          }
        }
      }
    }
    if (list_ssid.length() == 0 && sub_ssid.length() > 0) {
      list_ssid = sub_ssid;
      list_pass = sub_pass;
    }

    if (saved_ssid.length() > 0) {
      String sv_low = saved_ssid;
      sv_low.toLowerCase();
      for (int i = 0; i < n; ++i) {
        String scanned = WiFi.SSID(i);
        String s_low = scanned;
        s_low.toLowerCase();
        if (s_low == sv_low || s_low.indexOf(sv_low) != -1) {
          chosen_ssid = scanned;
          chosen_pass = saved_pass;
          used_flash = true;
          s3Printf("   --> [KHỚP WIFI ĐÃ LƯU TRONG FLASH]: '%s' (%d dBm)\n", chosen_ssid.c_str(), WiFi.RSSI(i));
          break;
        }
      }
    }
    if (chosen_ssid.length() == 0 && list_ssid.length() > 0) {
      chosen_ssid = list_ssid;
      chosen_pass = list_pass;
      s3Printf("   --> [TỰ ĐỘNG CHỌN MẠNG TRONG DANH SÁCH]: '%s' (%d dBm)\n", chosen_ssid.c_str(), (best_exact_rssi > -999) ? best_exact_rssi : best_sub_rssi);
    }
  }
  WiFi.scanDelete();

  if (chosen_ssid.length() == 0) {
    startSmartWiFiPortal();
    loadWiFiFromFlash();
    chosen_ssid = (saved_ssid.length() > 0) ? saved_ssid : String(KNOWN_WIFIS[0].ssid);
    chosen_pass = (saved_ssid.length() > 0) ? saved_pass : String(KNOWN_WIFIS[0].pass);
  }

  s3Printf("[WiFi] Đang kết nối tới: '%s' ...\n", chosen_ssid.c_str());
  WiFi.begin(chosen_ssid.c_str(), chosen_pass.c_str());

  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 24) {
    delay(500);
    s3Printf(".");
    tries++;
  }

  if (WiFi.status() != WL_CONNECTED && used_flash && list_ssid.length() > 0 && !list_ssid.equals(chosen_ssid)) {
    s3Printf("\n[WiFi] Mạng Flash '%s' thất bại -> Thử sang '%s' trong danh sách...\n", chosen_ssid.c_str(), list_ssid.c_str());
    WiFi.disconnect();
    delay(150);
    WiFi.begin(list_ssid.c_str(), list_pass.c_str());
    tries = 0;
    while (WiFi.status() != WL_CONNECTED && tries < 24) {
      delay(500);
      s3Printf(".");
      tries++;
    }
  }

  if (WiFi.status() == WL_CONNECTED) {
    IPAddress dns1(8, 8, 8, 8);
    IPAddress dns2(1, 1, 1, 1);
    WiFi.config(WiFi.localIP(), WiFi.gatewayIP(), WiFi.subnetMask(), dns1, dns2);
    s3Printf("\n[WiFi] Đã kết nối thành công! IP của ESP32-S3: %s\n", WiFi.localIP().toString().c_str());
  } else {
    s3Println("\n[WiFi] Kết nối thất bại -> Bật Captive Portal tự bung cửa sổ (AGV_S3_WIFI)...");
    startSmartWiFiPortal();
  }
}

void syncLatestTunnelFromCloud() {
  if (WiFi.status() != WL_CONNECTED) return;
  WiFiClientSecure syncClient;
  syncClient.setInsecure();
  syncClient.setTimeout(5);
  HTTPClient http;
  String url = "https://ntfy.sh/" + String(tunnel_sync_topic) + "/raw?poll=1&since=24h";
  s3Println("[AUTO-SYNC] Đang kiểm tra địa chỉ Đường Hầm mới nhất từ Đám mây...");
  if (http.begin(syncClient, url)) {
    int code = http.GET();
    if (code == 200) {
      String payload = http.getString();
      payload.trim();
      int lastNl = payload.lastIndexOf('\n');
      if (lastNl != -1) {
        payload = payload.substring(lastNl + 1);
        payload.trim();
      }
      if (payload.endsWith(".trycloudflare.com") && payload.length() > 18) {
        if (payload != tunnel_host) {
          tunnel_host = payload;
          s3Printf("[AUTO-SYNC] --> ĐÃ CẬP NHẬT ĐƯỜNG HẦM MỚI: %s\n", tunnel_host.c_str());
        } else {
          s3Printf("[AUTO-SYNC] Đường hầm hiện tại vẫn là mới nhất: %s\n", tunnel_host.c_str());
        }
      }
    }
    http.end();
  }
}

bool tryLidarPinPair(int rx_pin, int motor_pin, long baud) {
  Serial1.end();
  pinMode(motor_pin, OUTPUT);
  digitalWrite(motor_pin, HIGH);
  pinMode(rx_pin, INPUT_PULLUP);
  Serial1.setRxBufferSize(4096);
  int tx_pin = (rx_pin == 17 || motor_pin == 17) ? 18 : 17;
  Serial1.begin(baud, SERIAL_8N1, rx_pin, tx_pin);

  uint8_t start_cmd[] = {0xA5, 0x60};
  Serial1.write(start_cmd, 2);

  unsigned long t0 = millis();
  while (millis() - t0 < 450) {
    if (Serial1.available() >= 16) {
      active_lidar_rx_pin = rx_pin;
      active_lidar_motor_pin = motor_pin;
      lidar_pin_locked = true;
      s3Printf("[LIDAR-LOCKED] --> ĐÃ NHẬN DỮ LIỆU YDLIDAR X2! (RX = GPIO %d, M_EN = GPIO %d, Baud = %ld)\n",
               rx_pin, motor_pin, baud);
      return true;
    }
    delay(10);
  }
  return false;
}

void autoDetectLidarPin() {
  if (lidar_pin_locked) return;

  s3Println("[LIDAR-SCAN] Đang dò tín hiệu UART từ YDLidar X2...");
  // Ưu tiên chân chuẩn trên mạch PCB mới (RX = GPIO 11, M_EN = GPIO 12)
  if (tryLidarPinPair(11, 12, 115200)) return;
  if (tryLidarPinPair(12, 11, 115200)) return;
  if (tryLidarPinPair(11, 12, 128000)) return;
  // Dự phòng chân test breadboard cũ (GPIO 16 / 15)
  if (tryLidarPinPair(16, 15, 115200)) return;
  if (tryLidarPinPair(15, 16, 115200)) return;

  pinMode(12, OUTPUT);
  digitalWrite(12, HIGH);
  Serial1.end();
  Serial1.setRxBufferSize(4096);
  Serial1.begin(115200, SERIAL_8N1, 11, 17);
  active_lidar_rx_pin = 11;
  active_lidar_motor_pin = 12;
}

void handleControlCommand(char cmd) {
  bool is_same_cmd = (cmd == current_drive_cmd);
  last_drive_cmd_ms = millis();
  bool sonar_blocked = (sonar_danger_streak >= SONAR_CONFIRM_COUNT) && (latest_sonar_mm > 15 && latest_sonar_mm <= SONAR_STOP_MM);

  if (is_same_cmd && cmd != 'X' && cmd != 'G') {
    if ((cmd == 'W' || cmd == '1' || cmd == '2') && sonar_blocked) {
      s3Printf("[SONAR-BRAKE] 🛑 Vật cản trước %u mm (<= 30cm) -> DỪNG NGAY XE!\n", latest_sonar_mm);
      brakeMotorsImmediate();
      current_drive_cmd = 'X';
    }
    return;
  }

  current_drive_cmd = cmd;
  switch (cmd) {
    case 'W':
      if (sonar_blocked) {
        s3Printf("[SONAR-BRAKE] 🛑 Vật cản trước %u mm (<= 30cm) -> DỪNG NGAY XE!\n", latest_sonar_mm);
        brakeMotorsImmediate();
        current_drive_cmd = 'X';
      } else {
        s3Println("[CONTROL] ⬆️ TIẾN LÊN (W)");
        setMecanumMotors(MOTOR_SPEED_PWM, MOTOR_SPEED_PWM, MOTOR_SPEED_PWM, MOTOR_SPEED_PWM);
      }
      break;
    case 'S':
      s3Println("[CONTROL] ⬇️ LÙI LẠI (S)");
      setMecanumMotors(-MOTOR_SPEED_PWM, -MOTOR_SPEED_PWM, -MOTOR_SPEED_PWM, -MOTOR_SPEED_PWM);
      break;
    case 'A':
      s3Println("[CONTROL] ⬅️ XOAY TRÁI (A)");
      setMecanumMotors(-TURN_SPEED_PWM, TURN_SPEED_PWM, -TURN_SPEED_PWM, TURN_SPEED_PWM);
      break;
    case 'D':
      s3Println("[CONTROL] ➡️ XOAY PHẢI (D)");
      setMecanumMotors(TURN_SPEED_PWM, -TURN_SPEED_PWM, TURN_SPEED_PWM, -TURN_SPEED_PWM);
      break;
    case 'Q':
      s3Println("[CONTROL] ↖️ ĐI NGANG TRÁI (Q)");
      setMecanumMotors(-TURN_SPEED_PWM, TURN_SPEED_PWM, TURN_SPEED_PWM, -TURN_SPEED_PWM);
      break;
    case 'E':
      s3Println("[CONTROL] ↗️ ĐI NGANG PHẢI (E)");
      setMecanumMotors(TURN_SPEED_PWM, -TURN_SPEED_PWM, -TURN_SPEED_PWM, TURN_SPEED_PWM);
      break;
    case '1':
      if (sonar_blocked) {
        s3Printf("[SONAR-BRAKE] 🛑 Vật cản trước %u mm (<= 30cm) -> DỪNG NGAY XE!\n", latest_sonar_mm);
        brakeMotorsImmediate();
        current_drive_cmd = 'X';
      } else {
        s3Println("[CONTROL] ↖️ TIẾN CUA TRÁI (W+A)");
        setMecanumMotors(CURVE_INNER_PWM, CURVE_OUTER_PWM, CURVE_INNER_PWM, CURVE_OUTER_PWM);
      }
      break;
    case '2':
      if (sonar_blocked) {
        s3Printf("[SONAR-BRAKE] 🛑 Vật cản trước %u mm (<= 30cm) -> DỪNG NGAY XE!\n", latest_sonar_mm);
        brakeMotorsImmediate();
        current_drive_cmd = 'X';
      } else {
        s3Println("[CONTROL] ↗️ TIẾN CUA PHẢI (W+D)");
        setMecanumMotors(CURVE_OUTER_PWM, CURVE_INNER_PWM, CURVE_OUTER_PWM, CURVE_INNER_PWM);
      }
      break;
    case '3':
      s3Println("[CONTROL] ↙️ LÙI CUA TRÁI (S+A)");
      setMecanumMotors(-CURVE_INNER_PWM, -CURVE_OUTER_PWM, -CURVE_INNER_PWM, -CURVE_OUTER_PWM);
      break;
    case '4':
      s3Println("[CONTROL] ↘️ LÙI CUA PHẢI (S+D)");
      setMecanumMotors(-CURVE_OUTER_PWM, -CURVE_INNER_PWM, -CURVE_OUTER_PWM, -CURVE_INNER_PWM);
      break;
    case 'G':
      s3Println("[CONTROL] 🦾 GẮP HÀNG / PHANH (G)");
      setMecanumMotors(0, 0, 0, 0);
      break;
    case 'X':
      s3Println("[CONTROL] 🛑 DỪNG XE (X)");
      setMecanumMotors(0, 0, 0, 0);
      break;
    default:
      break;
  }
}

bool readWsByteTimeout(uint8_t& outByte, unsigned long timeoutMs = 20) {
  unsigned long t0 = millis();
  while (!secureClient.available()) {
    if (!secureClient.connected() || (millis() - t0 >= timeoutMs)) return false;
    delay(1);
  }
  int v = secureClient.read();
  if (v < 0) return false;
  outByte = (uint8_t)v;
  return true;
}

void processWsTextPayload(const char* payload, uint16_t len) {
  if (len == 0) return;
  if (len == 1) {
    char c = payload[0];
    if (c == 'K') return;
    if (c == 'W' || c == 'A' || c == 'S' || c == 'D' || c == 'Q' || c == 'E' ||
        c == '1' || c == '2' || c == '3' || c == '4' || c == 'G' || c == 'X') {
      handleControlCommand(c);
    }
    return;
  }
  if (payload[0] == '#') {
    String cmdLine = String(payload).substring(1);
    cmdLine.trim();
    s3Printf("[WIFI-OTA] Nhận lệnh từ Server: #%s\n", cmdLine.c_str());
    if (cmdLine.startsWith("WIFI:")) {
      String wp = cmdLine.substring(5);
      if (wp == "CLEAR" || wp.startsWith("CLEAR")) {
        clearWiFiFromFlash();
        s3Println("[WIFI-OTA] Đã nhận lệnh XÓA FLASH từ Dashboard! Đang kết nối lại Wi-Fi mặc định...");
        brakeMotorsImmediate();
        current_drive_cmd = 'X';
        secureClient.stop();
        ws_connected = false;
        WiFi.disconnect(true, false);
        delay(250);
        connectToWiFi();
        return;
      }
      int sep = wp.indexOf('|');
      if (sep != -1) {
        String new_s = wp.substring(0, sep);
        String new_p = wp.substring(sep + 1);
        new_s.trim();
        new_p.trim();
        if (new_s.length() > 0) {
          saveWiFiToFlash(new_s, new_p);
          s3Printf("[WIFI-OTA] Đang chuyển sang Wi-Fi mới '%s'...\n", new_s.c_str());
          brakeMotorsImmediate();
          current_drive_cmd = 'X';
          secureClient.stop();
          ws_connected = false;
          WiFi.disconnect(true, false);
          delay(250);
          connectToWiFi();
          return;
        }
      }
    }
  }
}

void readIncomingServerCommands() {
  while (secureClient.available()) {
    uint8_t b0 = 0, b1 = 0;
    if (!readWsByteTimeout(b0, 20)) break;

    // Nếu không phải WebSocket frame chuẩn (FIN bit 0x80 hoặc continuation), fallback an toàn cho ký tự ASCII thô
    uint8_t opcode = b0 & 0x0F;
    if ((b0 & 0x70) != 0 || opcode > 0x0A) {
      if (b0 == 'W' || b0 == 'A' || b0 == 'S' || b0 == 'D' || b0 == 'Q' || b0 == 'E' ||
          b0 == '1' || b0 == '2' || b0 == '3' || b0 == '4' || b0 == 'G' || b0 == 'X') {
        handleControlCommand((char)b0);
      }
      continue;
    }

    if (!readWsByteTimeout(b1, 20)) break;
    bool masked = (b1 & 0x80) != 0;
    uint64_t payLen = (b1 & 0x7F);
    if (payLen == 126) {
      uint8_t hi = 0, lo = 0;
      if (!readWsByteTimeout(hi, 20) || !readWsByteTimeout(lo, 20)) break;
      payLen = ((uint64_t)hi << 8) | lo;
    } else if (payLen == 127) {
      uint8_t lenBytes[8];
      bool ok = true;
      for (int i = 0; i < 8; i++) {
        if (!readWsByteTimeout(lenBytes[i], 20)) { ok = false; break; }
      }
      if (!ok) break;
      payLen = 0;
      for (int i = 0; i < 8; i++) payLen = (payLen << 8) | lenBytes[i];
    }

    uint8_t maskKey[4] = {0, 0, 0, 0};
    if (masked) {
      bool ok = true;
      for (int i = 0; i < 4; i++) {
        if (!readWsByteTimeout(maskKey[i], 20)) { ok = false; break; }
      }
      if (!ok) break;
    }

    char payloadBuf[161];
    uint16_t storedLen = 0;
    bool readOk = true;
    for (uint64_t i = 0; i < payLen; i++) {
      uint8_t ch = 0;
      if (!readWsByteTimeout(ch, 20)) { readOk = false; break; }
      if (masked) ch ^= maskKey[i % 4];
      if (i < 160) {
        payloadBuf[storedLen++] = (char)ch;
      }
    }
    if (!readOk) break;
    payloadBuf[storedLen] = '\0';

    if (opcode == 0x08) {
      ws_connected = false;
      secureClient.stop();
      return;
    }
    if (opcode == 0x09 || opcode == 0x0A) {
      continue; // Bỏ qua PING / PONG payload để không nhầm với lệnh điều khiển
    }
    if (opcode == 0x01 || opcode == 0x00) {
      processWsTextPayload(payloadBuf, storedLen);
    }
  }
}

bool connectWebSocketTunnel() {
  secureClient.stop();
  secureClient.setInsecure();
  secureClient.setTimeout(6);

  s3Printf("[WSS-LIDAR] Đang mở đường ống tới %s ...\n", tunnel_host.c_str());
  if (!secureClient.connect(tunnel_host.c_str(), 443)) {
    s3Println("[WSS-LIDAR] Chưa kết nối được tới Cloudflare Tunnel! Đang đồng bộ lại...");
    syncLatestTunnelFromCloud();
    return false;
  }
  secureClient.setNoDelay(true);

  String req = "GET /ws/push_lidar HTTP/1.1\r\n";
  req += "Host: " + tunnel_host + "\r\n";
  req += "Upgrade: websocket\r\n";
  req += "Connection: Upgrade\r\n";
  req += "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n";
  req += "Sec-WebSocket-Version: 13\r\n";
  req += "X-AGV-Key: " + String(agv_secret_key) + "\r\n";
  req += "X-WiFi-SSID: " + sanitizeHeaderValue(WiFi.SSID()) + "\r\n\r\n";

  secureClient.print(req);

  unsigned long start = millis();
  while (secureClient.connected() && !secureClient.available()) {
    if (millis() - start > 5000) {
      s3Println("[WSS-LIDAR] Quá thời gian chờ bắt tay WebSocket!");
      secureClient.stop();
      return false;
    }
    delay(5);
  }

  String statusLine = secureClient.readStringUntil('\n');
  statusLine.trim();
  while (secureClient.available()) {
    String line = secureClient.readStringUntil('\n');
    if (line == "\r" || line.length() == 0) break;
  }

  if (statusLine.indexOf("101") != -1) {
    s3Println("[WSS-LIDAR] ĐÃ MỞ ĐƯỜNG ỐNG WEBSOCKET LIDAR 2 CHIỀU THÀNH CÔNG!");
    ws_connected = true;
    return true;
  } else {
    s3Printf("[WSS-LIDAR] Phản hồi từ đường hầm: %s\n", statusLine.c_str());
    syncLatestTunnelFromCloud();
    secureClient.stop();
    ws_connected = false;
    return false;
  }
}

bool sendWebSocketBinaryLidar(const uint8_t* data, size_t len) {
  if (!secureClient.connected()) {
    ws_connected = false;
    return false;
  }

  size_t hdr_len = 0;
  ws_pkt_buf[0] = 0x82;
  if (len <= 125) {
    ws_pkt_buf[1] = 0x80 | (uint8_t)len;
    hdr_len = 2;
  } else {
    ws_pkt_buf[1] = 0x80 | 126;
    ws_pkt_buf[2] = (uint8_t)((len >> 8) & 0xFF);
    ws_pkt_buf[3] = (uint8_t)(len & 0xFF);
    hdr_len = 4;
  }

  ws_pkt_buf[hdr_len]     = 0x00;
  ws_pkt_buf[hdr_len + 1] = 0x00;
  ws_pkt_buf[hdr_len + 2] = 0x00;
  ws_pkt_buf[hdr_len + 3] = 0x00;
  hdr_len += 4;

  memcpy(ws_pkt_buf + hdr_len, data, len);
  size_t total_len = hdr_len + len;

  size_t written = secureClient.write(ws_pkt_buf, total_len);
  if (written != total_len) {
    ws_connected = false;
    secureClient.stop();
    return false;
  }
  return true;
}

const char* getResetReasonStr(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_EXT:      return "EXT_PIN";
    case ESP_RST_SW:       return "SW_RESET";
    case ESP_RST_PANIC:    return "PANIC";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT:      return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT (SUT AP NGUON!)";
    default:               return "OTHER";
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);
  s3Println("\n=== KHỞI ĐỘNG ESP32-S3 + 4 MOTOR TB6612 + HC-SR05 + YDLIDAR X2 + FTM/BLE BEACON ===");
  esp_reset_reason_t rr = esp_reset_reason();
  s3Printf("[BOOT] Lý do khởi động lại gần nhất: %s (%d)\n", getResetReasonStr(rr), (int)rr);

  initMotorsTB6612();
  initUltrasonicHCSR05();
  autoDetectLidarPin();
  connectToWiFi();
  initBeaconLocator();
  syncLatestTunnelFromCloud();
}

void checkFtmStabilityOnDisconnect() {
  if (last_ftm_req_ms > 0 && (millis() - last_ftm_req_ms < 3000) && !ftm_disabled_for_stability) {
    ftm_ws_drop_count++;
    last_ftm_req_ms = 0;
    esp_wifi_ftm_end_session();
    ftm_in_progress = false;
    if (ftm_ws_drop_count >= 2) {
      ftm_disabled_for_stability = true;
      s3Println("[FTM-GUARD] FTM làm ngắt kết nối LiDAR -> Tự tắt FTM và chuyển sang BLE để giữ ổn định LiDAR!");
    }
  }
}

void loop() {
  updateMotorsSoftStart();

  if (WiFi.status() != WL_CONNECTED) {
    brakeMotorsImmediate();
    current_drive_cmd = 'X';
    ws_connected = false;
    checkFtmStabilityOnDisconnect();
    connectToWiFi();
    return;
  }

  if (!ws_connected || !secureClient.connected()) {
    brakeMotorsImmediate();
    current_drive_cmd = 'X';
    checkFtmStabilityOnDisconnect();
    if (!connectWebSocketTunnel()) {
      delay(500);
      return;
    }
  }

  // Đọc ngay lệnh điều khiển xe trước khi xử lý cảm biến/beacon để giảm trễ phản hồi
  readIncomingServerCommands();

  // Cập nhật định vị Trạm Kho Di Động (Wi-Fi FTM + BLE Beacon)
  serviceBeaconLocator();

  // Đọc cảm biến siêu âm HC-SR05 mỗi 40ms + Phanh cứng khi xác nhận 3 lần liên tiếp gặp vật cản <= 30cm
  if (millis() - last_sonar_read_ms >= 40) {
    last_sonar_read_ms = millis();
    uint16_t d_mm = readUltrasonicMM();
    if (d_mm == 0) {
      latest_sonar_mm = 2500;
      sonar_danger_streak = 0;
    } else {
      latest_sonar_mm = d_mm;
      if (d_mm > 15 && d_mm <= SONAR_STOP_MM) {
        if (sonar_danger_streak < 10) sonar_danger_streak++;
      } else {
        sonar_danger_streak = 0;
      }
    }
    if ((current_drive_cmd == 'W' || current_drive_cmd == '1' || current_drive_cmd == '2') && sonar_danger_streak >= SONAR_CONFIRM_COUNT) {
      brakeMotorsImmediate();
      current_drive_cmd = 'X';
      s3Printf("[SONAR-BRAKE] 🛑 PHANH CỨNG KHẨN CẤP! Vật cản trước mặt: %u mm (<= 30cm)\n", latest_sonar_mm);
    }
  }

  // Watchdog an toàn: tự động phanh nếu quá CMD_WATCHDOG_MS không nhận lệnh mới từ Server
  if (current_drive_cmd != 'X' && current_drive_cmd != 'G' && (millis() - last_drive_cmd_ms >= CMD_WATCHDOG_MS)) {
    brakeMotorsImmediate();
    current_drive_cmd = 'X';
    s3Println("[WATCHDOG-BRAKE] ⏱️ Quá hạn giữ lệnh -> Tự phanh dừng xe (X)");
  }

  // Gửi dữ liệu siêu âm 4-byte [0x55, 0xAA, lo, hi] lên Server mỗi 150ms
  if (millis() - last_sonar_send_ms >= 150) {
    last_sonar_send_ms = millis();
    uint8_t us_pkt[4] = {0x55, 0xAA, (uint8_t)(latest_sonar_mm & 0xFF), (uint8_t)((latest_sonar_mm >> 8) & 0xFF)};
    sendWebSocketBinaryLidar(us_pkt, 4);
  }

  // Gửi dữ liệu Trạm Định Vị 8-byte [0x55, 0xBB, ...] khi đổi trạng thái (tối đa 250ms) hoặc nhịp 400ms
  unsigned long beacon_age = millis() - last_beacon_send_ms;
  if ((beacon_state_changed && beacon_age >= 250) || (beacon_age >= 400)) {
    last_beacon_send_ms = millis();
    beacon_state_changed = false;
    uint8_t flags = (beacon_in_zone ? 0x01 : 0x00) | ((beacon_src_mode >= 2) ? 0x02 : 0x00);
    uint8_t rssi_u8 = (latest_ble_rssi < 0) ? (uint8_t)(-latest_ble_rssi) : 0;
    uint8_t beacon_pkt[8] = {
      0x55, 0xBB,
      beacon_zone_id,
      flags,
      (uint8_t)(beacon_fused_dist_cm & 0xFF),
      (uint8_t)((beacon_fused_dist_cm >> 8) & 0xFF),
      rssi_u8,
      beacon_src_mode
    };
    sendWebSocketBinaryLidar(beacon_pkt, 8);
  }

  readIncomingServerCommands();

  int available_bytes = Serial1.available();
  if (available_bytes >= 32) {
    lidar_pin_locked = true;
    int bytes_to_read = min(available_bytes, BUF_SIZE);
    int bytes_read = Serial1.readBytes(lidar_buf, bytes_to_read);

    if (bytes_read > 0) {
      unsigned long t0 = millis();
      if (sendWebSocketBinaryLidar(lidar_buf, bytes_read)) {
        pkt_count++;
        last_heartbeat_ms = millis();
        readIncomingServerCommands();
        if (pkt_count == 1 || pkt_count % 20 == 0) {
          s3Printf("[LIDAR-WSS] Gói #%lu | %d bytes (RX=GPIO %d) | Gửi: %lu ms\n",
                   pkt_count, bytes_read, active_lidar_rx_pin, millis() - t0);
        }
      } else {
        s3Println("[LIDAR-WSS] Đường ống ngắt, đang tự động nối lại...");
      }
    }
  } else {
    if (millis() - last_heartbeat_ms > 1200) {
      uint8_t hb = 0x00;
      sendWebSocketBinaryLidar(&hb, 1);
      last_heartbeat_ms = millis();
      readIncomingServerCommands();
    }
    if (!lidar_pin_locked && millis() - last_pin_check_ms > 6000) {
      last_pin_check_ms = millis();
      if (active_lidar_rx_pin == 11) {
        tryLidarPinPair(12, 11, 115200);
      } else {
        tryLidarPinPair(11, 12, 115200);
      }
    }
    delay(8);
  }
}