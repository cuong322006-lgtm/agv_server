#include <WiFi.h>
#include <WiFiUdp.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Wire.h>
#include <esp_wifi.h>
#include "esp_coexist.h"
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
  //{"superidol",     "333335555555333331"},
  {"cuong",         "3007322006"},  // Hotspot điện thoại
  //{"TP-Link_2726",  "40363455"},    // Wi-Fi cố định
  {"Nha_Co_Mot_Em_Be",       "88888888"},    // Wi-Fi Anh Hoa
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

// ================= 2. TRUYỀN THẲNG UDP LAN SIÊU TỐC (<2ms) & DỰ PHÒNG ĐƯỜNG HẦM =================
String tunnel_host            = "resolve-extends-agreement-imagination.trycloudflare.com";
const char* tunnel_sync_topic = "cuong_agv_tunnel_2026_secret";
const char* agv_secret_key    = "Cuong_AGV_Secret_2026";

#define AGV_UDP_PORT          8889
WiFiUDP fastUdp;
IPAddress laptop_lan_ip(0, 0, 0, 0);
uint16_t laptop_udp_port      = AGV_UDP_PORT;
bool     lan_direct_active    = false;
uint16_t secret_token16       = 0;
uint16_t last_udp_cmd_seq     = 0;
unsigned long last_udp_srv_seen_ms = 0;
unsigned long last_lan_probe_ms    = 0;
unsigned long last_udp_hb_ms       = 0;
unsigned long last_lidar_flush_ms  = 0;
IPAddress hint_lan_ips[4];
int       hint_lan_ip_count   = 0;

uint16_t computeSecretToken16(const char* key) {
  uint32_t h = 2166136261UL;
  while (*key) {
    h ^= (uint8_t)(*key++);
    h *= 16777619UL;
  }
  return (uint16_t)((h ^ (h >> 16)) & 0xFFFF);
}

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

// ================= 4. CẢM BIẾN SIÊU ÂM HC-SR05 (NGẮT PHẦN CỨNG 0ms BLOCK + LỌC MEDIAN 22Hz) =================
#define SONAR_TRIG_PIN   14
#define SONAR_ECHO_PIN   13
#define SONAR_STOP_MM    200  // Tự động phanh dừng ngay lập tức nếu vật cản trước mũi <= 20 cm (200 mm)
#define CMD_WATCHDOG_MS  650  // Tự động phanh nếu quá 650ms không có lệnh mới (chống trôi tức thì khi nhả phím)

uint16_t latest_sonar_mm = 0;
uint16_t sonar_ring[3]   = {0, 0, 0};
uint8_t  sonar_ring_idx  = 0;
uint8_t  sonar_clear_streak = 0;
volatile uint32_t sonar_rise_us      = 0;
volatile uint32_t sonar_pulse_us     = 0;
volatile bool     sonar_sample_ready = false;
volatile bool     sonar_waiting_echo = false;
unsigned long last_sonar_trig_ms = 0;
unsigned long last_sonar_send_ms = 0;
unsigned long last_drive_cmd_ms  = 0;
char current_drive_cmd = 'X';

// ================= 5. ĐỊNH VỊ TRẠM KHO DI ĐỘNG (ĐỒNG KÊNH WI-FI FTM + MICRO-SLICE BLE THỜI GIAN THỰC) =================
const char* BEACON_PREFIX   = "AGV_BEACON";
const char* BEACON_SHORT_PF = "AGV_BZ";
uint8_t  beacon_zone_id        = 1;
uint16_t beacon_radius_cm      = 100;   // Bán kính vùng kho mặc định: 100 cm (1.0m)
int8_t   beacon_tx_power_1m    = -53;   // RSSI tham chiếu tại 1m tương ứng +9dBm (dBm)
uint8_t  beacon_ftm_channel    = 6;
uint8_t  beacon_bssid[6]       = {0};
bool     beacon_bssid_found    = false;

volatile float    ble_rssi_ema       = 0.0f;
volatile int8_t   ble_rssi_ring[3]   = {-70, -70, -70};
volatile uint8_t  ble_rssi_ring_cnt  = 0;
volatile uint16_t ble_dist_cm        = 0;
volatile unsigned long last_ble_ms   = 0;
volatile int8_t   latest_ble_rssi    = 0;

volatile uint16_t ftm_dist_cm        = 0;
volatile int16_t  ftm_bias_cm        = 0;
volatile bool     ftm_bias_locked    = false;
volatile unsigned long last_ftm_ms   = 0;
volatile bool     ftm_in_progress    = false;

uint16_t beacon_fused_dist_cm  = 0;
bool     beacon_in_zone        = false;
uint8_t  beacon_src_mode       = 0;     // 0=Chưa thấy, 1=BLE, 2=FTM, 3=FTM+BLE, 4=ĐÔI TAI 360°
bool     ble_scan_running      = false;
unsigned long last_ble_start_ms = 0;
unsigned long last_ble_done_ms  = 0;
unsigned long last_ftm_req_ms   = 0;
unsigned long last_beacon_send_ms = 0;
BLEScan* pBeaconBLEScan        = nullptr;

// === [MỚI NÂNG CẤP - "TAI TRÁI" ESP32-C3 MINI FULL-DUPLEX 2 CHIỀU CỔNG P2 (GPIO 6 / GPIO 10 @ 460800)] ===
#define C3_P2_PIN_SDA          6
#define C3_P2_PIN_SCL          10
#define C3_LINK_BAUD           460800
int      c3_active_rx_pin      = C3_P2_PIN_SDA;
int      c3_active_tx_pin      = C3_P2_PIN_SCL;
bool     c3_pin_locked         = false;
unsigned long last_c3_swap_ms  = 0;
unsigned long last_c3_uart_ms  = 0;
unsigned long last_c3_seen_ms  = 0;
unsigned long last_s3_ack_tx   = 0;
char     c3_rx_line[128];
uint8_t  c3_rx_pos             = 0;

bool     c3_ear_online         = false;  // C3 Mini đang cắm và truyền UART sống
bool     c3_beacon_seen        = false;  // C3 Mini đang thu được sóng Trạm Kho
float    c3_rssi_ema           = 0.0f;   // Cường độ sóng Tai Trái (0.1 dBm)
int8_t   latest_c3_rssi        = 0;
uint16_t c3_dist_cm            = 0;

Preferences bcalPrefs;
float    beacon_cal_offset_db  = 0.0f;   // Độ lệch hiệu chuẩn (S3_dBm - C3_dBm) tại hướng 0° thẳng mũi xe
bool     beacon_has_dir        = false;
int16_t  beacon_bearing_deg    = 0;      // -180..+180° (0°=Thẳng mũi, Âm=Trái, Dương=Phải, ±180°=Sau lưng)
uint8_t  beacon_dir_sector     = 0;      // 0=Chưa rõ, 1=THẲNG, 2=TRÁI, 3=PHẢI, 4=SAU LƯNG
float    bearing_sin_ema       = 0.0f;
float    bearing_cos_ema       = 1.0f;
bool     bearing_ema_init      = false;
bool     beacon_rear_hemi      = false;
float    motion_ref_best_rssi  = 0.0f;
unsigned long motion_fwd_t0_ms = 0;

uint8_t parseHexNibble(char c) {
  if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
  if (c >= 'A' && c <= 'F') return (uint8_t)(c - 'A' + 10);
  if (c >= 'a' && c <= 'f') return (uint8_t)(c - 'a' + 10);
  return 0;
}

void loadBeaconDirCalibration() {
  bcalPrefs.begin("agv_bcal", true);
  beacon_cal_offset_db = bcalPrefs.getFloat("off_db", 0.0f);
  bcalPrefs.end();
  Serial.printf("[DUAL-EAR] ⚖️ Đã nạp bù lệch 2 tai từ Flash: %.2f dB\n", beacon_cal_offset_db);
}

void saveBeaconDirCalibration(float new_off_db) {
  beacon_cal_offset_db = constrain(new_off_db, -25.0f, 25.0f);
  bcalPrefs.begin("agv_bcal", false);
  bcalPrefs.putFloat("off_db", beacon_cal_offset_db);
  bcalPrefs.end();
  beacon_rear_hemi = false;
  bearing_sin_ema = 0.0f;
  bearing_cos_ema = 1.0f;
  beacon_bearing_deg = 0;
  Serial.printf("[DUAL-EAR] 💾 ĐÃ LƯU HIỆU CHUẨN HƯỚNG 0° VÀO FLASH: offset = %.2f dB!\n", beacon_cal_offset_db);
}

void sendAckToC3LeftEar() {
  if (!c3_pin_locked) return;
  char ack_line[48];
  snprintf(ack_line, sizeof(ack_line), "$S3,ACK,%d,%d,%u\n",
           (int)latest_ble_rssi, (int)beacon_bearing_deg, (unsigned)beacon_fused_dist_cm);
  Serial2.print(ack_line);
}

void initC3LeftEarUART() {
  loadBeaconDirCalibration();
  c3_active_rx_pin = C3_P2_PIN_SDA;
  c3_active_tx_pin = C3_P2_PIN_SCL;
  pinMode(c3_active_rx_pin, INPUT_PULLUP);
  Serial2.setRxBufferSize(1024);
  // Lúc chưa dò xong chỉ bật RX (-1 cho TX) để tuyệt đối không đụng TX-TX nếu người dùng cắm chéo dây!
  Serial2.begin(C3_LINK_BAUD, SERIAL_8N1, c3_active_rx_pin, -1);
  last_c3_swap_ms = millis();
  Serial.printf("[DUAL-EAR] 👂 Đang dò Tai Trái C3 Mini ở tốc độ %d baud trên cổng P2 (GPIO 6 / GPIO 10)...\n",
                C3_LINK_BAUD);
}

void processC3EarLine(char* line) {
  // Định dạng: $C3,seen,zone,rssi_int,rssi_x10,rad_cm,ftm_ch,tx_abs,mac12*CS
  if (line[0] != '$') return;
  char* star = strchr(line, '*');
  if (!star || strlen(star) < 3) return;

  uint8_t rx_cs = (parseHexNibble(star[1]) << 4) | parseHexNibble(star[2]);
  uint8_t calc_cs = 0;
  for (char* p = line + 1; p < star; p++) {
    calc_cs ^= (uint8_t)(*p);
  }
  if (calc_cs != rx_cs) return;
  *star = '\0';

  if (strncmp(line + 1, "C3,", 3) != 0) return;

  // Khóa cứng cặp chân Full-Duplex 2 chiều ngay khi nhận khung hợp lệ đầu tiên!
  if (!c3_pin_locked) {
    c3_pin_locked = true;
    c3_active_tx_pin = (c3_active_rx_pin == C3_P2_PIN_SDA) ? C3_P2_PIN_SCL : C3_P2_PIN_SDA;
    Serial2.end();
    pinMode(c3_active_rx_pin, INPUT_PULLUP);
    Serial2.setRxBufferSize(1024);
    Serial2.begin(C3_LINK_BAUD, SERIAL_8N1, c3_active_rx_pin, c3_active_tx_pin);
    sendAckToC3LeftEar();
    last_s3_ack_tx = millis();
    Serial.printf("[DUAL-EAR] ✅ ĐÃ KHÓA FULL-DUPLEX 2 CHIỀU C3 MINI @ %d baud (RX=GPIO %d, TX=GPIO %d)!\n",
                  C3_LINK_BAUD, c3_active_rx_pin, c3_active_tx_pin);
  }

  unsigned long now = millis();
  last_c3_uart_ms = now;
  c3_ear_online = true;

  int seen = 0, rssi_i = 0, rssi_x10 = 0;
  unsigned int z_id = 1, rad = 100, ch = 6, tx_abs = 53;
  char mac_str[16] = {0};
  int parsed = sscanf(line + 4, "%d,%u,%d,%d,%u,%u,%u,%12s",
                      &seen, &z_id, &rssi_i, &rssi_x10, &rad, &ch, &tx_abs, mac_str);
  if (parsed < 7) return;

  if (seen == 1 && rssi_x10 < 0 && rssi_x10 > -1080) {
    c3_beacon_seen = true;
    last_c3_seen_ms = now;
    c3_rssi_ema = (float)rssi_x10 / 10.0f;
    latest_c3_rssi = (int8_t)constrain(rssi_i, -108, -1);

    if (z_id > 0 && z_id <= 250) beacon_zone_id = (uint8_t)z_id;
    if (rad >= 20 && rad <= 2000) beacon_radius_cm = (uint16_t)rad;
    if (ch >= 1 && ch <= 13) beacon_ftm_channel = (uint8_t)ch;
    if (tx_abs >= 30 && tx_abs <= 85) beacon_tx_power_1m = -(int8_t)tx_abs;

    if (parsed >= 8 && strlen(mac_str) == 12 && strcmp(mac_str, "000000000000") != 0) {
      for (int i = 0; i < 6; i++) {
        beacon_bssid[i] = (parseHexNibble(mac_str[i * 2]) << 4) | parseHexNibble(mac_str[i * 2 + 1]);
      }
      beacon_bssid_found = true;
    }

    // Quy đổi khoảng cách từ Tai Trái (đã cộng bù độ nhạy gốc sang hệ quy chiếu chuẩn S3)
    float c3_equiv_rssi = c3_rssi_ema + beacon_cal_offset_db;
    float d_m = powf(10.0f, ((float)beacon_tx_power_1m - c3_equiv_rssi) / 22.5f);
    d_m = constrain(d_m, 0.10f, 15.0f);
    c3_dist_cm = (uint16_t)(d_m * 100.0f);
  }
}

void pollC3LeftEarUART() {
  while (Serial2.available() > 0) {
    char c = (char)Serial2.read();
    if (c == '$') {
      c3_rx_pos = 0;
      c3_rx_line[c3_rx_pos++] = c;
    } else if (c == '\n' || c == '\r') {
      if (c3_rx_pos > 6) {
        c3_rx_line[c3_rx_pos] = '\0';
        processC3EarLine(c3_rx_line);
      }
      c3_rx_pos = 0;
    } else if (c3_rx_pos > 0 && c3_rx_pos < sizeof(c3_rx_line) - 2) {
      c3_rx_line[c3_rx_pos++] = c;
    }
  }

  unsigned long now = millis();
  if (c3_pin_locked && (now - last_c3_uart_ms > 3500)) {
    c3_pin_locked = false;
    c3_ear_online = false;
    Serial2.end();
    pinMode(c3_active_rx_pin, INPUT_PULLUP);
    Serial2.setRxBufferSize(1024);
    Serial2.begin(C3_LINK_BAUD, SERIAL_8N1, c3_active_rx_pin, -1);
    last_c3_swap_ms = now;
  } else if (c3_ear_online && (now - last_c3_uart_ms > 2200) && !c3_pin_locked) {
    c3_ear_online = false;
  }
  if (c3_beacon_seen && (now - last_c3_seen_ms > 6500)) {
    c3_beacon_seen = false;
  }

  // Định kỳ mỗi 250ms bắn gói phản hồi $S3,ACK,... ngược về chân RX(20) của C3 Mini
  if (c3_pin_locked && (now - last_s3_ack_tx >= 250)) {
    last_s3_ack_tx = now;
    sendAckToC3LeftEar();
  }

  // Tự động đảo chân RX (GPIO 6 <-> GPIO 10) mỗi 1.0 giây nếu chưa khóa dây (TX giữ -1 để tránh chập TX-TX!)
  if (!c3_pin_locked && (now - last_c3_swap_ms >= 1000)) {
    last_c3_swap_ms = now;
    int next_rx = (c3_active_rx_pin == C3_P2_PIN_SDA) ? C3_P2_PIN_SCL : C3_P2_PIN_SDA;
    c3_active_rx_pin = next_rx;
    c3_active_tx_pin = (next_rx == C3_P2_PIN_SDA) ? C3_P2_PIN_SCL : C3_P2_PIN_SDA;
    Serial2.end();
    pinMode(c3_active_rx_pin, INPUT_PULLUP);
    Serial2.setRxBufferSize(1024);
    Serial2.begin(C3_LINK_BAUD, SERIAL_8N1, c3_active_rx_pin, -1);
  }
}

int8_t median3_i8(int8_t a, int8_t b, int8_t c) {
  if (a > b) { int8_t t = a; a = b; b = t; }
  if (b > c) { int8_t t = b; b = c; c = t; }
  if (a > b) { int8_t t = a; a = b; b = t; }
  return b;
}

uint16_t median3_u16(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) { uint16_t t = b; b = c; c = t; }
  if (a > b) { uint16_t t = a; a = b; b = t; }
  return b;
}

void onBleScanDone(BLEScanResults results) {
  ble_scan_running = false;
  last_ble_done_ms = millis();
  if (pBeaconBLEScan) {
    pBeaconBLEScan->clearResults();
  }
}

class AGVBeaconBLECallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) override {
    bool matched = false;
    int rssi = advertisedDevice.getRSSI();

    if (advertisedDevice.haveName()) {
      String devName = advertisedDevice.getName().c_str();
      if (devName.startsWith(BEACON_PREFIX) || devName.startsWith(BEACON_SHORT_PF)) {
        matched = true;
      }
    }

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
      // Gói dự phòng BLE nội bộ 5cm từ C3 Mini ('C','3','E'): chỉ dùng khi dây UART P2 chưa thông!
      if (len >= 8 && ptr[2] == 'C' && ptr[3] == '3' && ptr[4] == 'E') {
        if (!c3_pin_locked) {
          unsigned long now_cb = millis();
          c3_ear_online = true;
          last_c3_uart_ms = now_cb;
          if (ptr[5] == 2 && ptr[7] >= 1 && ptr[7] <= 99) {
            c3_beacon_seen = true;
            last_c3_seen_ms = now_cb;
            c3_rssi_ema = -(float)ptr[7];
            latest_c3_rssi = -(int8_t)ptr[7];
            if (ptr[6] > 0) beacon_zone_id = ptr[6];
            float c3_eq = c3_rssi_ema + beacon_cal_offset_db;
            float dm = powf(10.0f, ((float)beacon_tx_power_1m - c3_eq) / 22.5f);
            dm = constrain(dm, 0.10f, 15.0f);
            c3_dist_cm = (uint16_t)(dm * 100.0f);
          }
        }
        return;
      }
      // Nhận diện chữ ký "AGV" cho cả gói 16-byte mới (không chứa 0x00 + kèm MAC FTM) lẫn gói cũ (kể cả khi bị cắt ở byte 7)!
      if (len >= 6 && ptr[2] == 'A' && ptr[3] == 'G' && ptr[4] == 'V') {
        matched = true;
        beacon_zone_id = ptr[5];
        if (len >= 16 && (ptr[9] & 0x80) != 0) {
          // Chuẩn 16-byte mới: không bao giờ bị cắt 0x00 + nạp trực tiếp MAC của SoftAP FTM!
          beacon_radius_cm   = (uint16_t)ptr[6] * 5U;
          beacon_ftm_channel = ptr[7];
          beacon_tx_power_1m = -(int8_t)ptr[8];
          uint8_t zmask = ptr[9];
          for (int i = 0; i < 6; i++) {
            beacon_bssid[i] = (zmask & (1 << i)) ? 0x00 : ptr[10 + i];
          }
          beacon_bssid_found = true;
        } else if (len >= 10) {
          beacon_radius_cm   = (uint16_t)(ptr[6] | ((uint16_t)ptr[7] << 8));
          beacon_ftm_channel = ptr[8];
          beacon_tx_power_1m = -(int8_t)ptr[9];
        } else if (len >= 7 && ptr[6] > 0) {
          beacon_radius_cm   = (uint16_t)ptr[6];
        }
      }
    }

    if (!matched || rssi >= 0 || rssi < -98) return;

    latest_ble_rssi = (int8_t)rssi;
    uint8_t slot = ble_rssi_ring_cnt % 3;
    ble_rssi_ring[slot] = (int8_t)rssi;
    ble_rssi_ring_cnt++;

    float rssi_clean = (ble_rssi_ring_cnt >= 3)
      ? (float)median3_i8(ble_rssi_ring[0], ble_rssi_ring[1], ble_rssi_ring[2])
      : (float)rssi;

    if (ble_rssi_ema == 0.0f) {
      ble_rssi_ema = rssi_clean;
    } else {
      // Bộ lọc thích nghi: Khi xe đang tiến/lùi nhanh (RSSI biến thiên >= 4dB) -> bám tốc độ cao 72%!
      float alpha = (fabsf(rssi_clean - ble_rssi_ema) >= 4.0f) ? 0.72f : 0.45f;
      ble_rssi_ema = alpha * rssi_clean + (1.0f - alpha) * ble_rssi_ema;
    }

    // Mô hình suy hao sóng thực tế trong nhà (n = 2.25) cho dải 0.15m .. 10m
    float dist_m = powf(10.0f, ((float)beacon_tx_power_1m - ble_rssi_ema) / 22.5f);
    if (dist_m < 0.10f) dist_m = 0.10f;
    if (dist_m > 15.0f) dist_m = 15.0f;
    ble_dist_cm = (uint16_t)(dist_m * 100.0f);
    last_ble_ms = millis();
  }
};

void onWiFiFtmEvent(arduino_event_id_t event, arduino_event_info_t info) {
  if (event == ARDUINO_EVENT_WIFI_FTM_REPORT) {
    ftm_in_progress = false;
    if (info.wifi_ftm_report.status == FTM_STATUS_SUCCESS) {
      int32_t raw_cm = (int32_t)info.wifi_ftm_report.dist_est;
      if (raw_cm >= 0 && raw_cm < 5000) {
        // Tự động hiệu chuẩn độ lệch phần cứng FTM trong nhà khi xe ở gần trạm (BLE <= 85cm)
        if (ble_dist_cm > 0 && ble_dist_cm <= 85 && (millis() - last_ble_ms < 1500)) {
          int16_t err = (int16_t)(raw_cm - (int32_t)ble_dist_cm);
          if (err > 40) {
            ftm_bias_cm = ftm_bias_locked ? (int16_t)(0.6f * err + 0.4f * ftm_bias_cm) : err;
            ftm_bias_locked = true;
          }
        }
        int32_t corr_cm = raw_cm - (ftm_bias_locked ? ftm_bias_cm : 0);
        if (corr_cm < 12) corr_cm = 12;
        if (ftm_dist_cm == 0) {
          ftm_dist_cm = (uint16_t)corr_cm;
        } else {
          ftm_dist_cm = (uint16_t)(0.68f * corr_cm + 0.32f * ftm_dist_cm);
        }
        last_ftm_ms = millis();
      }
    }
  }
}

void initBeaconLocator() {
  // Bật cân bằng phần cứng Anten 2.4GHz để Wi-Fi UDP tốc độ cao KHÔNG chiếm mất cửa sổ thu BLE!
  esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);
  WiFi.onEvent(onWiFiFtmEvent, ARDUINO_EVENT_WIFI_FTM_REPORT);

  BLEDevice::init("");
  pBeaconBLEScan = BLEDevice::getScan();
  pBeaconBLEScan->setAdvertisedDeviceCallbacks(new AGVBeaconBLECallbacks(), true);
  pBeaconBLEScan->setActiveScan(false);
  // Chu kỳ 60ms (96*0.625), cửa sổ nghe 15ms (24*0.625 = 25% BLE / 75% Wi-Fi): bắt dính 100% gói BLE mà UDP vẫn < 2-3ms!
  pBeaconBLEScan->setInterval(96);
  pBeaconBLEScan->setWindow(24);
  Serial.println("[BEACON-LOCATOR] ✅ Đã bật Beacon Coex-Balanced (15ms/60ms + Auto-MAC FTM)!");
}

void triggerWiFiFtmMeasurement() {
  if (!beacon_bssid_found || ftm_in_progress) return;
  int cur_wifi_ch = WiFi.channel();
  // QUAN TRỌNG: Chỉ đo FTM khi Trạm Beacon ở CÙNG KÊNH với Router Wi-Fi hiện tại -> 0ms nhảy kênh, không bao giờ khựng Lidar!
  if (cur_wifi_ch <= 0 || beacon_ftm_channel != (uint8_t)cur_wifi_ch) return;

  wifi_ftm_initiator_cfg_t ftm_cfg = {};
  memcpy(ftm_cfg.resp_mac, beacon_bssid, 6);
  ftm_cfg.channel = beacon_ftm_channel;
  ftm_cfg.frm_count = 4;      // Gói ngắn 4 khung (~12ms) siêu gọn
  ftm_cfg.burst_period = 2;
  if (esp_wifi_ftm_initiate_session(&ftm_cfg) == ESP_OK) {
    ftm_in_progress = true;
  }
}

void serviceBeaconLocator() {
  unsigned long now = millis();

  // Watchdog chống treo BLE Stack: nếu quá 3.8s mà callback onBleScanDone chưa trả về -> tự reset phiên quét!
  if (pBeaconBLEScan && ble_scan_running && (now - last_ble_start_ms > 3800)) {
    pBeaconBLEScan->stop();
    pBeaconBLEScan->clearResults();
    ble_scan_running = false;
    last_ble_done_ms = now;
  }

  // 1. Quét BLE nền liên tục theo chu kỳ dài 3 giây (nghỉ đúng 50ms để xóa cache RAM) -> không có khoảng mù!
  if (pBeaconBLEScan && !ble_scan_running && (now - last_ble_done_ms >= 50)) {
    last_ble_start_ms = now;
    last_ble_done_ms = now;
    ble_scan_running = pBeaconBLEScan->start(3, onBleScanDone, false);
  }

  // 2. Đo Wi-Fi FTM đồng kênh mỗi 1.2 giây (chỉ khi cùng kênh Wi-Fi -> không gây trễ mạng!)
  if (beacon_bssid_found && !ftm_in_progress && (now - last_ftm_req_ms >= 1200)) {
    last_ftm_req_ms = now;
    triggerWiFiFtmMeasurement();
  }
  if (ftm_in_progress && (now - last_ftm_req_ms > 900)) {
    ftm_in_progress = false;
  }

  // 3. Hợp nhất ĐÔI TAI ĐỊNH HƯỚNG 360° (Tai Trái C3 Mini + Tai Phải ESP32-S3 + Đồng Kênh FTM)
  pollC3LeftEarUART();
  now = millis();

  uint16_t s3_d_cm     = ble_dist_cm;
  float    s3_rssi_val = ble_rssi_ema;
  uint16_t ftm_d_cm    = ftm_dist_cm;

  bool s3_ble_ok = (s3_d_cm > 0) && (now - last_ble_ms < 6500);
  bool c3_ble_ok = c3_ear_online && c3_beacon_seen && (c3_dist_cm > 0) && (now - last_c3_seen_ms < 6500);
  bool ftm_ok    = (ftm_d_cm > 0) && (now - last_ftm_ms < 8500);

  // Lấy khoảng cách từ tai KHÔNG bị vách giấy bạc che khuất (tai có sóng thẳng mạnh hơn -> chuẩn xác tuyệt đối!)
  uint16_t best_ble_cm = 0;
  bool any_ble_ok = (s3_ble_ok || c3_ble_ok);
  if (s3_ble_ok && c3_ble_ok) {
    best_ble_cm = (s3_d_cm < c3_dist_cm) ? s3_d_cm : c3_dist_cm;
  } else if (c3_ble_ok) {
    best_ble_cm = c3_dist_cm;
  } else if (s3_ble_ok) {
    best_ble_cm = s3_d_cm;
  }

  // Phát hiện bán cầu SAU LƯNG (180°):
  // (a) Khi cả 2 tai đều bị vách ngang sau lưng chắn yếu hẳn so với khoảng cách thật FTM
  // (b) Hoặc khi xe đang tiến thẳng ('W') mà sóng mạnh nhất lại tụt giảm > 2.8 dB
  float cur_best_rssi = -99.0f;
  float c3_adj_rssi   = c3_rssi_ema + beacon_cal_offset_db;
  if (s3_ble_ok && c3_ble_ok) {
    cur_best_rssi = (s3_rssi_val > c3_adj_rssi) ? s3_rssi_val : c3_adj_rssi;
  } else if (s3_ble_ok) {
    cur_best_rssi = s3_rssi_val;
  } else if (c3_ble_ok) {
    cur_best_rssi = c3_adj_rssi;
  }

  if (current_drive_cmd == 'W' && any_ble_ok) {
    if (motion_fwd_t0_ms == 0) {
      motion_fwd_t0_ms = now;
      motion_ref_best_rssi = cur_best_rssi;
    } else if (now - motion_fwd_t0_ms >= 320) {
      float delta_r = cur_best_rssi - motion_ref_best_rssi;
      if (delta_r <= -2.8f) beacon_rear_hemi = true;
      else if (delta_r >= 2.2f) beacon_rear_hemi = false;
      motion_fwd_t0_ms = now;
      motion_ref_best_rssi = cur_best_rssi;
    }
  } else {
    motion_fwd_t0_ms = 0;
  }

  if (ftm_ok && s3_ble_ok && c3_ble_ok) {
    if (best_ble_cm > (uint16_t)(ftm_dist_cm * 1.65f + 45)) {
      beacon_rear_hemi = true;
    } else if (best_ble_cm <= (uint16_t)(ftm_dist_cm * 1.25f + 25)) {
      beacon_rear_hemi = false;
    }
  }

  // Tính góc hướng tương đối (-180°..+180°: 0° = Thẳng mũi xe, Âm = Trái, Dương = Phải)
  if (c3_ear_online && (s3_ble_ok || c3_ble_ok)) {
    float raw_deg = 0.0f;
    if (s3_ble_ok && c3_ble_ok) {
      // diff_db > 0 => S3 (Phải) mạnh hơn => góc Dương (Bên Phải)
      // diff_db < 0 => C3 (Trái) mạnh hơn => góc Âm (Bên Trái)
      float diff_db = (ble_rssi_ema - c3_rssi_ema) - beacon_cal_offset_db;
      float norm_lr = constrain(diff_db / 8.5f, -1.0f, 1.0f);
      raw_deg = asinf(norm_lr) * (180.0f / PI); // -90° .. +90°
      if (beacon_rear_hemi && fabsf(raw_deg) < 65.0f) {
        raw_deg = (raw_deg >= 0.0f) ? (180.0f - raw_deg) : (-180.0f - raw_deg);
      }
    } else if (c3_ble_ok && !s3_ble_ok) {
      // C3 (Tai Trái) nghe rõ còn S3 bị vách giấy bạc che khuất hoàn toàn -> Trạm chắc chắn ở BÊN TRÁI!
      raw_deg = -78.0f;
    } else if (s3_ble_ok && !c3_ble_ok) {
      // S3 (Tai Phải) nghe rõ còn C3 bị vách giấy bạc che khuất hoàn toàn -> Trạm chắc chắn ở BÊN PHẢI!
      raw_deg = 78.0f;
    }

    float rad = raw_deg * (PI / 180.0f);
    if (!bearing_ema_init) {
      bearing_sin_ema = sinf(rad);
      bearing_cos_ema = cosf(rad);
      bearing_ema_init = true;
    } else {
      bearing_sin_ema = 0.48f * sinf(rad) + 0.52f * bearing_sin_ema;
      bearing_cos_ema = 0.48f * cosf(rad) + 0.52f * bearing_cos_ema;
    }
    float smooth_deg = atan2f(bearing_sin_ema, bearing_cos_ema) * (180.0f / PI);
    beacon_bearing_deg = (int16_t)roundf(smooth_deg);
    beacon_has_dir = true;

    if (beacon_bearing_deg >= -18 && beacon_bearing_deg <= 18) {
      beacon_dir_sector = 1; // THẲNG TRƯỚC MẶT
    } else if (beacon_bearing_deg < -18 && beacon_bearing_deg >= -135) {
      beacon_dir_sector = 2; // BÊN TRÁI
    } else if (beacon_bearing_deg > 18 && beacon_bearing_deg <= 135) {
      beacon_dir_sector = 3; // BÊN PHẢI
    } else {
      beacon_dir_sector = 4; // PHÍA SAU LƯNG
    }
  } else {
    beacon_has_dir = false;
    beacon_dir_sector = 0;
  }

  // Hợp nhất khoảng cách cuối cùng
  if (ftm_ok && any_ble_ok) {
    if (best_ble_cm <= 140 && ftm_dist_cm > best_ble_cm + 70) {
      beacon_fused_dist_cm = (uint16_t)(0.25f * ftm_dist_cm + 0.75f * best_ble_cm);
    } else {
      beacon_fused_dist_cm = (uint16_t)(0.55f * ftm_dist_cm + 0.45f * best_ble_cm);
    }
    beacon_src_mode = beacon_has_dir ? 4 : 3;
  } else if (any_ble_ok) {
    beacon_fused_dist_cm = best_ble_cm;
    beacon_src_mode = beacon_has_dir ? 4 : 1;
  } else if (ftm_ok) {
    beacon_fused_dist_cm = ftm_dist_cm;
    beacon_src_mode = 2;
  } else {
    beacon_fused_dist_cm = 0;
    beacon_src_mode = 0;
  }

  beacon_in_zone = (beacon_fused_dist_cm > 0 && beacon_fused_dist_cm <= beacon_radius_cm);
}

void IRAM_ATTR onSonarEchoISR() {
  uint32_t now_us = micros();
  if (digitalRead(SONAR_ECHO_PIN) == HIGH) {
    sonar_rise_us = now_us;
  } else if (sonar_rise_us != 0) {
    uint32_t dt = now_us - sonar_rise_us;
    if (dt >= 90 && dt <= 14500) { // 1.5 cm .. 248 cm
      sonar_pulse_us = dt;
      sonar_sample_ready = true;
    }
    sonar_waiting_echo = false;
    sonar_rise_us = 0;
  }
}

void initUltrasonicHCSR05() {
  pinMode(SONAR_TRIG_PIN, OUTPUT);
  digitalWrite(SONAR_TRIG_PIN, LOW);
  pinMode(SONAR_ECHO_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(SONAR_ECHO_PIN), onSonarEchoISR, CHANGE);
}

void serviceUltrasonicNonBlocking() {
  unsigned long now = millis();

  // 1. Thu thập kết quả từ ngắt phần cứng (0ms làm nghẽn CPU!)
  if (sonar_sample_ready) {
    noInterrupts();
    uint32_t dur = sonar_pulse_us;
    sonar_sample_ready = false;
    interrupts();

    uint16_t d_mm = (uint16_t)((dur * 343UL) / 2000UL);
    if (d_mm >= 18 && d_mm <= 2400) {
      sonar_clear_streak = 0;
      sonar_ring[sonar_ring_idx] = d_mm;
      sonar_ring_idx = (sonar_ring_idx + 1) % 3;
      if (sonar_ring[0] > 0 && sonar_ring[1] > 0 && sonar_ring[2] > 0) {
        latest_sonar_mm = median3_u16(sonar_ring[0], sonar_ring[1], sonar_ring[2]);
      } else {
        latest_sonar_mm = d_mm;
      }
    }
  } else if (sonar_waiting_echo && (now - last_sonar_trig_ms >= 18)) {
    // Quá 18ms (> 3m không có vật cản dội về) -> xóa trạng thái chờ và mở thông bản đồ siêu âm sau 2 nhịp trống!
    sonar_waiting_echo = false;
    sonar_rise_us = 0;
    if (sonar_clear_streak < 10) sonar_clear_streak++;
    if (sonar_clear_streak >= 2) {
      latest_sonar_mm = 0; // Báo rõ >2m không có vật cản (sửa triệt để lỗi kẹt số cũ khi quay ra khoảng trống!)
      sonar_ring[0] = sonar_ring[1] = sonar_ring[2] = 0;
    }
  }

  // 2. Phanh khẩn cấp phần cứng tức thì nếu đang tiến mà khoảng cách <= 20cm (200mm)
  if ((current_drive_cmd == 'W' || current_drive_cmd == '1' || current_drive_cmd == '2') &&
      latest_sonar_mm >= 18 && latest_sonar_mm <= SONAR_STOP_MM) {
    brakeMotorsImmediate();
    current_drive_cmd = 'X';
    s3Printf("[SONAR-BRAKE] 🛑 PHANH CỨNG KHẨN CẤP! Vật cản trước mặt: %u mm (<= 20cm)\n", latest_sonar_mm);
  }

  // 3. Phát xung Trigger 10us mới mỗi 28ms (~35 Hz lấy mẫu)
  if (!sonar_waiting_echo && (now - last_sonar_trig_ms >= 28)) {
    last_sonar_trig_ms = now;
    sonar_waiting_echo = true;
    sonar_rise_us = 0;
    digitalWrite(SONAR_TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(SONAR_TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(SONAR_TRIG_PIN, LOW);
  }
}

// Phanh cứng TB6612FNG (Short Brake) giúp xe khựng lại ngay lập tức không bị trôi quán tính
void brakeMotorsImmediate() {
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

// ================= 6. CÁNH TAY ROBOT 4DOF (LÁI TRỰC TIẾP GPIO 18, 17, 16, 15 - CHỐNG KHỰNG & CHỐNG GỒNG) =================
#define ARM_PIN_BASE      18    // Kênh 0: Đế xoay 180° (GPIO 18)
#define ARM_PIN_SHOULDER  17    // Kênh 1: Khớp Vai 180° (GPIO 17)
#define ARM_PIN_ELBOW     16    // Kênh 2: Khớp Khuỷu 180° (GPIO 16)
#define ARM_PIN_GRIPPER   15    // Kênh 3: Tay kẹp 180° (GPIO 15)
const int ARM_SERVO_PINS[4] = {ARM_PIN_BASE, ARM_PIN_SHOULDER, ARM_PIN_ELBOW, ARM_PIN_GRIPPER};
// Giới hạn góc an toàn cho từng khớp (CH3 Kẹp đã test thực tế: 50° = Mở, 180° = Đóng)
const int ARM_MIN_DEG[4]    = {15, 25, 25, 40};
const int ARM_MAX_DEG[4]    = {165, 155, 155, 180};

Preferences armPrefs;
bool pca9685_ready = true;      // Lái trực tiếp bằng phần cứng LEDC của ESP32-S3
bool arm_calibrated = false;
bool arm_power_active = false;  // Khởi động luôn THẢ LỎNG (không khựng/không giật!)
bool arm_ch_engaged[4] = {false, false, false, false}; // Chỉ cấp xung riêng kênh đang hoạt động
unsigned long arm_ch_idle_ms[4] = {0, 0, 0, 0};        // Đếm thời gian đứng yên để tự ngắt xung chống gồng

// Thông số chuẩn đã test thực tế: ĐÓNG KẸP = 180°, MỞ KẸP = 50°!
int arm_cur[4]   = {30, 115, 75, 180};
int arm_tgt[4]   = {30, 115, 75, 180};
int arm_start[4] = {30, 115, 75, 180}; // Lưu góc xuất phát để tính khởi động mềm Ease-In-Out
// Góc lưu trong Flash ESP32:
int arm_front[4] = {30, 115, 75, 180};
int arm_rear[4]  = {160, 95, 90, 50};
int arm_safe_sh  = 65;   // Góc nâng Vai cao qua đỉnh YDLidar X2
int arm_safe_el  = 95;   // Góc thu Khuỷu gọn khi xoay qua YDLidar X2
int arm_grip_open  = 50;  // Mở kẹp rộng = 50°
int arm_grip_grab  = 135; // Kẹp giữ thùng hàng = 135° (riêng với đóng khít!)
int arm_grip_close = 180; // Đóng khít hoàn toàn = 180°
int arm_left_limit_deg = 25; // Giới hạn an toàn quay sang TRÁI (vùng đỏ trên ảnh) tối đa 25°
bool arm_grip_is_closed = true; // Hiện tại đang để tay kẹp ĐÓNG

unsigned long last_arm_step_ms = 0;
unsigned long arm_ch_last_step_ms[4] = {0, 0, 0, 0};

struct ArmPoseStep { int a[4]; };
ArmPoseStep arm_queue[6];
int arm_q_head = 0, arm_q_tail = 0;

void armWriteDuty(uint8_t ch, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(ARM_SERVO_PINS[ch], duty);
#else
  ledcWrite(ch + 4, duty);
#endif
}

void pcaSetServoAngleRaw(uint8_t ch, int angle_deg) {
  if (ch > 3) return;
  angle_deg = constrain(angle_deg, ARM_MIN_DEG[ch], ARM_MAX_DEG[ch]);
  uint32_t duty = (uint32_t)map(angle_deg, 0, 180, 410, 2048);
  armWriteDuty(ch, duty);
  arm_ch_engaged[ch] = true;
}

void armReleaseChannel(uint8_t ch) {
  if (ch > 3) return;
  armWriteDuty(ch, 0);
  arm_ch_engaged[ch] = false;
  arm_ch_idle_ms[ch] = 0;
}

void armReleaseAllServos() {
  arm_power_active = false;
  arm_q_head = arm_q_tail = 0;
  for (uint8_t ch = 0; ch < 4; ch++) {
    armReleaseChannel(ch);
  }
}

void loadArmCalibrationFromFlash() {
  armPrefs.begin("agv_arm", true);
  arm_calibrated = armPrefs.getBool("cal", false);
  if (arm_calibrated) {
    for (int i = 0; i < 4; i++) {
      arm_front[i] = armPrefs.getInt(("f" + String(i)).c_str(), arm_front[i]);
      arm_rear[i]  = armPrefs.getInt(("r" + String(i)).c_str(), arm_rear[i]);
      arm_cur[i]   = arm_front[i];
      arm_tgt[i]   = arm_front[i];
    }
    arm_safe_sh    = armPrefs.getInt("ssh", arm_safe_sh);
    arm_safe_el    = armPrefs.getInt("sel", arm_safe_el);
    arm_grip_open  = armPrefs.getInt("gopen", arm_grip_open);
    arm_grip_close = armPrefs.getInt("gcls", arm_grip_close);
  }
  armPrefs.end();

  if (arm_calibrated) {
    s3Printf("[ARM-4DOF] ✅ Đã nạp cấu hình góc từ Flash | TRƯỚC:(%d,%d,%d,%d) | SAU:(%d,%d,%d,%d)\n",
             arm_front[0], arm_front[1], arm_front[2], arm_front[3],
             arm_rear[0], arm_rear[1], arm_rear[2], arm_rear[3]);
  } else {
    s3Println("[ARM-4DOF] ℹ️ Chưa có góc lưu trong Flash -> Đang thả lỏng Servo (chờ bạn chỉnh & bấm Lưu trên Web)!");
  }
}

void saveArmCalibrationToFlash() {
  armPrefs.begin("agv_arm", false);
  armPrefs.putBool("cal", true);
  for (int i = 0; i < 4; i++) {
    armPrefs.putInt(("f" + String(i)).c_str(), arm_front[i]);
    armPrefs.putInt(("r" + String(i)).c_str(), arm_rear[i]);
  }
  armPrefs.putInt("ssh", arm_safe_sh);
  armPrefs.putInt("sel", arm_safe_el);
  armPrefs.putInt("gopen", arm_grip_open);
  armPrefs.putInt("gcls", arm_grip_close);
  armPrefs.end();
  arm_calibrated = true;
  s3Printf("[ARM-4DOF] 💾 ĐÃ LƯU GÓC CHUẨN VÀO FLASH ESP32! TRƯỚC:(%d,%d,%d,%d) | SAU:(%d,%d,%d,%d)\n",
           arm_front[0], arm_front[1], arm_front[2], arm_front[3],
           arm_rear[0], arm_rear[1], arm_rear[2], arm_rear[3]);
}

void initArm4DOFPCA9685() {
  for (int ch = 0; ch < 4; ch++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(ARM_SERVO_PINS[ch], 50, 14); // 50Hz, 14-bit
    ledcWrite(ARM_SERVO_PINS[ch], 0);
#else
    ledcSetup(ch + 4, 50, 14);
    ledcAttachPin(ARM_SERVO_PINS[ch], ch + 4);
    ledcWrite(ch + 4, 0);
#endif
  }
  pca9685_ready = true;
  s3Println("[ARM-4DOF] ✅ Đã khởi tạo 4 Servo trực tiếp (GPIO 18:Đế, 17:Vai, 16:Khuỷu, 15:Kẹp)!");

  loadArmCalibrationFromFlash();

  // Giữ thả lỏng 3 khớp Đế/Vai/Khuỷu chống khựng; riêng Tay Kẹp (CH3) đưa về mặc định ĐÓNG 180° rồi ngắt xung!
  armReleaseAllServos();
  arm_cur[3] = arm_tgt[3] = arm_start[3] = arm_grip_close;
  arm_grip_is_closed = true;
  pcaSetServoAngleRaw(3, arm_grip_close);
  delay(600);
  armReleaseChannel(3);
  s3Printf("[ARM-4DOF] ✅ Sẵn sàng! Tay kẹp mặc định ĐÓNG tại %d° (open=%d°, kep=%d°).\n",
           arm_grip_close, arm_grip_open, arm_grip_grab);
}

void armEnqueuePose(int b, int s, int e, int g) {
  int next_tail = (arm_q_tail + 1) % 6;
  if (next_tail == arm_q_head) return;
  arm_queue[arm_q_tail].a[0] = constrain(b, ARM_MIN_DEG[0], ARM_MAX_DEG[0]);
  arm_queue[arm_q_tail].a[1] = constrain(s, ARM_MIN_DEG[1], ARM_MAX_DEG[1]);
  arm_queue[arm_q_tail].a[2] = constrain(e, ARM_MIN_DEG[2], ARM_MAX_DEG[2]);
  arm_queue[arm_q_tail].a[3] = constrain(g, ARM_MIN_DEG[3], ARM_MAX_DEG[3]);
  arm_q_tail = next_tail;
}

void armStartQueuedSequence() {
  arm_power_active = true;
  if (arm_q_head != arm_q_tail) {
    for (int i = 0; i < 4; i++) {
      arm_start[i] = arm_cur[i];
      arm_tgt[i] = arm_queue[arm_q_head].a[i];
      arm_ch_idle_ms[i] = 0;
    }
    arm_q_head = (arm_q_head + 1) % 6;
  }
}

void serviceArm4DOF() {
  if (!pca9685_ready || !arm_power_active) return;
  unsigned long now = millis();

  bool any_moving = false;
  for (int i = 0; i < 4; i++) {
    if (arm_cur[i] != arm_tgt[i]) {
      any_moving = true;
      int done_deg = abs(arm_cur[i] - arm_start[i]);
      int rem_deg  = abs(arm_tgt[i] - arm_cur[i]);
      // Khởi động mềm (5° đầu) & Dừng mềm (5° cuối): chạy chậm 45ms/độ, giữa hành trình 28ms/độ!
      unsigned long step_ms = (done_deg < 5 || rem_deg <= 5) ? 45 : 28;
      if (now - arm_ch_last_step_ms[i] >= step_ms) {
        arm_ch_last_step_ms[i] = now;
        if (arm_cur[i] < arm_tgt[i]) arm_cur[i]++;
        else arm_cur[i]--;
        pcaSetServoAngleRaw(i, arm_cur[i]);
        arm_ch_idle_ms[i] = 0;
      }
    } else if (arm_ch_engaged[i]) {
      // Tự động ngắt xung chống gồng khi đã tới đích:
      // - Tay Kẹp (CH3): ngắt sau 350ms
      // - Đế Xoay (CH0): ngắt sau 500ms
      if (arm_ch_idle_ms[i] == 0) {
        arm_ch_idle_ms[i] = now;
      } else {
        unsigned long hold_limit = (i == 3) ? 350 : ((i == 0) ? 500 : 0);
        if (hold_limit > 0 && (now - arm_ch_idle_ms[i] >= hold_limit)) {
          armReleaseChannel(i);
        }
      }
    }
  }
  // Khi đã tới bước hiện tại và còn bước kế tiếp trong chuỗi -> chuyển sang bước tiếp theo!
  if (!any_moving && arm_q_head != arm_q_tail) {
    for (int i = 0; i < 4; i++) {
      arm_start[i] = arm_cur[i];
      arm_tgt[i] = arm_queue[arm_q_head].a[i];
      arm_ch_idle_ms[i] = 0;
    }
    arm_q_head = (arm_q_head + 1) % 6;
  }
}

// Xác định tự động chiều quay PHẢI (ra sau thùng) & chiều quay TRÁI (giới hạn an toàn) từ 2 góc đã lưu
int getArmRightSign() {
  return (arm_rear[0] >= arm_front[0]) ? 1 : -1;
}

void handleArmCommand(const String& payload) {
  if (!pca9685_ready) {
    s3Println("[ARM-4DOF] ⚠️ PCA9685 chưa sẵn sàng!");
    return;
  }
  if (payload.startsWith("SET|")) {
    int p1 = payload.indexOf('|', 4);
    if (p1 > 0) {
      int ch = payload.substring(4, p1).toInt();
      if (ch >= 0 && ch < 4) {
        int ang = constrain(payload.substring(p1 + 1).toInt(), ARM_MIN_DEG[ch], ARM_MAX_DEG[ch]);
        arm_q_head = arm_q_tail = 0;
        arm_power_active = true;
        arm_ch_idle_ms[ch] = 0;
        arm_start[ch] = arm_cur[ch];
        arm_tgt[ch] = ang;
        if (!arm_ch_engaged[ch]) {
          // Kích hoạt mềm từ góc hiện tại rồi mới tiến từ từ từng độ tới đích
          pcaSetServoAngleRaw(ch, arm_cur[ch]);
        }
        s3Printf("[ARM-4DOF] Chỉnh kênh %d -> %d° (Giới hạn an toàn %d°..%d°)\n",
                 ch, ang, ARM_MIN_DEG[ch], ARM_MAX_DEG[ch]);
      }
    }
  } else if (payload.startsWith("POSE|")) {
    int vals[4] = {arm_cur[0], arm_cur[1], arm_cur[2], arm_cur[3]};
    int start = 5;
    for (int i = 0; i < 4; i++) {
      int sep = payload.indexOf('|', start);
      String tok = (sep == -1) ? payload.substring(start) : payload.substring(start, sep);
      vals[i] = constrain(tok.toInt(), 0, 180);
      if (sep == -1) break;
      start = sep + 1;
    }
    arm_q_head = arm_q_tail = 0;
    arm_power_active = true;
    for (int i = 0; i < 4; i++) arm_tgt[i] = vals[i];
    s3Printf("[ARM-4DOF] Di chuyển tới (%d, %d, %d, %d)\n", vals[0], vals[1], vals[2], vals[3]);
  } else if (payload == "SAVE_FRONT") {
    for (int i = 0; i < 4; i++) arm_front[i] = arm_tgt[i];
    arm_grip_open = arm_front[3];
    // Tính sẵn góc nâng Vai an toàn (cao hơn tư thế trúc xuống ~35° để vượt đỉnh YDLidar X2 bên phải)
    arm_safe_sh = constrain(arm_front[1] - 35, 20, 160);
    saveArmCalibrationToFlash();
  } else if (payload == "SAVE_REAR") {
    for (int i = 0; i < 4; i++) arm_rear[i] = arm_tgt[i];
    saveArmCalibrationToFlash();
  } else if (payload == "SAVE_SAFE_LIFT") {
    arm_safe_sh = arm_tgt[1];
    arm_safe_el = arm_tgt[2];
    saveArmCalibrationToFlash();
  } else if (payload.startsWith("SAVE_GRIP|")) {
    int sep = payload.indexOf('|', 10);
    if (sep > 0) {
      arm_grip_close = constrain(payload.substring(10, sep).toInt(), 0, 180);
      arm_grip_open  = constrain(payload.substring(sep + 1).toInt(), 0, 180);
      saveArmCalibrationToFlash();
    }
  } else if (payload == "RELEASE") {
    armReleaseAllServos();
    s3Println("[ARM-4DOF] 🔓 Đã thả lỏng toàn bộ 4 Servo cánh tay!");
  } else if (payload.startsWith("ACTION|")) {
    String act = payload.substring(7);
    arm_q_head = arm_q_tail = 0;
    int rsign = getArmRightSign();
    if (act == "HOME") {
      // Nhấc cao né YDLidar X2 -> xoay về trước đầu xe -> hạ xuống tư thế chờ
      armEnqueuePose(arm_cur[0], arm_safe_sh, arm_safe_el, arm_cur[3]);
      armEnqueuePose(arm_front[0], arm_safe_sh, arm_safe_el, arm_cur[3]);
      armEnqueuePose(arm_front[0], arm_front[1], arm_front[2], arm_grip_open);
      armStartQueuedSequence();
      s3Println("[ARM-4DOF] 🏠 Về tư thế TRƯỚC ĐẦU XE (có nâng né YDLidar)!");
    } else if (act == "PICK") {
      // Mở kẹp (50°) -> hạ xuống tư thế trước đầu xe -> KẸP HÀNG (135°) -> nhấc cao an toàn
      armEnqueuePose(arm_front[0], arm_front[1], arm_front[2], arm_grip_open);
      armEnqueuePose(arm_front[0], arm_front[1], arm_front[2], arm_grip_grab);
      armEnqueuePose(arm_front[0], arm_safe_sh, arm_safe_el, arm_grip_grab);
      armStartQueuedSequence();
      arm_grip_is_closed = true;
      s3Println("[ARM-4DOF] 🤏 Thực hiện chu trình GẮP HÀNG trước đầu xe!");
    } else if (act == "DROP_REAR") {
      // Quy trình an toàn: Nhấc cao vượt đỉnh YDLidar X2 -> Xoay PHẢI ra sau thùng -> Hạ thả -> Mở kẹp!
      armEnqueuePose(arm_cur[0], arm_safe_sh, arm_safe_el, arm_cur[3]);
      armEnqueuePose(arm_rear[0], arm_safe_sh, arm_safe_el, arm_cur[3]);
      armEnqueuePose(arm_rear[0], arm_rear[1], arm_rear[2], arm_cur[3]);
      armEnqueuePose(arm_rear[0], arm_rear[1], arm_rear[2], arm_grip_open);
      armStartQueuedSequence();
      arm_grip_is_closed = false;
      s3Println("[ARM-4DOF] 🔄 Nâng né YDLidar -> Xoay PHẢI ra SAU THÙNG -> Thả hàng!");
    } else if (act == "LEFT") {
      // Xoay nhẹ sang TRÁI (bên màu đỏ), giới hạn an toàn tối đa 25° so với vị trí trước đầu xe
      int left_ang = constrain(arm_front[0] - rsign * arm_left_limit_deg, 0, 180);
      armEnqueuePose(left_ang, arm_cur[1], arm_cur[2], arm_cur[3]);
      armStartQueuedSequence();
      s3Printf("[ARM-4DOF] ⬅️ Nghiêng sang TRÁI (an toàn %d°)!\n", left_ang);
    } else if (act == "RIGHT") {
      // Xoay sang PHẢI (bên màu xanh) 45° — tự nhấc cao né YDLidar X2!
      int right_ang = constrain(arm_front[0] + rsign * 45, 0, 180);
      armEnqueuePose(arm_cur[0], arm_safe_sh, arm_safe_el, arm_cur[3]);
      armEnqueuePose(right_ang, arm_safe_sh, arm_safe_el, arm_cur[3]);
      armStartQueuedSequence();
      s3Printf("[ARM-4DOF] ➡️ Xoay sang PHẢI (né Lidar -> %d°)!\n", right_ang);
    } else if (act == "GRIP_OPEN") {
      arm_grip_is_closed = false;
      arm_power_active = true;
      arm_start[3] = arm_cur[3];
      arm_tgt[3] = arm_grip_open;
      arm_ch_idle_ms[3] = 0;
      if (!arm_ch_engaged[3]) pcaSetServoAngleRaw(3, arm_cur[3]);
      s3Printf("[ARM-4DOF] 🖐️ MỞ KẸP (CH3 -> %d°)\n", arm_tgt[3]);
    } else if (act == "GRIP_GRAB") {
      arm_grip_is_closed = true;
      arm_power_active = true;
      arm_start[3] = arm_cur[3];
      arm_tgt[3] = arm_grip_grab;
      arm_ch_idle_ms[3] = 0;
      if (!arm_ch_engaged[3]) pcaSetServoAngleRaw(3, arm_cur[3]);
      s3Printf("[ARM-4DOF] 🤏 KẸP HÀNG (CH3 -> %d°)\n", arm_tgt[3]);
    } else if (act == "GRIP_CLOSE") {
      arm_grip_is_closed = true;
      arm_power_active = true;
      arm_start[3] = arm_cur[3];
      arm_tgt[3] = arm_grip_close;
      arm_ch_idle_ms[3] = 0;
      if (!arm_ch_engaged[3]) pcaSetServoAngleRaw(3, arm_cur[3]);
      s3Printf("[ARM-4DOF] ✊ ĐÓNG KHÍT KẸP (CH3 -> %d°)\n", arm_tgt[3]);
    } else if (act == "TOGGLE_GRIP") {
      arm_grip_is_closed = !arm_grip_is_closed;
      arm_power_active = true;
      arm_start[3] = arm_cur[3];
      arm_tgt[3] = arm_grip_is_closed ? arm_grip_grab : arm_grip_open;
      arm_ch_idle_ms[3] = 0;
      if (!arm_ch_engaged[3]) pcaSetServoAngleRaw(3, arm_cur[3]);
      s3Printf("[ARM-4DOF] %s (CH3 -> %d°)\n", arm_grip_is_closed ? "🤏 KẸP HÀNG" : "🖐️ MỞ KẸP", arm_tgt[3]);
    }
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

void setMecanumMotors(int m1, int m2, int m3, int m4) {
  setSingleMotor(M1_PWM_PIN, M1_IN1_PIN, M1_IN2_PIN, m1);
  setSingleMotor(M2_PWM_PIN, M2_IN1_PIN, M2_IN2_PIN, m2);
  setSingleMotor(M3_PWM_PIN, M3_IN1_PIN, M3_IN2_PIN, m3);
  setSingleMotor(M4_PWM_PIN, M4_IN1_PIN, M4_IN2_PIN, m4);
}

WiFiClientSecure secureClient;
bool ws_connected = false;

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
    esp_wifi_set_ps(WIFI_PS_NONE); // Tắt hoàn toàn Modem Sleep phần cứng để phản hồi UDP < 1.5ms!
    fastUdp.stop();
    fastUdp.begin(AGV_UDP_PORT);
    lan_direct_active = false;
    s3Printf("\n[WiFi] Đã kết nối thành công! IP của ESP32-S3: %s (Kênh %d)\n",
             WiFi.localIP().toString().c_str(), WiFi.channel());
  } else {
    s3Println("\n[WiFi] Kết nối thất bại -> Bật Captive Portal tự bung cửa sổ (AGV_S3_WIFI)...");
    startSmartWiFiPortal();
  }
}

void parseHintLanIps(const String& csv) {
  hint_lan_ip_count = 0;
  int start = 0;
  while (start < (int)csv.length() && hint_lan_ip_count < 4) {
    int comma = csv.indexOf(',', start);
    String tok = (comma == -1) ? csv.substring(start) : csv.substring(start, comma);
    tok.trim();
    IPAddress ip;
    if (tok.length() >= 7 && ip.fromString(tok)) {
      hint_lan_ips[hint_lan_ip_count++] = ip;
    }
    if (comma == -1) break;
    start = comma + 1;
  }
}

void syncLatestTunnelFromCloud() {
  if (WiFi.status() != WL_CONNECTED) return;
  WiFiClientSecure syncClient;
  syncClient.setInsecure();
  syncClient.setTimeout(4);
  HTTPClient http;
  String url = "https://ntfy.sh/" + String(tunnel_sync_topic) + "/raw?poll=1&since=24h";
  s3Println("[AUTO-SYNC] Đang đồng bộ IP LAN Laptop & Đường Hầm từ Đám mây...");
  if (http.begin(syncClient, url)) {
    int code = http.GET();
    if (code == 200) {
      String body = http.getString();
      body.trim();
      int pos = body.length();
      bool got_tunnel = false, got_lan = false;
      while (pos > 0 && (!got_tunnel || !got_lan)) {
        int prevNl = body.lastIndexOf('\n', pos - 1);
        String line = (prevNl == -1) ? body.substring(0, pos) : body.substring(prevNl + 1, pos);
        line.trim();
        pos = (prevNl == -1) ? 0 : prevNl;

        if (!got_lan && line.startsWith("LAN:")) {
          parseHintLanIps(line.substring(4));
          got_lan = (hint_lan_ip_count > 0);
          if (got_lan) {
            s3Printf("[AUTO-SYNC] ⚡ Đã nhận gợi ý IP LAN Laptop: %s\n", hint_lan_ips[0].toString().c_str());
          }
        } else if (!got_tunnel && line.endsWith(".trycloudflare.com") && line.length() > 18) {
          got_tunnel = true;
          if (line != tunnel_host) {
            tunnel_host = line;
            s3Printf("[AUTO-SYNC] --> ĐÃ CẬP NHẬT ĐƯỜNG HẦM DỰ PHÒNG: %s\n", tunnel_host.c_str());
          }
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
  // Dùng GPIO 4 làm TX giả cho Serial1 để giải phóng hoàn toàn GPIO 15, 16, 17, 18 cho 4 Servo cánh tay!
  Serial1.begin(baud, SERIAL_8N1, rx_pin, 4);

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

  pinMode(12, OUTPUT);
  digitalWrite(12, HIGH);
  Serial1.end();
  Serial1.setRxBufferSize(4096);
  Serial1.begin(115200, SERIAL_8N1, 11, 4);
  active_lidar_rx_pin = 11;
  active_lidar_motor_pin = 12;
}

void handleControlCommand(char cmd) {
  current_drive_cmd = cmd;
  last_drive_cmd_ms = millis();
  switch (cmd) {
    case 'W':
      if (latest_sonar_mm > 15 && latest_sonar_mm <= SONAR_STOP_MM) {
        s3Printf("[SONAR-BRAKE] 🛑 Vật cản trước %u mm (<= 20cm) -> DỪNG NGAY XE!\n", latest_sonar_mm);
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
      if (latest_sonar_mm > 15 && latest_sonar_mm <= SONAR_STOP_MM) {
        s3Printf("[SONAR-BRAKE] 🛑 Vật cản trước %u mm (<= 30cm) -> DỪNG NGAY XE!\n", latest_sonar_mm);
        brakeMotorsImmediate();
        current_drive_cmd = 'X';
      } else {
        s3Println("[CONTROL] ↖️ TIẾN CUA TRÁI (W+A)");
        setMecanumMotors(CURVE_INNER_PWM, CURVE_OUTER_PWM, CURVE_INNER_PWM, CURVE_OUTER_PWM);
      }
      break;
    case '2':
      if (latest_sonar_mm > 15 && latest_sonar_mm <= SONAR_STOP_MM) {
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
      s3Println("[CONTROL] 🦾 GẮP HÀNG / MỞ KẸP (G)");
      setMecanumMotors(0, 0, 0, 0);
      handleArmCommand("ACTION|TOGGLE_GRIP");
      break;
    case 'X':
      s3Println("[CONTROL] 🛑 DỪNG XE (X)");
      setMecanumMotors(0, 0, 0, 0);
      break;
    default:
      break;
  }
}

void executeSpecialHashCommand(String cmdLine) {
  cmdLine.trim();
  if (cmdLine.startsWith("ARM:")) {
    handleArmCommand(cmdLine.substring(4));
  } else if (cmdLine.startsWith("BCAL:")) {
    String act = cmdLine.substring(5);
    act.trim();
    if (act == "ZERO") {
      if (c3_pin_locked) {
        Serial2.print("$S3,CAL\n");
      }
      if (c3_ear_online && c3_beacon_seen && ble_rssi_ema < 0.0f && c3_rssi_ema < 0.0f) {
        saveBeaconDirCalibration(ble_rssi_ema - c3_rssi_ema);
      } else {
        s3Println("[DUAL-EAR] ⚠️ Chưa đủ sóng cả 2 tai (C3 + S3) để hiệu chuẩn 0°! Hãy đặt Trạm Kho trước mũi xe ~1m.");
      }
    } else if (act == "RESET") {
      if (c3_pin_locked) {
        Serial2.print("$S3,CAL\n");
      }
      saveBeaconDirCalibration(0.0f);
    }
  } else if (cmdLine.startsWith("WIFI:")) {
    String payload = cmdLine.substring(5);
    if (payload == "CLEAR" || payload.startsWith("CLEAR")) {
      clearWiFiFromFlash();
      s3Println("[WIFI-OTA] Đã nhận lệnh XÓA FLASH từ Dashboard! Đang kết nối lại Wi-Fi mặc định...");
      secureClient.stop();
      ws_connected = false;
      lan_direct_active = false;
      WiFi.disconnect();
      delay(200);
      connectToWiFi();
      return;
    }
    int sep = payload.indexOf('|');
    if (sep != -1) {
      String new_s = payload.substring(0, sep);
      String new_p = payload.substring(sep + 1);
      new_s.trim();
      new_p.trim();
      if (new_s.length() > 0) {
        saveWiFiToFlash(new_s, new_p);
        s3Println("[WIFI-OTA] Đang đồng bộ sang ESP32-CAM (nếu đang phát AP) và chuyển sang mạng Wi-Fi mới...");
        secureClient.stop();
        ws_connected = false;
        lan_direct_active = false;
        syncWiFiToSiblingESP(new_s, new_p);
        WiFi.disconnect();
        delay(200);
        connectToWiFi();
        return;
      }
    }
  }
}

void readIncomingServerCommands() {
  while (secureClient.available()) {
    uint8_t c = secureClient.read();
    if (c == 'W' || c == 'A' || c == 'S' || c == 'D' || c == 'Q' || c == 'E' || c == '1' || c == '2' || c == '3' || c == '4' || c == 'G' || c == 'X') {
      handleControlCommand((char)c);
    }
    else if (c == '#') {
      String cmdLine = secureClient.readStringUntil('\n');
      executeSpecialHashCommand(cmdLine);
    }
  }
}

void sendUdpDiscoveryProbe() {
  if (WiFi.status() != WL_CONNECTED) return;
  String disc = "AGV_DISC|S3|" + String(agv_secret_key) + "|" + sanitizeHeaderValue(WiFi.SSID());
  const uint8_t* raw = (const uint8_t*)disc.c_str();
  size_t len = disc.length();

  // 1. Bắn tới Broadcast của Subnet hiện tại (ví dụ 192.168.1.255) & 255.255.255.255
  IPAddress local = WiFi.localIP();
  IPAddress mask  = WiFi.subnetMask();
  IPAddress subBcast((local[0] & mask[0]) | (~mask[0] & 0xFF),
                     (local[1] & mask[1]) | (~mask[1] & 0xFF),
                     (local[2] & mask[2]) | (~mask[2] & 0xFF),
                     (local[3] & mask[3]) | (~mask[3] & 0xFF));
  fastUdp.beginPacket(subBcast, AGV_UDP_PORT);
  fastUdp.write(raw, len);
  fastUdp.endPacket();

  // 2. Bắn thẳng vào Gateway (trúng ngay tức khắc 0.5ms nếu Laptop đang bật Mobile Hotspot!)
  IPAddress gw = WiFi.gatewayIP();
  if (gw[0] != 0) {
    fastUdp.beginPacket(gw, AGV_UDP_PORT);
    fastUdp.write(raw, len);
    fastUdp.endPacket();
  }

  // 3. Bắn thẳng Unicast vào các IP LAN của Laptop đã đồng bộ trên ntfy.sh (xuyên qua cả Router chặn Broadcast!)
  for (int i = 0; i < hint_lan_ip_count; i++) {
    if (hint_lan_ips[i] != gw) {
      fastUdp.beginPacket(hint_lan_ips[i], AGV_UDP_PORT);
      fastUdp.write(raw, len);
      fastUdp.endPacket();
    }
  }
}

void pollIncomingUdpPackets() {
  uint8_t rx[256];
  int pktSize;
  while ((pktSize = fastUdp.parsePacket()) > 0) {
    int n = fastUdp.read(rx, sizeof(rx) - 1);
    if (n <= 0) continue;
    rx[n] = 0;

    // 1. Gói lệnh nhị phân siêu tốc (< 1ms) từ Server: [0xA6, 0x27, tok_lo, tok_hi, seq_lo, seq_hi, ...payload...]
    if (n >= 7 && rx[0] == 0xA6 && rx[1] == 0x27) {
      uint16_t tok = (uint16_t)(rx[2] | ((uint16_t)rx[3] << 8));
      if (tok != secret_token16) continue;

      uint16_t seq = (uint16_t)(rx[4] | ((uint16_t)rx[5] << 8));
      laptop_lan_ip = fastUdp.remoteIP();
      laptop_udp_port = fastUdp.remotePort();
      lan_direct_active = true;
      last_udp_srv_seen_ms = millis();

      // Khử trùng lặp vi mô: chỉ thực thi đúng 1 lần ở gói đầu tiên (1ms), bỏ qua 2 gói bắn bồi chống nhiễu
      if (seq != 0 && seq == last_udp_cmd_seq) continue;
      last_udp_cmd_seq = seq;

      char c = (char)rx[6];
      if (n == 7 && (c == 'W' || c == 'A' || c == 'S' || c == 'D' || c == 'Q' || c == 'E' ||
                     c == '1' || c == '2' || c == '3' || c == '4' || c == 'G' || c == 'X')) {
        handleControlCommand(c);
      } else if (c == '#') {
        String cmdLine = String((const char*)(rx + 7));
        executeSpecialHashCommand(cmdLine);
      }
      continue;
    }

    // 2. Phản hồi bắt tay LAN trực tiếp từ Laptop: "AGV_HERE|<http>|<udp>" hoặc "AGV_SRV|<http>|<udp>|<ips>"
    if (strncmp((const char*)rx, "AGV_HERE|", 9) == 0 || strncmp((const char*)rx, "AGV_SRV|", 8) == 0) {
      IPAddress srvIp = fastUdp.remoteIP();
      bool was_active = lan_direct_active && (laptop_lan_ip == srvIp);
      laptop_lan_ip = srvIp;
      laptop_udp_port = AGV_UDP_PORT;
      lan_direct_active = true;
      last_udp_srv_seen_ms = millis();
      if (ws_connected) {
        // Đóng ngay ống TLS Cloudflare chậm để dồn 100% tài nguyên cho UDP LAN < 2ms!
        secureClient.stop();
        ws_connected = false;
      }
      if (!was_active) {
        s3Printf("\n[UDP-DIRECT] ⚡ ĐÃ KẾT NỐI THẲNG TỚI LAPTOP QUA LAN (%s:%u) — ĐỘ TRỄ < 2ms!\n",
                 laptop_lan_ip.toString().c_str(), laptop_udp_port);
        // Báo danh ngay tên Wi-Fi lên Dashboard
        sendUdpDiscoveryProbe();
      }
    }
  }
}

bool discoverLaptopDirectLAN(unsigned long wait_ms) {
  if (WiFi.status() != WL_CONNECTED) return false;
  sendUdpDiscoveryProbe();
  unsigned long t0 = millis();
  while (millis() - t0 < wait_ms) {
    pollIncomingUdpPackets();
    if (lan_direct_active) return true;
    delay(4);
  }
  return lan_direct_active;
}

bool sendUdpDirectFrame(uint8_t pkt_type, const uint8_t* payload, size_t len) {
  if (!lan_direct_active || len > 1350) return false;
  uint8_t hdr[5] = {
    0xA6, 0x26,
    (uint8_t)(secret_token16 & 0xFF),
    (uint8_t)((secret_token16 >> 8) & 0xFF),
    pkt_type
  };
  if (!fastUdp.beginPacket(laptop_lan_ip, laptop_udp_port)) return false;
  fastUdp.write(hdr, 5);
  if (len > 0 && payload != nullptr) {
    fastUdp.write(payload, len);
  }
  return fastUdp.endPacket() == 1;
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

void setup() {
  Serial.begin(115200);
  delay(600);
  s3Println("\n=== KHỞI ĐỘNG ESP32-S3 (TRUYỀN THẲNG UDP LAN <2ms + YDLIDAR X2 + SONAR 22Hz + BEACON) ===");

  secret_token16 = computeSecretToken16(agv_secret_key);
  initMotorsTB6612();
  initArm4DOFPCA9685();
  initUltrasonicHCSR05();
  initC3LeftEarUART();
  autoDetectLidarPin();
  connectToWiFi();
  initBeaconLocator();

  // Thử bắt tay trực tiếp Laptop qua UDP LAN ngay lập tức (< 180ms) trước khi cần hỏi đám mây!
  if (!discoverLaptopDirectLAN(180)) {
    syncLatestTunnelFromCloud();
    discoverLaptopDirectLAN(220);
  }
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    ws_connected = false;
    lan_direct_active = false;
    connectToWiFi();
    return;
  }

  // 1. Luôn ưu tiên kiểm tra gói lệnh UDP LAN tức thì (< 1ms) ở mọi vòng lặp
  pollIncomingUdpPackets();

  // Kiểm tra sức khỏe đường truyền UDP LAN (nếu quá 6.5s không thấy phản hồi/quảng bá từ Server thì dò lại)
  unsigned long now = millis();
  if (lan_direct_active && (now - last_udp_srv_seen_ms > 6500)) {
    s3Println("[UDP-DIRECT] ⚠️ Mất tín hiệu LAN từ Laptop -> Đang dò lại IP LAN / chuyển dự phòng...");
    lan_direct_active = false;
  }

  if (!lan_direct_active && (now - last_lan_probe_ms >= 2500)) {
    last_lan_probe_ms = now;
    sendUdpDiscoveryProbe();
  }

  // Chỉ mở Cloudflare Tunnel dự phòng khi KHÔNG tìm thấy Laptop trong cùng mạng LAN
  if (!lan_direct_active) {
    if (!ws_connected || !secureClient.connected()) {
      if (!discoverLaptopDirectLAN(150)) {
        if (!connectWebSocketTunnel()) {
          delay(250);
          return;
        }
      }
    }
    if (ws_connected) {
      readIncomingServerCommands();
    }
  }

  // 2. Cập nhật chuyển động mượt Cánh Tay Robot 4DOF
  serviceArm4DOF();

  // 3. Cập nhật định vị Trạm Kho Di Động (Micro-Slice BLE + Đồng Kênh FTM không khựng Wi-Fi)
  serviceBeaconLocator();

  // 4. Cảm biến siêu âm HC-SR05 bằng Ngắt phần cứng (0ms nghẽn CPU + Lọc Median 3 mẫu + Tự xóa khi thoáng >2m)
  serviceUltrasonicNonBlocking();

  // 5. Watchdog an toàn: tự động phanh nếu nhả phím hoặc rớt gói quá 650ms
  now = millis();
  if (current_drive_cmd != 'X' && current_drive_cmd != 'G' && (now - last_drive_cmd_ms >= CMD_WATCHDOG_MS)) {
    brakeMotorsImmediate();
    current_drive_cmd = 'X';
  }

  // 6. Bắn dữ liệu Siêu âm lên Server mỗi 45ms (~22.2 Hz thời gian thực!)
  if (now - last_sonar_send_ms >= 45) {
    last_sonar_send_ms = now;
    if (lan_direct_active) {
      uint8_t us_payload[2] = {(uint8_t)(latest_sonar_mm & 0xFF), (uint8_t)((latest_sonar_mm >> 8) & 0xFF)};
      sendUdpDirectFrame(0x02, us_payload, 2);
    } else if (ws_connected) {
      uint8_t us_pkt[4] = {0x55, 0xAA, (uint8_t)(latest_sonar_mm & 0xFF), (uint8_t)((latest_sonar_mm >> 8) & 0xFF)};
      sendWebSocketBinaryLidar(us_pkt, 4);
    }
  }

  // 7. Bắn dữ liệu Trạm Định Vị Kho + Góc Hướng Đôi Tai 360° lên Server mỗi 100ms (10 Hz!)
  if (now - last_beacon_send_ms >= 100) {
    last_beacon_send_ms = now;
    uint8_t flags = (beacon_in_zone ? 0x01 : 0x00)
                  | ((beacon_src_mode == 2 || beacon_src_mode == 3) ? 0x02 : 0x00)
                  | (c3_ear_online ? 0x04 : 0x00)
                  | (beacon_has_dir ? 0x08 : 0x00);
    uint8_t s3_rssi_u8 = (latest_ble_rssi < 0) ? (uint8_t)(-latest_ble_rssi) : 0;
    uint8_t c3_rssi_u8 = (c3_beacon_seen && latest_c3_rssi < 0) ? (uint8_t)(-latest_c3_rssi) : 0;
    int16_t cal_x10    = (int16_t)roundf(beacon_cal_offset_db * 10.0f);

    uint8_t b_payload[12] = {
      beacon_zone_id,
      flags,
      (uint8_t)(beacon_fused_dist_cm & 0xFF),
      (uint8_t)((beacon_fused_dist_cm >> 8) & 0xFF),
      s3_rssi_u8,
      beacon_src_mode,
      c3_rssi_u8,
      (uint8_t)(beacon_bearing_deg & 0xFF),
      (uint8_t)((beacon_bearing_deg >> 8) & 0xFF),
      beacon_dir_sector,
      (uint8_t)(cal_x10 & 0xFF),
      (uint8_t)((cal_x10 >> 8) & 0xFF)
    };

    if (lan_direct_active) {
      sendUdpDirectFrame(0x03, b_payload, 12);
    } else if (ws_connected) {
      uint8_t beacon_pkt[14];
      beacon_pkt[0] = 0x55;
      beacon_pkt[1] = 0xBB;
      memcpy(beacon_pkt + 2, b_payload, 12);
      sendWebSocketBinaryLidar(beacon_pkt, 14);
    }
  }

  // 8. Gói Heartbeat UDP + duy trì cổng trả lệnh mỗi 1.2s
  if (lan_direct_active && (now - last_udp_hb_ms >= 1200)) {
    last_udp_hb_ms = now;
    String ssidClean = sanitizeHeaderValue(WiFi.SSID());
    sendUdpDirectFrame(0x04, (const uint8_t*)ssidClean.c_str(), ssidClean.length());
    sendUdpDiscoveryProbe();
  }

  // 9. Đẩy luồng YDLidar X2 tốc độ cao (gom cụm 96..512 bytes hoặc xả mỗi 12ms để không trễ 1 tia nào!)
  int available_bytes = Serial1.available();
  if (available_bytes >= 96 || (available_bytes > 0 && (now - last_lidar_flush_ms >= 12))) {
    lidar_pin_locked = true;
    last_lidar_flush_ms = now;
    int max_chunk = lan_direct_active ? 512 : BUF_SIZE;
    int bytes_to_read = min(available_bytes, max_chunk);
    int bytes_read = Serial1.readBytes(lidar_buf, bytes_to_read);

    if (bytes_read > 0) {
      if (lan_direct_active) {
        if (sendUdpDirectFrame(0x01, lidar_buf, bytes_read)) {
          pkt_count++;
          pollIncomingUdpPackets();
          if (pkt_count == 1 || pkt_count % 80 == 0) {
            s3Printf("[UDP-LIDAR] ⚡ Gói #%lu | %dB -> %s:%u (<2ms)\n",
                     pkt_count, bytes_read, laptop_lan_ip.toString().c_str(), laptop_udp_port);
          }
        }
      } else if (ws_connected) {
        unsigned long t0 = millis();
        if (sendWebSocketBinaryLidar(lidar_buf, bytes_read)) {
          pkt_count++;
          last_heartbeat_ms = millis();
          readIncomingServerCommands();
          if (pkt_count == 1 || pkt_count % 30 == 0) {
            s3Printf("[WSS-LIDAR] Gói #%lu | %dB | %lu ms\n", pkt_count, bytes_read, millis() - t0);
          }
        } else {
          s3Println("[WSS-LIDAR] Đường ống ngắt, đang tự động nối lại...");
        }
      }
    }
  } else {
    if (!lan_direct_active && ws_connected && (now - last_heartbeat_ms > 1200)) {
      uint8_t hb = 0x00;
      sendWebSocketBinaryLidar(&hb, 1);
      last_heartbeat_ms = now;
      readIncomingServerCommands();
    }
    if (!lidar_pin_locked && (now - last_pin_check_ms > 6000)) {
      last_pin_check_ms = now;
      if (active_lidar_rx_pin == 11) {
        tryLidarPinPair(12, 11, 115200);
      } else {
        tryLidarPinPair(11, 12, 115200);
      }
    }
    delay(1); // Chỉ nghỉ 1ms (thay vì 8ms cũ) để bắt lệnh điều khiển ở tốc độ 1000Hz!
  }
}