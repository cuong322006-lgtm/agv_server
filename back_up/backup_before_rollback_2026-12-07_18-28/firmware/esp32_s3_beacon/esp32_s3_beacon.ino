/*
 * ============================================================================
 * CODE CHO ESP32-S3 #2: TRẠM ĐỊNH VỊ KHO DI ĐỘNG (WI-FI FTM 802.11mc + BLE BEACON)
 * ============================================================================
 * Nhiệm vụ:
 *  - Đặt ở tâm khu vực thùng hàng (chỉ cần cấp nguồn 5V / sạc dự phòng).
 *  - Tạo vùng kho ảo bán kính 2.0m (200 cm) có thể mang đi bất kỳ đâu để test.
 *  - Phát đồng thời 2 tín hiệu định vị song song:
 *      1. Wi-Fi AP có bật phần cứng FTM Responder (802.11mc Fine Timing Measurement)
 *         -> giúp ESP32-S3 trên xe AGV đo khoảng cách bằng thời gian bay sóng (ToF).
 *      2. BLE Beacon (Bluetooth Low Energy Advertising)
 *         -> phát liên tục ID vùng kho, bán kính 200cm và RSSI chuẩn để AGV đo mượt
 *            mà KHÔNG làm gián đoạn kết nối Wi-Fi WebSocket của AGV!
 *
 * Cấu hình Arduino IDE khi nạp cho ESP32-S3 Định Vị:
 *  - Board: ESP32S3 Dev Module
 *  - Partition Scheme: Default 4MB with spiffs (hoặc Huge APP)
 *  - Không cần gắn thêm bất kỳ linh kiện hay dây nối nào!
 * ============================================================================
 */

#include <WiFi.h>
#include <esp_wifi.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEAdvertising.h>

// ================= CẤU HÌNH TRẠM ĐỊNH VỊ KHO =================
#define ZONE_ID            1                 // ID vùng kho (1 = Khu A, 2 = Khu B...)
#define ZONE_RADIUS_CM     200               // Bán kính vùng kho: 200 cm (2.0 mét)
#define BEACON_NAME        "AGV_BEACON_Z1"   // Tên SoftAP FTM
#define BEACON_BLE_NAME    "AGV_B1"          // Tên BLE ngắn (giữ tổng gói <= 29/31 byte)
#define BEACON_WIFI_PASS   "12345678"        // Mật khẩu AP FTM (tối thiểu 8 ký tự)
#define BEACON_WIFI_CH     6                 // Kênh Wi-Fi 2.4GHz dự phòng (1, 6 hoặc 11)
#define BLE_TX_POWER_1M    -59               // Cường độ RSSI tham chiếu tại khoảng cách 1m (dBm)

const char* TARGET_ROUTER_SSIDS[] = {"superidol", "cuong", "TP-Link_2726"};
const int TARGET_ROUTER_COUNT = sizeof(TARGET_ROUTER_SSIDS) / sizeof(TARGET_ROUTER_SSIDS[0]);
uint8_t active_ftm_channel = BEACON_WIFI_CH;
uint8_t beacon_ap_mac[6]   = {0};
unsigned long last_log_ms = 0;

void enableVietnamWiFiChannels() {
  wifi_country_t cfg = {"VN", 1, 13, 20, WIFI_COUNTRY_POLICY_AUTO};
  esp_wifi_set_country(&cfg);
}

void detectRouterChannel() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(80);
  enableVietnamWiFiChannels();

  Serial.println("[FTM-SYNC] Đang quét tìm kênh Wi-Fi 2.4GHz của Router xe AGV...");
  int n = WiFi.scanNetworks();
  int best_target_rssi = -999;
  int best_target_ch   = 0;
  String best_target_ssid = "";

  int best_any_rssi = -999;
  int best_any_ch   = 0;
  String best_any_ssid = "";

  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    int rssi = WiFi.RSSI(i);
    int ch   = WiFi.channel(i);
    if (ch < 1 || ch > 13 || s.startsWith("AGV_")) continue;

    if (rssi > best_any_rssi) {
      best_any_rssi = rssi;
      best_any_ch   = ch;
      best_any_ssid = s;
    }

    String s_low = s;
    s_low.toLowerCase();
    for (int k = 0; k < TARGET_ROUTER_COUNT; k++) {
      String t_low = String(TARGET_ROUTER_SSIDS[k]);
      t_low.toLowerCase();
      if ((s.equalsIgnoreCase(TARGET_ROUTER_SSIDS[k]) || s_low.indexOf(t_low) != -1) && rssi > best_target_rssi) {
        best_target_rssi = rssi;
        best_target_ch   = ch;
        best_target_ssid = s;
      }
    }
  }
  WiFi.scanDelete();

  if (best_target_ch >= 1 && best_target_ch <= 13) {
    active_ftm_channel = (uint8_t)best_target_ch;
    Serial.printf("[FTM-SYNC] ✅ Khớp Router '%s' (%d dBm) -> Đồng bộ FTM sang kênh %d!\n",
                  best_target_ssid.c_str(), best_target_rssi, active_ftm_channel);
  } else if (best_any_ch >= 1 && best_any_ch <= 13) {
    active_ftm_channel = (uint8_t)best_any_ch;
    Serial.printf("[FTM-SYNC] ℹ️ Không thấy Router quen, tạm chọn AP mạnh nhất '%s' (%d dBm) -> Kênh %d\n",
                  best_any_ssid.c_str(), best_any_rssi, active_ftm_channel);
  } else {
    active_ftm_channel = BEACON_WIFI_CH;
    Serial.printf("[FTM-SYNC] ⚠️ Không quét được AP, giữ kênh mặc định %d\n", active_ftm_channel);
  }
}

void startWiFiFTMResponder() {
  detectRouterChannel();

  WiFi.mode(WIFI_AP);
  delay(100);
  enableVietnamWiFiChannels();

  // Khởi tạo SoftAP đúng kênh của Router để xe AGV đo FTM trực tiếp không cần nhảy kênh
  bool ok = WiFi.softAP(BEACON_NAME, BEACON_WIFI_PASS, active_ftm_channel, 0, 4);
  if (!ok) {
    Serial.println("[FTM-AP] ❌ Lỗi khởi tạo SoftAP!");
    return;
  }
  esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);
  // Hạ công suất phát Wi-Fi SoftAP xuống 11 dBm để giảm nhiễu chéo 2.4GHz sang mạch AGV
  WiFi.setTxPower(WIFI_POWER_11dBm);

  // Bật cờ phần cứng Wi-Fi FTM Responder (802.11mc) trực tiếp qua ESP-IDF API
  // Tương thích cả Arduino-ESP32 Core 2.x và Core 3.x
  wifi_config_t ap_cfg;
  if (esp_wifi_get_config(WIFI_IF_AP, &ap_cfg) == ESP_OK) {
    ap_cfg.ap.ftm_responder = true;
    if (esp_wifi_set_config(WIFI_IF_AP, &ap_cfg) == ESP_OK) {
      Serial.println("[FTM-AP] ✅ ĐÃ BẬT WI-FI FTM RESPONDER (802.11mc) THÀNH CÔNG!");
    } else {
      Serial.println("[FTM-AP] ⚠️ Không thể ghi cấu hình FTM Responder.");
    }
  }

  // Bù sai số FTM mặc định = 0 cm (hiệu chuẩn bù lệch thực tế trên Web Dashboard)
  esp_wifi_ftm_resp_set_offset(0);
  esp_wifi_get_mac(WIFI_IF_AP, beacon_ap_mac);

  Serial.printf("[FTM-AP] SSID: %s | Kênh: %d | MAC: %02X:%02X:%02X:%02X:%02X:%02X | IP: %s\n",
                BEACON_NAME,
                active_ftm_channel,
                beacon_ap_mac[0], beacon_ap_mac[1], beacon_ap_mac[2],
                beacon_ap_mac[3], beacon_ap_mac[4], beacon_ap_mac[5],
                WiFi.softAPIP().toString().c_str());
}

void startBLEBeacon() {
  BLEDevice::init(BEACON_BLE_NAME);
  // Đặt công suất phát BLE ổn định ở mức chuẩn (+3dBm)
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P3);

  BLEAdvertising* pAdv = BLEDevice::getAdvertising();

  // Đóng gói Manufacturer Data 16 byte chuẩn AGV Beacon:
  // [0..1] : Company ID (0xE5, 0x02 - Espressif)
  // [2..4] : Chữ ký "AGV"
  // [5]    : ZONE_ID
  // [6..7] : ZONE_RADIUS_CM (uint16 little-endian)
  // [8]    : active_ftm_channel (kênh Wi-Fi FTM đồng bộ theo Router)
  // [9]    : (uint8_t)(-BLE_TX_POWER_1M)
  // [10..15]: beacon_ap_mac (6 byte BSSID SoftAP để AGV đo FTM ngay kể cả khi Beacon bật sau)
  uint8_t mfg[16];
  mfg[0] = 0xE5;
  mfg[1] = 0x02;
  mfg[2] = 'A';
  mfg[3] = 'G';
  mfg[4] = 'V';
  mfg[5] = (uint8_t)ZONE_ID;
  mfg[6] = (uint8_t)(ZONE_RADIUS_CM & 0xFF);
  mfg[7] = (uint8_t)((ZONE_RADIUS_CM >> 8) & 0xFF);
  mfg[8] = active_ftm_channel;
  mfg[9] = (uint8_t)(-BLE_TX_POWER_1M);
  memcpy(&mfg[10], beacon_ap_mac, 6);

  BLEAdvertisementData advData;
  advData.setFlags(0x06); // General Discoverable + BR/EDR Not Supported
  advData.setName(BEACON_BLE_NAME);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  advData.setManufacturerData(String((const char*)mfg, sizeof(mfg)));
#else
  advData.setManufacturerData(std::string((const char*)mfg, sizeof(mfg)));
#endif

  pAdv->setAdvertisementData(advData);
  pAdv->setScanResponse(false);
  // Chu kỳ phát quảng bá tối ưu: 50ms - 70ms (~14-20 gói/s) cân bằng bắt sóng nhanh và tránh nghẽn 2.4GHz
  pAdv->setMinInterval(0x0050); // 50ms (đơn vị 0.625ms -> 80 * 0.625 = 50ms)
  pAdv->setMaxInterval(0x0070); // 70ms (112 * 0.625 = 70ms)
  pAdv->start();

  Serial.printf("[BLE-BEACON] ✅ ĐÃ BẬT BLE BEACON '%s' | Zone #%d | Bán kính: %d cm | Ch: %d\n",
                BEACON_BLE_NAME, ZONE_ID, ZONE_RADIUS_CM, active_ftm_channel);
}

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("\n=======================================================");
  Serial.println("  TRẠM ĐỊNH VỊ KHO DI ĐỘNG ESP32-S3 (FTM + BLE 2.0m)");
  Serial.println("=======================================================");

  // Tắt hẳn LED tích hợp (cả LED thường lẫn LED RGB WS2812 trên ESP32-S3 nếu có)
#ifdef LED_BUILTIN
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
#endif
#ifdef RGB_BUILTIN
  neopixelWrite(RGB_BUILTIN, 0, 0, 0);
#endif

  startWiFiFTMResponder();
  startBLEBeacon();

  Serial.println("[READY] 🚀 Trạm định vị đang hoạt động (Đã tắt LED)! Hãy đặt vào tâm khu vực thùng hàng.");
}

void loop() {
  // In log trạng thái mỗi 5 giây (không nháy LED)
  if (millis() - last_log_ms >= 5000) {
    last_log_ms = millis();
    Serial.printf("[BEACON-ALIVE] Zone #%d (%s) | Bán kính: %.1fm | Kênh FTM: %d | Uptime: %lus\n",
                  ZONE_ID, BEACON_NAME, ZONE_RADIUS_CM / 100.0f, active_ftm_channel, millis() / 1000UL);
  }
  delay(200);
}
