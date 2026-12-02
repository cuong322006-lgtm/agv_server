/*
 * ============================================================================
 * CODE CHO ESP32-S3 #2: TRẠM ĐỊNH VỊ KHO DI ĐỘNG (WI-FI FTM 802.11mc + BLE BEACON)
 * ============================================================================
 * Nhiệm vụ:
 *  - Đặt ở tâm khu vực thùng hàng (chỉ cần cấp nguồn 5V / sạc dự phòng).
 *  - Tạo vùng kho ảo bán kính 3.0m (300 cm) có thể mang đi bất kỳ đâu để test.
 *  - Phát đồng thời 2 tín hiệu định vị song song:
 *      1. Wi-Fi AP có bật phần cứng FTM Responder (802.11mc Fine Timing Measurement)
 *         -> giúp ESP32-S3 trên xe AGV đo khoảng cách bằng thời gian bay sóng (ToF).
 *      2. BLE Beacon (Bluetooth Low Energy Advertising)
 *         -> phát liên tục ID vùng kho, bán kính 300cm và RSSI chuẩn để AGV đo mượt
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
#define ZONE_RADIUS_CM     300               // Bán kính vùng kho: 300 cm (3.0 mét)
#define BEACON_NAME        "AGV_BEACON_Z1"   // Tên nhận diện chung cho cả Wi-Fi FTM & BLE
#define BEACON_WIFI_PASS   "12345678"        // Mật khẩu AP FTM (tối thiểu 8 ký tự)
#define BEACON_WIFI_CH     6                 // Kênh Wi-Fi 2.4GHz cố định (1, 6 hoặc 11)
#define BLE_TX_POWER_1M    -59               // Cường độ RSSI tham chiếu tại khoảng cách 1m (dBm)

unsigned long last_log_ms = 0;

void startWiFiFTMResponder() {
  WiFi.mode(WIFI_AP);
  delay(100);

  // Khởi tạo SoftAP trên kênh cố định
  bool ok = WiFi.softAP(BEACON_NAME, BEACON_WIFI_PASS, BEACON_WIFI_CH, 0, 4);
  if (!ok) {
    Serial.println("[FTM-AP] ❌ Lỗi khởi tạo SoftAP!");
    return;
  }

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

  // Bù sai số FTM mặc định = 0 cm (có thể hiệu chuẩn thực tế nếu cần)
  esp_wifi_ftm_resp_set_offset(0);

  Serial.printf("[FTM-AP] SSID: %s | Kênh: %d | MAC: %s | IP: %s\n",
                BEACON_NAME,
                BEACON_WIFI_CH,
                WiFi.softAPmacAddress().c_str(),
                WiFi.softAPIP().toString().c_str());
}

void startBLEBeacon() {
  BLEDevice::init(BEACON_NAME);
  // Đặt công suất phát BLE ổn định ở mức chuẩn (+3dBm) để khoảng cách 3m không bị nhiễu quá mạnh
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P3);

  BLEAdvertising* pAdv = BLEDevice::getAdvertising();

  // Đóng gói Manufacturer Data 10 byte chuẩn AGV Beacon:
  // [0..1]: Company ID giả lập (0xE5, 0x02 - Espressif)
  // [2..4]: Chữ ký "AGV"
  // [5]   : ZONE_ID
  // [6..7]: ZONE_RADIUS_CM (uint16 little-endian, ví dụ 300 = 0x2C, 0x01)
  // [8]   : BEACON_WIFI_CH (kênh Wi-Fi FTM để AGV biết đo FTM ở kênh nào!)
  // [9]   : (uint8_t)(-BLE_TX_POWER_1M) (ví dụ 59 -> -59 dBm)
  uint8_t mfg[10];
  mfg[0] = 0xE5;
  mfg[1] = 0x02;
  mfg[2] = 'A';
  mfg[3] = 'G';
  mfg[4] = 'V';
  mfg[5] = (uint8_t)ZONE_ID;
  mfg[6] = (uint8_t)(ZONE_RADIUS_CM & 0xFF);
  mfg[7] = (uint8_t)((ZONE_RADIUS_CM >> 8) & 0xFF);
  mfg[8] = (uint8_t)BEACON_WIFI_CH;
  mfg[9] = (uint8_t)(-BLE_TX_POWER_1M);

  BLEAdvertisementData advData;
  advData.setFlags(0x06); // General Discoverable + BR/EDR Not Supported
  advData.setName(BEACON_NAME);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  advData.setManufacturerData(String((const char*)mfg, sizeof(mfg)));
#else
  advData.setManufacturerData(std::string((const char*)mfg, sizeof(mfg)));
#endif

  pAdv->setAdvertisementData(advData);
  pAdv->setScanResponse(false);
  // Chu kỳ phát quảng bá nhanh: 80ms - 120ms để AGV bắt sóng cực nhạy khi chạy tới ranh giới 3m
  pAdv->setMinInterval(0x0080); // 80ms (đơn vị 0.625ms -> 128 * 0.625 = 80ms)
  pAdv->setMaxInterval(0x00C0); // 120ms
  pAdv->start();

  Serial.printf("[BLE-BEACON] ✅ ĐÃ BẬT BLE BEACON '%s' | Zone #%d | Bán kính: %d cm | Ch: %d\n",
                BEACON_NAME, ZONE_ID, ZONE_RADIUS_CM, BEACON_WIFI_CH);
}

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("\n=======================================================");
  Serial.println("  TRẠM ĐỊNH VỊ KHO DI ĐỘNG ESP32-S3 (FTM + BLE 3.0m)");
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
                  ZONE_ID, BEACON_NAME, ZONE_RADIUS_CM / 100.0f, BEACON_WIFI_CH, millis() / 1000UL);
  }
  delay(200);
}
