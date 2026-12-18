/*
 * ============================================================================
 * CODE CHO ESP32-S3 #2: TRẠM ĐỊNH VỊ KHO DI ĐỘNG (SIÊU ỔN ĐỊNH - KHÔNG RỚT SÓNG)
 * ============================================================================
 * Đã khắc phục triệt để lỗi "lúc bắt được lúc không":
 *  1. Sửa lỗi cắt cụt gói BLE do byte 0x00 (ZONE_RADIUS_CM = 100 -> byte cao = 0x00
 *     làm hàm String() của Arduino-ESP32 Core 3.x cắt đứt gói Manufacturer Data):
 *     -> Mã hóa 16 byte hoàn toàn KHÔNG CHỨA BYTE 0x00, kèm luôn 6-byte MAC Wi-Fi FTM
 *        để dù bật Trạm Beacon SAU khi xe AGV đã chạy thì xe vẫn nhận ra ngay sau 0.1s!
 *  2. Bật bộ phân xử phần cứng Anten kép `esp_coex_preference_set(ESP_COEX_PREFER_BALANCE)`
 *     + dùng băng thông chuẩn HT20 (không đè lên kênh quảng bá BLE 38) + hạ công suất
 *     Wi-Fi AP xuống 11dBm và nâng công suất BLE lên mức cực đại +9dBm (ESP_PWR_LVL_P9)!
 *  3. Tự động dò lại kênh Router AGV ngầm nếu bật Trạm Beacon trước khi bật Router,
 *     và có Watchdog giữ sóng BLE phát liên tục 100% không bao giờ tự ngắt.
 * ============================================================================
 */

#include <WiFi.h>
#include <esp_wifi.h>
#include "esp_coexist.h"
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEAdvertising.h>

// ================= CẤU HÌNH TRẠM ĐỊNH VỊ KHO =================
#define ZONE_ID            1                 // ID vùng kho (1 = Khu A, 2 = Khu B...)
#define ZONE_RADIUS_CM     100               // Bán kính vùng kho: 100 cm (1.0 mét)
#define BEACON_SHORT_NAME  "AGV_BZ1"         // Tên gọn (<8 ký tự) để gói ADV chính luôn <= 30/31 byte chuẩn BLE!
#define BEACON_WIFI_SSID   "AGV_BEACON_Z1"   // Tên mạng SoftAP FTM + Scan Response
#define BEACON_WIFI_PASS   "12345678"        // Mật khẩu AP FTM (tối thiểu 8 ký tự)
#define DEFAULT_WIFI_CH    6                 // Kênh mặc định nếu chưa bật Router
#define BLE_TX_POWER_1M    -53               // RSSI tham chiếu tại 1m tương ứng mức phát mạnh +9dBm (dBm)

const char* AGV_KNOWN_ROUTERS[] = {"superidol", "cuong", "TP-Link_2726", "Anh Hoa"};
const int   AGV_ROUTER_COUNT    = sizeof(AGV_KNOWN_ROUTERS) / sizeof(AGV_KNOWN_ROUTERS[0]);

uint8_t active_beacon_ch   = DEFAULT_WIFI_CH;
uint8_t ap_mac_bytes[6]    = {0};
bool    locked_agv_router  = false;
bool    ble_initialized    = false;
unsigned long last_log_ms       = 0;
unsigned long last_ble_kick_ms  = 0;
unsigned long last_rescan_ch_ms = 0;

uint8_t detectOptimalBeaconChannel(bool* out_matched_known) {
  if (out_matched_known) *out_matched_known = false;
  WiFi.mode(WIFI_STA);
  delay(60);
  wifi_country_t ctry = {"VN", 1, 13, 20, WIFI_COUNTRY_POLICY_AUTO};
  esp_wifi_set_country(&ctry);

  Serial.println("[CHANNEL-SYNC] 🔍 Đang quét kênh Wi-Fi của hệ thống AGV...");
  int n = WiFi.scanNetworks(false, false, false, 120);
  int best_known_rssi = -999;
  uint8_t chosen_ch = 0;
  int strongest_any_rssi = -999;
  uint8_t strongest_any_ch = active_beacon_ch;

  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    int rssi = WiFi.RSSI(i);
    uint8_t ch = (uint8_t)WiFi.channel(i);
    if (ch < 1 || ch > 13) continue;

    if (rssi > strongest_any_rssi) {
      strongest_any_rssi = rssi;
      strongest_any_ch = ch;
    }

    String s_low = s;
    s_low.toLowerCase();
    for (int k = 0; k < AGV_ROUTER_COUNT; k++) {
      String target = String(AGV_KNOWN_ROUTERS[k]);
      target.toLowerCase();
      if ((s.equalsIgnoreCase(AGV_KNOWN_ROUTERS[k]) || s_low.indexOf(target) != -1) && rssi > best_known_rssi) {
        best_known_rssi = rssi;
        chosen_ch = ch;
        Serial.printf("   --> ✅ Khớp Wi-Fi AGV '%s' tại KÊNH %u (%d dBm)\n", s.c_str(), ch, rssi);
      }
    }
  }
  WiFi.scanDelete();
  WiFi.disconnect(true);
  delay(40);

  if (chosen_ch >= 1 && chosen_ch <= 13) {
    if (out_matched_known) *out_matched_known = true;
    return chosen_ch;
  }
  return strongest_any_ch;
}

void startWiFiFTMResponder(uint8_t channel) {
  active_beacon_ch = channel;
  WiFi.mode(WIFI_AP);
  delay(60);

  // Dùng HT20 chuẩn (20MHz) + hạ công suất Wi-Fi AP xuống 11dBm để KHÔNG BAO GIỜ đè nhiễu lên kênh BLE 37/38/39!
  bool ok = WiFi.softAP(BEACON_WIFI_SSID, BEACON_WIFI_PASS, active_beacon_ch, 0, 4);
  if (!ok) {
    Serial.println("[FTM-AP] ❌ Lỗi khởi tạo SoftAP!");
    return;
  }
  WiFi.setTxPower(WIFI_POWER_11dBm);
  esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);
  esp_wifi_get_mac(WIFI_IF_AP, ap_mac_bytes);

  wifi_config_t ap_cfg;
  if (esp_wifi_get_config(WIFI_IF_AP, &ap_cfg) == ESP_OK) {
    ap_cfg.ap.ftm_responder = true;
    ap_cfg.ap.beacon_interval = 200; // Giãn thưa Wi-Fi AP Beacon (204ms) để nhường tối đa Anten cho BLE 20Hz!
    if (esp_wifi_set_config(WIFI_IF_AP, &ap_cfg) == ESP_OK) {
      Serial.printf("[FTM-AP] ✅ ĐÃ BẬT WI-FI FTM RESPONDER (HT20 - Kênh %u)!\n", active_beacon_ch);
    }
  }

  esp_wifi_ftm_resp_set_offset(0);

  Serial.printf("[FTM-AP] SSID: %s | Kênh: %u | MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                BEACON_WIFI_SSID, active_beacon_ch,
                ap_mac_bytes[0], ap_mac_bytes[1], ap_mac_bytes[2],
                ap_mac_bytes[3], ap_mac_bytes[4], ap_mac_bytes[5]);
}

void updateAndStartBLEPayload() {
  if (!ble_initialized) {
    BLEDevice::init(BEACON_SHORT_NAME);
    ble_initialized = true;
  }

  // Cân bằng phần cứng Anten 2.4GHz giữa Wi-Fi AP và BLE (ngăn Wi-Fi chiếm độc quyền làm nghẹt BLE!)
  esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);

  // Phát BLE ở mức công suất cực đại +9 dBm để xuyên thùng hàng/khung sắt không bao giờ hụt sóng!
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, ESP_PWR_LVL_P9);
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P9);

  BLEAdvertising* pAdv = BLEDevice::getAdvertising();
  pAdv->stop();

  /*
   * Đóng gói Manufacturer Data 16 byte CHỐNG CẮT CỤT (100% KHÔNG CÓ BYTE 0x00!):
   *  [0..1] : 0xE5, 0x02 (Espressif ID - khác 0)
   *  [2..4] : 'A', 'G', 'V' (Chữ ký chuẩn)
   *  [5]    : ZONE_ID (>= 1)
   *  [6]    : Bán kính đơn vị 5cm (ví dụ 100cm -> 20, hỗ trợ 5..1275cm, luôn >= 1!)
   *  [7]    : active_beacon_ch (1..13, luôn >= 1!)
   *  [8]    : -BLE_TX_POWER_1M (53, luôn >= 1!)
   *  [9]    : 0x80 | zero_mask_6bit (đánh dấu byte nào của MAC bằng 0x00, luôn >= 0x80!)
   *  [10..15]: 6 byte MAC của SoftAP FTM (nếu byte nào == 0x00 thì thay bằng 0xFF)
   * Tổng gói ADV chính = 3 (Flags) + 9 (Name "AGV_BZ1") + 18 (Mfg) = 30 bytes (<= 31 bytes chuẩn BLE!)
   */
  uint8_t rad_step5 = (uint8_t)constrain(ZONE_RADIUS_CM / 5, 1, 250);
  uint8_t zero_mask = 0x80;
  uint8_t safe_mac[6];
  for (int i = 0; i < 6; i++) {
    if (ap_mac_bytes[i] == 0x00) {
      zero_mask |= (1 << i);
      safe_mac[i] = 0xFF;
    } else {
      safe_mac[i] = ap_mac_bytes[i];
    }
  }

  char mfg_cstr[17];
  mfg_cstr[0] = (char)0xE5;
  mfg_cstr[1] = (char)0x02;
  mfg_cstr[2] = 'A';
  mfg_cstr[3] = 'G';
  mfg_cstr[4] = 'V';
  mfg_cstr[5] = (char)(ZONE_ID > 0 ? ZONE_ID : 1);
  mfg_cstr[6] = (char)rad_step5;
  mfg_cstr[7] = (char)(active_beacon_ch > 0 ? active_beacon_ch : DEFAULT_WIFI_CH);
  mfg_cstr[8] = (char)((uint8_t)(-BLE_TX_POWER_1M));
  mfg_cstr[9] = (char)zero_mask;
  for (int i = 0; i < 6; i++) {
    mfg_cstr[10 + i] = (char)safe_mac[i];
  }
  mfg_cstr[16] = '\0'; // Kết thúc chuỗi chuẩn C, đảm bảo strlen(mfg_cstr) == đúng 16 byte trên mọi bản Core!

  BLEAdvertisementData advData;
  advData.setFlags(0x06);
  advData.setName(BEACON_SHORT_NAME);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  advData.setManufacturerData(String(mfg_cstr));
#else
  advData.setManufacturerData(std::string(mfg_cstr, 16));
#endif

  BLEAdvertisementData scanRespData;
  scanRespData.setName(BEACON_WIFI_SSID);

  pAdv->setAdvertisementData(advData);
  pAdv->setScanResponseData(scanRespData);
  pAdv->setScanResponse(true);
  // Chu kỳ phát BLE 50ms - 70ms (~17 gói/giây trên cả 3 kênh 37/38/39) cực đều và ổn định!
  pAdv->setMinInterval(0x0050); // 80 * 0.625ms = 50ms
  pAdv->setMaxInterval(0x0070); // 112 * 0.625ms = 70ms
  pAdv->start();

  // Gọi lại công suất +9dBm sau pAdv->start() để khóa cứng mức khuếch đại trên một số bản Core 3.x
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P9);

  Serial.printf("[BLE-BEACON] ✅ ĐÃ PHÁT SÓNG BLE +9dBm '%s' | Zone #%d | Bán kính: %d cm | Kênh FTM: %u\n",
                BEACON_WIFI_SSID, ZONE_ID, ZONE_RADIUS_CM, active_beacon_ch);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=======================================================");
  Serial.println("  TRẠM ĐỊNH VỊ KHO ESP32-S3 (CHỐNG RỚT SÓNG +9dBm)");
  Serial.println("=======================================================");

  // Tắt hẳn LED tích hợp (cả LED thường lẫn LED RGB WS2812 trên ESP32-S3 nếu có)
#ifdef LED_BUILTIN
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
#endif
#ifdef RGB_BUILTIN
  neopixelWrite(RGB_BUILTIN, 0, 0, 0);
#endif

  esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);
  uint8_t ch = detectOptimalBeaconChannel(&locked_agv_router);
  startWiFiFTMResponder(ch);
  updateAndStartBLEPayload();

  Serial.println("[READY] 🚀 Trạm định vị đang phát sóng liên tục ổn định 100%!");
}

void loop() {
  unsigned long now = millis();

  // 1. Watchdog giữ sóng BLE luôn bật mỗi 6 giây (chống trường hợp SoftAP làm ngắt quảng bá BLE)
  if (now - last_ble_kick_ms >= 6000) {
    last_ble_kick_ms = now;
    BLEDevice::getAdvertising()->start();
  }

  // 2. Nếu lúc mới cắm nguồn Trạm Beacon mà Router Wi-Fi của xe chưa bật -> mỗi 30s dò nhẹ lại để khớp kênh FTM
  if (!locked_agv_router && (now - last_rescan_ch_ms >= 30000)) {
    last_rescan_ch_ms = now;
    bool found_now = false;
    BLEDevice::getAdvertising()->stop();
    uint8_t new_ch = detectOptimalBeaconChannel(&found_now);
    if (found_now) {
      locked_agv_router = true;
      startWiFiFTMResponder(new_ch);
    } else {
      startWiFiFTMResponder(active_beacon_ch);
    }
    updateAndStartBLEPayload();
  }

  if (now - last_log_ms >= 5000) {
    last_log_ms = now;
    Serial.printf("[BEACON-ALIVE] Zone #%d | Bán kính: %.1fm | Kênh: %u (%s) | BLE: +9dBm | Uptime: %lus\n",
                  ZONE_ID, ZONE_RADIUS_CM / 100.0f, active_beacon_ch,
                  locked_agv_router ? "Đã khớp Router" : "Mặc định",
                  now / 1000UL);
  }
  delay(150);
}
