/*
 * ============================================================================
 * CHƯƠNG TRÌNH KIỂM TRA SỐNG/CHẾT & TEST ANTEN 2.4GHz CHO ESP32-C3 MINI
 * ============================================================================
 * CẤU HÌNH BẮT BUỘC TRÊN ARDUINO IDE ĐỂ HIỆN CHỮ TRÊN SERIAL MONITOR:
 *   - Board            : "ESP32C3 Dev Module" (hoặc "Nologo ESP32C3 Super Mini")
 *   - USB CDC On Boot  : "Enabled"   <-- BẮT BUỘC BẬT ĐỂ IN RA CÁP USB-C!
 *   - Partition Scheme : "Huge APP (3MB No OTA/1MB SPIFFS)"
 *   - Baudrate Monitor : 115200
 *
 * Mẹo nếu cắm cáp mà chưa nạp được lần đầu:
 *   Giữ nút [BOOT] -> Bấm nhả nút [RST] -> Thả nút [BOOT] -> Bấm Upload!
 *
 * Cách nhận biết mạch SỐNG KHỎE 100%:
 *   1. Đèn LED Xanh Dương trên bo (GPIO 8) nháy Sáng/Tắt đều đặn mỗi 0.4 giây!
 *   2. Mở Serial Monitor (115200) thấy báo Chip ESP32-C3, quét thấy Wi-Fi xung quanh
 *      và bắt được luôn sóng BLE của Trạm Kho (AGV_BZ1 / AGV_BEACON_Z1) nếu đang bật!
 * ============================================================================
 */

#include <WiFi.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>

#define C3_LED_PIN  8   // LED xanh tích hợp trên ESP32-C3 SuperMini (LOW = Sáng, HIGH = Tắt)

BLEScan* pBLEScan = nullptr;
unsigned long last_blink_ms = 0;
unsigned long last_test_ms  = 0;
bool led_state = false;
uint32_t loop_cycle = 0;

int  found_agv_beacon_rssi = 0;
bool found_agv_beacon      = false;
int  total_ble_devices     = 0;

class C3TestBLECallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    total_ble_devices++;
    int rssi = dev.getRSSI();
    bool is_agv = false;

    if (dev.haveName()) {
      String nm = dev.getName().c_str();
      if (nm.startsWith("AGV_BEACON") || nm.startsWith("AGV_BZ")) {
        is_agv = true;
      }
    }
    if (!is_agv && dev.haveManufacturerData()) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
      String mfg = dev.getManufacturerData();
      const uint8_t* p = (const uint8_t*)mfg.c_str();
      size_t len = mfg.length();
#else
      std::string mfg = dev.getManufacturerData();
      const uint8_t* p = (const uint8_t*)mfg.data();
      size_t len = mfg.size();
#endif
      if (len >= 5 && p[2] == 'A' && p[3] == 'G' && p[4] == 'V') {
        is_agv = true;
      }
    }

    if (is_agv) {
      found_agv_beacon = true;
      found_agv_beacon_rssi = rssi;
    }
  }
};

void setup() {
  pinMode(C3_LED_PIN, OUTPUT);
  // Nháy nhanh 6 lần ngay lúc bật nguồn để báo bằng mắt thường là Chip C3 CÒN SỐNG!
  for (int i = 0; i < 6; i++) {
    digitalWrite(C3_LED_PIN, LOW);  // Sáng
    delay(100);
    digitalWrite(C3_LED_PIN, HIGH); // Tắt
    delay(100);
  }

  Serial.begin(115200);
  unsigned long wait_usb = millis();
  while (!Serial && (millis() - wait_usb < 2500)) {
    delay(50);
  }

  Serial.println("\n=======================================================");
  Serial.println("  ✅ ESP32-C3 MINI CÒN SỐNG KHỎE! BẮT ĐẦU TEST RF...");
  Serial.println("=======================================================");
  Serial.printf("  - Chip Model : %s (Rev %d) | %d MHz\n",
                ESP.getChipModel(), ESP.getChipRevision(), ESP.getCpuFreqMHz());
  Serial.printf("  - Flash Size : %u MB | RAM trống: %u bytes\n",
                ESP.getFlashChipSize() / (1024 * 1024), ESP.getFreeHeap());

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);

  BLEDevice::init("");
  pBLEScan = BLEDevice::getScan();
  pBLEScan->setAdvertisedDeviceCallbacks(new C3TestBLECallbacks(), false);
  pBLEScan->setActiveScan(true);
  pBLEScan->setInterval(80);
  pBLEScan->setWindow(40);
}

void loop() {
  unsigned long now = millis();

  // 1. Nháy đèn LED GPIO 8 mỗi 400ms (nhìn mắt thường biết ngay chip đang chạy)
  if (now - last_blink_ms >= 400) {
    last_blink_ms = now;
    led_state = !led_state;
    digitalWrite(C3_LED_PIN, led_state ? LOW : HIGH);
  }

  // 2. Mỗi 4 giây quét thử Wi-Fi & BLE để kiểm tra Anten 2.4GHz có nhạy sóng không
  if (now - last_test_ms >= 4000) {
    loop_cycle++;
    Serial.printf("\n--- [VÒNG TEST #%u | Uptime: %lus] ---\n", loop_cycle, now / 1000UL);

    // Test thu Wi-Fi 2.4GHz
    int n_wifi = WiFi.scanNetworks();
    if (n_wifi > 0) {
      Serial.printf("📶 [WIFI OK] Anten thu được %d mạng Wi-Fi! Mạng mạnh nhất: '%s' (%d dBm)\n",
                    n_wifi, WiFi.SSID(0).c_str(), WiFi.RSSI(0));
    } else {
      Serial.println("⚠️ [WIFI] Không thấy mạng Wi-Fi 2.4GHz nào (kiểm tra anten gốm trên mạch C3)!");
    }
    WiFi.scanDelete();

    // Test thu BLE 5.0 + tìm thử Trạm Kho AGV_BEACON_Z1
    found_agv_beacon = false;
    total_ble_devices = 0;
    pBLEScan->start(1, false);
    pBLEScan->clearResults();

    if (found_agv_beacon) {
      Serial.printf("🎯 [BLE + BEACON OK] ĐÃ BẮT ĐƯỢC TRẠM KHO AGV_BEACON! Cường độ: %d dBm (Quá ngon để làm tai định hướng!)\n",
                    found_agv_beacon_rssi);
    } else if (total_ble_devices > 0) {
      Serial.printf("🔵 [BLE OK] Anten BLE sống tốt! Quét thấy %d thiết bị Bluetooth xung quanh (Chưa bật Trạm Kho AGV_BEACON).\n",
                    total_ble_devices);
    } else {
      Serial.println("ℹ️ [BLE] Chưa thấy thiết bị Bluetooth nào phát xung quanh.");
    }

    last_test_ms = millis();
  }
}
