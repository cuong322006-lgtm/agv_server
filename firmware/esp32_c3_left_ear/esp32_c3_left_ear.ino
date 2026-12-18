/*
 * ============================================================================
 * FIRMWARE CHO ESP32-C3 MINI: "TAI TRÁI" FULL-DUPLEX 2 CHIỀU VỚI ESP32-S3
 * ============================================================================
 * Kiến trúc tối ưu: C3 Mini <==(Full-Duplex 460800 baud trên UART RX/TX)==> ESP32-S3 ===> Server
 *   - ĐÃ TẮT & BỎ HOÀN TOÀN WI-FI TRÊN C3 MINI:
 *       + Không cần cài Wi-Fi cho C3 khi mang xe đi bất kỳ đâu (1 mình S3 gửi Server).
 *       + Dung lượng code siêu nhẹ (~680 KB), chạy mát, 100% Anten dành cho BLE Trạm Kho!
 *   - Khai thác đồng thời cả 2 chân UART tốc độ cao 460800 baud (0.8 ms/gói, 25 Hz):
 *       + C3 TX -> Cổng P2 trên S3: Bắn dữ liệu Tai Trái mỗi 40ms.
 *       + C3 RX <- Cổng P2 trên S3: Nhận $S3,ACK và $S3,CAL từ S3!
 *       *(Cắm chéo 2 dây vào cổng P2 cũng không sao: S3 tự dò và đảo chiều an toàn).*
 *   - Dự phòng thông minh (0% Wi-Fi): Nếu sau 5.0s dây P2 chưa thông 2 chiều (do phần cứng),
 *     C3 tự phát ké gói BLE "AGV_C3E" sang S3 nằm cạnh 5cm để S3 vẫn gom gửi về Server!
 *
 * Cấu hình nạp trên Arduino IDE:
 *   - Board            : "ESP32C3 Dev Module"
 *   - USB CDC On Boot  : "Enabled"   <-- Bắt buộc bật để xem Serial Monitor qua USB-C!
 *   - Partition Scheme : "Huge APP (3MB No OTA/1MB SPIFFS)" (hoặc Default đều vừa)
 * ============================================================================
 */

#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLEUtils.h>
#include <BLEAdvertising.h>
#include <math.h>
#include <stdarg.h>

#define C3_LED_PIN     8
#define C3_UART_RX_PIN 5
#define C3_UART_TX_PIN 6
#define C3_UART_BAUD   460800

BLEScan*        pEarScan = nullptr;
BLEAdvertising* pFallbackAdv = nullptr;
bool scan_active           = false;
bool scan_needs_clear      = false;
bool ble_fallback_adv_on   = false;
volatile uint32_t ble_any_pkts = 0;
volatile uint32_t ble_agv_pkts = 0;
unsigned long boot_ms            = 0;
unsigned long last_scan_start_ms = 0;
unsigned long last_scan_done_ms  = 0;
unsigned long last_uart_send_ms  = 0;
unsigned long last_adv_upd_ms    = 0;
unsigned long last_mon_ms        = 0;

// Trạng thái đường link Full-Duplex 2 chiều với ESP32-S3
bool          s3_duplex_linked   = false;
unsigned long last_s3_ack_ms     = 0;
int           s3_rx_rssi         = 0;
int           s3_rx_bearing      = 0;
unsigned int  s3_rx_dist_cm      = 0;
uint32_t      uart_tx_count      = 0;
uint32_t      uart_ack_count     = 0;
char          s3_rx_line[96];
uint8_t       s3_rx_pos          = 0;

// Dữ liệu Tai Trái thu được từ Trạm Kho AGV_BEACON
volatile float         ear_rssi_ema      = 0.0f;
volatile int8_t        ear_rssi_ring[3]  = {-70, -70, -70};
volatile uint8_t       ear_rssi_cnt      = 0;
volatile int8_t        ear_latest_rssi   = 0;
volatile unsigned long ear_last_seen_ms  = 0;

volatile uint8_t  ear_zone_id    = 1;
volatile uint16_t ear_radius_cm  = 100;
volatile uint8_t  ear_ftm_ch     = 6;
volatile uint8_t  ear_tx_abs     = 53;
uint8_t           ear_bssid[6]   = {0};
volatile bool     ear_has_bssid  = false;

void c3LogPrintf(const char* fmt, ...) {
#if ARDUINO_USB_CDC_ON_BOOT
  if (!Serial) return;
  char buf[224];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  Serial.print(buf);
#else
  (void)fmt;
#endif
}

void c3LogPrintln(const char* msg) {
  c3LogPrintf("%s\n", msg);
}

int8_t median3_i8(int8_t a, int8_t b, int8_t c) {
  if (a > b) { int8_t t = a; a = b; b = t; }
  if (b > c) { int8_t t = b; b = c; c = t; }
  if (a > b) { int8_t t = a; a = b; b = t; }
  return b;
}

void onEarScanComplete(BLEScanResults results) {
  (void)results;
  scan_active = false;
  scan_needs_clear = true;
  last_scan_done_ms = millis();
}

class LeftEarBLECallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    ble_any_pkts++;
    bool matched = false;
    int rssi = dev.getRSSI();

    if (dev.haveName()) {
      String nm = dev.getName().c_str();
      if (nm.startsWith("AGV_C3E")) return; // Bỏ qua gói dự phòng của chính mình
      if (nm.startsWith("AGV_BEACON") || nm.startsWith("AGV_BZ")) {
        matched = true;
      }
    }

    if (dev.haveManufacturerData()) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
      String mfg = dev.getManufacturerData();
      const uint8_t* ptr = (const uint8_t*)mfg.c_str();
      size_t len = mfg.length();
#else
      std::string mfg = dev.getManufacturerData();
      const uint8_t* ptr = (const uint8_t*)mfg.data();
      size_t len = mfg.size();
#endif
      if (len >= 5 && ptr[2] == 'C' && ptr[3] == '3' && ptr[4] == 'E') return;
      if (len >= 6 && ptr[2] == 'A' && ptr[3] == 'G' && ptr[4] == 'V') {
        matched = true;
        ear_zone_id = ptr[5];
        if (len >= 16 && (ptr[9] & 0x80) != 0) {
          ear_radius_cm = (uint16_t)ptr[6] * 5U;
          ear_ftm_ch    = ptr[7];
          ear_tx_abs    = ptr[8];
          uint8_t zmask = ptr[9];
          for (int i = 0; i < 6; i++) {
            ear_bssid[i] = (zmask & (1 << i)) ? 0x00 : ptr[10 + i];
          }
          ear_has_bssid = true;
        } else if (len >= 10) {
          ear_radius_cm = (uint16_t)(ptr[6] | ((uint16_t)ptr[7] << 8));
          ear_ftm_ch    = ptr[8];
          ear_tx_abs    = ptr[9];
        }
      }
    }

    if (!matched || rssi >= 0 || rssi < -106) return;

    ble_agv_pkts++;
    ear_latest_rssi = (int8_t)rssi;
    ear_rssi_ring[ear_rssi_cnt % 3] = (int8_t)rssi;
    ear_rssi_cnt++;

    float clean = (ear_rssi_cnt >= 3)
      ? (float)median3_i8(ear_rssi_ring[0], ear_rssi_ring[1], ear_rssi_ring[2])
      : (float)rssi;

    if (ear_rssi_ema == 0.0f || (millis() - ear_last_seen_ms > 4500)) {
      ear_rssi_ema = clean;
    } else {
      float alpha = (fabsf(clean - ear_rssi_ema) >= 3.5f) ? 0.68f : 0.40f;
      ear_rssi_ema = alpha * clean + (1.0f - alpha) * ear_rssi_ema;
    }
    ear_last_seen_ms = millis();
  }
};

void sendUartEarFrame(bool seen_now) {
  char mac_hex[13];
  if (ear_has_bssid) {
    snprintf(mac_hex, sizeof(mac_hex), "%02X%02X%02X%02X%02X%02X",
             ear_bssid[0], ear_bssid[1], ear_bssid[2],
             ear_bssid[3], ear_bssid[4], ear_bssid[5]);
  } else {
    strcpy(mac_hex, "000000000000");
  }

  int rssi_int = seen_now ? (int)roundf(ear_rssi_ema) : 0;
  int rssi_x10 = seen_now ? (int)roundf(ear_rssi_ema * 10.0f) : 0;

  char body[96];
  snprintf(body, sizeof(body), "C3,%d,%u,%d,%d,%u,%u,%u,%s",
           seen_now ? 1 : 0,
           (unsigned)ear_zone_id,
           rssi_int,
           rssi_x10,
           (unsigned)ear_radius_cm,
           (unsigned)ear_ftm_ch,
           (unsigned)ear_tx_abs,
           mac_hex);

  uint8_t cs = 0;
  for (int i = 0; body[i] != '\0'; i++) {
    cs ^= (uint8_t)body[i];
  }

  char full_line[112];
  snprintf(full_line, sizeof(full_line), "$%s*%02X\n", body, cs);

  // Phát tốc độ cao 460800 baud ra chân TX (21) -> cổng P2 của ESP32-S3 (< 0.8 ms/gói)
  Serial0.print(full_line);
  uart_tx_count++;
}

void processS3UartLine(char* line) {
  if (strncmp(line, "$S3,ACK,", 8) == 0) {
    int r = 0, b = 0;
    unsigned int d = 0;
    if (sscanf(line + 8, "%d,%d,%u", &r, &b, &d) >= 2) {
      bool first_link = !s3_duplex_linked;
      s3_duplex_linked = true;
      last_s3_ack_ms = millis();
      s3_rx_rssi = r;
      s3_rx_bearing = b;
      s3_rx_dist_cm = d;
      uart_ack_count++;
      if (ble_fallback_adv_on && pFallbackAdv) {
        pFallbackAdv->stop();
        ble_fallback_adv_on = false;
      }
      if (first_link) {
        c3LogPrintf("[C3-DUPLEX] 🔗 ĐÃ THÔNG 2 CHIỀU FULL-DUPLEX (RX=%d & TX=%d @ %d baud) VỚI ESP32-S3!\n",
                    C3_UART_RX_PIN, C3_UART_TX_PIN, C3_UART_BAUD);
      }
    }
  } else if (strncmp(line, "$S3,CAL", 7) == 0) {
    s3_duplex_linked = true;
    last_s3_ack_ms = millis();
    uart_ack_count++;
    // Xóa bộ đệm EMA để chốt ngay mẫu 0° tươi mới theo lệnh Cân Bằng từ S3!
    ear_rssi_ema = 0.0f;
    ear_rssi_cnt = 0;
    ear_last_seen_ms = 0;
    c3LogPrintln("[C3-DUPLEX] ⚖️ Đã nhận lệnh $S3,CAL từ S3 -> Reset bộ lọc chốt chuẩn 0°!");
  }
}

void pollS3UartResponses() {
  while (Serial0.available() > 0) {
    char c = (char)Serial0.read();
    if (c == '$') {
      s3_rx_pos = 0;
      s3_rx_line[s3_rx_pos++] = c;
    } else if (c == '\n' || c == '\r') {
      if (s3_rx_pos > 4) {
        s3_rx_line[s3_rx_pos] = '\0';
        processS3UartLine(s3_rx_line);
      }
      s3_rx_pos = 0;
    } else if (s3_rx_pos > 0 && s3_rx_pos < sizeof(s3_rx_line) - 2) {
      s3_rx_line[s3_rx_pos++] = c;
    }
  }

  if (s3_duplex_linked && (millis() - last_s3_ack_ms > 2500)) {
    s3_duplex_linked = false;
    c3LogPrintf("[C3-DUPLEX] ⚠️ Tạm mất phản hồi ACK từ S3 trên chân RX(%d)...\n", C3_UART_RX_PIN);
  }
}

void serviceNearbyBleFallback(unsigned long now, bool seen_now) {
  if (s3_duplex_linked) {
    if (ble_fallback_adv_on && pFallbackAdv) {
      pFallbackAdv->stop();
      ble_fallback_adv_on = false;
    }
    return;
  }

  // Nếu sau 5.0s chưa nhận được $S3,ACK trên chân RX -> phát ké gói BLE 5cm sang S3 (0% Wi-Fi!)
  if (now - boot_ms < 5000) return;
  if (ble_fallback_adv_on && (now - last_adv_upd_ms < 180)) return;
  last_adv_upd_ms = now;

  if (!pFallbackAdv) {
    pFallbackAdv = BLEDevice::getAdvertising();
    if (!pFallbackAdv) return;
  }

  uint8_t seen_code = seen_now ? 2 : 1;
  uint8_t zid       = (ear_zone_id > 0) ? ear_zone_id : 1;
  uint8_t abs_r     = (seen_now && ear_rssi_ema < 0.0f) ? (uint8_t)constrain((int)roundf(-ear_rssi_ema), 1, 99) : 99;

  // Đóng gói 8 byte KHÔNG chứa 0x00: [0xE5, 0x02, 'C', '3', 'E', seen_code, zone_id, abs_rssi]
  char mfg_cstr[9];
  mfg_cstr[0] = (char)0xE5;
  mfg_cstr[1] = (char)0x02;
  mfg_cstr[2] = 'C';
  mfg_cstr[3] = '3';
  mfg_cstr[4] = 'E';
  mfg_cstr[5] = (char)seen_code;
  mfg_cstr[6] = (char)zid;
  mfg_cstr[7] = (char)abs_r;
  mfg_cstr[8] = '\0';

  BLEAdvertisementData advData;
  advData.setFlags(0x06);
  advData.setName("AGV_C3E");
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  advData.setManufacturerData(String(mfg_cstr));
#else
  advData.setManufacturerData(std::string(mfg_cstr, 8));
#endif

  pFallbackAdv->stop();
  pFallbackAdv->setAdvertisementData(advData);
  pFallbackAdv->setScanResponse(false);
  pFallbackAdv->setMinInterval(0x0050);
  pFallbackAdv->setMaxInterval(0x0070);
  pFallbackAdv->start();
  ble_fallback_adv_on = true;
}

void printC3MonitorSummary(unsigned long now, bool seen_now) {
#if ARDUINO_USB_CDC_ON_BOOT
  if (!Serial || (now - last_mon_ms < 1000)) return;
  last_mon_ms = now;

  char link_part[64];
  if (s3_duplex_linked) {
    snprintf(link_part, sizeof(link_part), "THONG 2 CHIEU S3 (TX#%lu/RX#%lu)",
             (unsigned long)uart_tx_count, (unsigned long)uart_ack_count);
  } else if (ble_fallback_adv_on) {
    snprintf(link_part, sizeof(link_part), "TX#%lu + BLE-5cm->S3 (Cho RX%d)",
             (unsigned long)uart_tx_count, C3_UART_RX_PIN);
  } else {
    snprintf(link_part, sizeof(link_part), "TX#%lu (Cho S3 ACK o RX%d...)",
             (unsigned long)uart_tx_count, C3_UART_RX_PIN);
  }

  char left_part[48];
  if (seen_now) {
    snprintf(left_part, sizeof(left_part), "%.1f dBm (AGV:%lu)",
             ear_rssi_ema, (unsigned long)ble_agv_pkts);
  } else {
    snprintf(left_part, sizeof(left_part), "Dang do... (BLE_RX:%lu)",
             (unsigned long)ble_any_pkts);
  }

  if (s3_duplex_linked) {
    c3LogPrintf("[C3-MON %lus] Link(%d&%d @460k): %s | Trai(C3): %s | Phai(S3): %d dBm | Goc S3: %+d deg (%.2fm)\n",
                now / 1000UL, C3_UART_RX_PIN, C3_UART_TX_PIN,
                link_part, left_part, s3_rx_rssi, s3_rx_bearing, s3_rx_dist_cm / 100.0f);
  } else {
    c3LogPrintf("[C3-MON %lus] Link(%d&%d @460k): %s | Trai(C3): %s\n",
                now / 1000UL, C3_UART_RX_PIN, C3_UART_TX_PIN, link_part, left_part);
  }
#else
  (void)now;
  (void)seen_now;
#endif
}

void setup() {
  boot_ms = millis();
  pinMode(C3_LED_PIN, OUTPUT);
  for (int i = 0; i < 3; i++) {
    digitalWrite(C3_LED_PIN, LOW);
    delay(70);
    digitalWrite(C3_LED_PIN, HIGH);
    delay(70);
  }
  digitalWrite(C3_LED_PIN, HIGH); // Tắt hẳn LED

#if ARDUINO_USB_CDC_ON_BOOT
  Serial.begin(115200);
  Serial.setTxTimeoutMs(2);
  unsigned long wait_usb = millis();
  while (!Serial && (millis() - wait_usb < 1000)) {
    delay(25);
  }
#endif

  // Khởi tạo UART0 tốc độ cao 460800 baud Full-Duplex trên chân đã chọn
  Serial0.setRxBufferSize(512);
  Serial0.begin(C3_UART_BAUD, SERIAL_8N1, C3_UART_RX_PIN, C3_UART_TX_PIN);

  c3LogPrintln("\n=================================================================");
  c3LogPrintln("  👂 ESP32-C3 MINI: TAI TRÁI FULL-DUPLEX 2 CHIỀU -> ESP32-S3");
  c3LogPrintln("=================================================================");
  c3LogPrintf("  - UART0 Cổng P2 : TX = GPIO %d | RX = GPIO %d (%d baud - 25 Hz)\n",
              C3_UART_TX_PIN, C3_UART_RX_PIN, C3_UART_BAUD);
  c3LogPrintln("  - Chế độ Wi-Fi  : ĐÃ TẮT HOÀN TOÀN (1 mình S3 gửi Server!)");

  BLEDevice::init("");
  pEarScan = BLEDevice::getScan();
  pEarScan->setAdvertisedDeviceCallbacks(new LeftEarBLECallbacks(), true);
  pEarScan->setActiveScan(true);
  pEarScan->setInterval(80);
  pEarScan->setWindow(55);

  pFallbackAdv = nullptr;
  c3LogPrintf("  - BLE Active    : Đang dò Trạm Kho & chờ $S3,ACK trên chân %d...\n", C3_UART_RX_PIN);
}

void loop() {
  unsigned long now = millis();

  // 1. Đọc phản hồi 2 chiều từ ESP32-S3 trên chân RX
  pollS3UartResponses();

  // 2. Watchdog giữ phiên quét BLE liên tục không bị kẹt
  if (pEarScan && scan_active && (now - last_scan_start_ms > 2800)) {
    pEarScan->stop();
    scan_active = false;
    scan_needs_clear = true;
    last_scan_done_ms = now;
  }
  if (pEarScan && !scan_active && (now - last_scan_done_ms >= 25)) {
    if (scan_needs_clear) {
      pEarScan->clearResults();
      scan_needs_clear = false;
    }
    last_scan_start_ms = now;
    last_scan_done_ms = now;
    scan_active = pEarScan->start(2, onEarScanComplete, false);
  }

  bool seen = (ear_last_seen_ms > 0) && (now - ear_last_seen_ms < 5000);

  // 3. Đẩy tốc độ cao 25 Hz (40ms) qua dây TX -> Cổng P2 của ESP32-S3
  unsigned long uart_period = seen ? 40 : 150;
  if (now - last_uart_send_ms >= uart_period) {
    last_uart_send_ms = now;
    sendUartEarFrame(seen);
  }

  // 4. Dự phòng BLE 5cm (0% Wi-Fi) nếu chân RX chưa nhận được $S3,ACK từ S3
  serviceNearbyBleFallback(now, seen);

  // 5. In Monitor tổng hợp mỗi 1.0 giây qua cáp USB-C
  printC3MonitorSummary(now, seen);

  delay(2);
}
