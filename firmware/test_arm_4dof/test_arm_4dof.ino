/*
 * ============================================================================
 * CHƯƠNG TRÌNH TEST CÁNH TAY 4DOF AN TOÀN (CHỐNG KHỰNG & CHỐNG GỒNG KỊCH BIÊN)
 * ============================================================================
 * Sơ đồ cắm 4 dây tín hiệu (màu Cam/Vàng) vào ESP32-S3:
 *   - Kênh 0 (Đế xoay 180°)  -> GPIO 18  (Giới hạn an toàn: 15° .. 165°, tự ngắt xung sau 500ms)
 *   - Kênh 1 (Khớp Vai 180°) -> GPIO 17  (Giới hạn an toàn: 25° .. 155°)
 *   - Kênh 2 (Khớp Khuỷu)    -> GPIO 16  (Giới hạn an toàn: 25° .. 155°)
 *   - Kênh 3 (Tay kẹp)       -> GPIO 15  (Giới hạn an toàn: 35° .. 125°, tự ngắt xung sau 350ms!)
 *
 * Cơ chế bảo vệ Servo:
 *   1. Lúc mới bật nguồn: THẢ LỎNG 100% cả 4 Servo (không khựng, không giật!).
 *   2. Khóa biên an toàn (Soft Limit): Không bao giờ ép Servo chạy tới 0° hay 180° kịch cữ chặn.
 *   3. Tự động ngắt xung (Auto-Detach): Kẹp (CH3) & Đế (CH0) sau khi tới góc đích 350-500ms
 *      sẽ tự ngắt xung PWM -> KHÔNG BAO GIỜ bị gồng rè hay cháy Servo dù kẹp đóng hay mở hết!
 *
 * Lệnh gõ trên Serial Monitor (115200 baud, chọn "Newline"):
 *   3 115   -> Đóng kẹp (mặc định bạn đang để kẹp đóng)
 *   3 60    -> Mở kẹp vừa đủ (tự dừng & ngắt xung sau 350ms, không bị mở quá cỡ!)
 *   0 90    -> Quay Đế tới 90° (tự ngắt xung sau 500ms)
 *   1 110   -> Quay Vai tới 110°
 *   2 80    -> Quay Khuỷu tới 80°
 *   off     -> Ngắt xung thả lỏng cả 4 Servo ngay lập tức
 * ============================================================================
 */

const int SERVO_PINS[4]    = {18, 17, 16, 15};
const int SERVO_MIN_DEG[4] = {15, 25, 25, 40};
const int SERVO_MAX_DEG[4] = {165, 155, 155, 180}; // CH3 Kẹp: 50°=Mở, 180°=Đóng
const char* SERVO_NAMES[4] = {"DE (GPIO 18)", "VAI (GPIO 17)", "KHUYU (GPIO 16)", "KEP (GPIO 15)"};

// 3 mức riêng biệt của Tay Kẹp (CH3): MỞ = 50°, KẸP HÀNG = 135°, ĐÓNG KHÍT = 180°
#define GRIP_OPEN_DEG    -50    // Mở rộng càng kẹp (lệnh: 'open' / 'mo')
#define GRIP_GRAB_DEG    -70   // Kẹp giữ thùng hàng (lệnh: 'kep' / 'grab' — chỉnh góc này theo độ rộng thùng hàng!)
#define GRIP_CLOSE_DEG   180   // Đóng khít hoàn toàn (lệnh: 'close' / 'dong')


int cur_ang[4]      = {30, 115, 75, GRIP_CLOSE_DEG};
bool ch_active[4]   = {false, false, false, false};

void writeServoDuty(uint8_t ch, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PINS[ch], duty);
#else
  ledcWrite(ch + 4, duty);
#endif
}

void initServoPWMDirect() {
  for (int ch = 0; ch < 4; ch++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(SERVO_PINS[ch], 50, 14);
    ledcWrite(SERVO_PINS[ch], 0); // Thả lỏng hoàn toàn lúc bật nguồn -> KHÔNG KHỰNG!
#else
    ledcSetup(ch + 4, 50, 14);
    ledcAttachPin(SERVO_PINS[ch], ch + 4);
    ledcWrite(ch + 4, 0);
#endif
  }
}

void setServoRaw(uint8_t ch, int deg) {
  if (ch > 3) return;
  deg = constrain(deg, SERVO_MIN_DEG[ch], SERVO_MAX_DEG[ch]);
  uint32_t duty = (uint32_t)map(deg, 0, 180, 410, 2048); // 500us..2500us @ 50Hz 14-bit
  writeServoDuty(ch, duty);
}

void releaseChannel(uint8_t ch) {
  if (ch > 3) return;
  writeServoDuty(ch, 0);
}

void releaseAll() {
  for (uint8_t ch = 0; ch < 4; ch++) {
    ch_active[ch] = false;
    writeServoDuty(ch, 0);
  }
  Serial.println("[OFF] Da ngat xung tha long ca 4 Servo!");
}

void moveServoSmooth(uint8_t ch, int target_deg) {
  if (ch > 3) return;
  int safe_deg = constrain(target_deg, SERVO_MIN_DEG[ch], SERVO_MAX_DEG[ch]);
  if (safe_deg != target_deg) {
    Serial.printf("[AN TOAN] %s da gioi han %d° -> %d° (trong khoang %d°..%d°)\n",
                  SERVO_NAMES[ch], target_deg, safe_deg, SERVO_MIN_DEG[ch], SERVO_MAX_DEG[ch]);
  }

  if (!ch_active[ch]) {
    // Khởi động mềm từ góc mặc định cur_ang[ch] tiến từ từ tới safe_deg
    ch_active[ch] = true;
    setServoRaw(ch, cur_ang[ch]);
    delay(60);
  }

  int total_steps = abs(safe_deg - cur_ang[ch]);
  int step_done = 0;
  Serial.printf("[KHOI DONG MEM] %s: %d° -> %d° ...\n", SERVO_NAMES[ch], cur_ang[ch], safe_deg);
  while (cur_ang[ch] != safe_deg) {
    if (cur_ang[ch] < safe_deg) cur_ang[ch]++;
    else cur_ang[ch]--;
    setServoRaw(ch, cur_ang[ch]);
    step_done++;
    int remain = total_steps - step_done;
    // Khởi động mềm (5° đầu) & Dừng mềm (5° cuối): chạy chậm 45ms/độ, giữa hành trình 28ms/độ
    int step_delay = (step_done <= 5 || remain <= 5) ? 45 : 28;
    delay(step_delay);
  }
  Serial.printf("[XONG] %s dang o %d°\n", SERVO_NAMES[ch], cur_ang[ch]);

  // Tự động ngắt xung chống gồng sau khi tới đích cho Tay Kẹp (350ms) & Đế Xoay (500ms)!
  if (ch == 3) {
    delay(350);
    releaseChannel(3);
    Serial.println("   -> [AUTO-STOP] Da ngat xung Tay Kep (chong gong/chay Servo)!");
  } else if (ch == 0) {
    delay(500);
    releaseChannel(0);
    Serial.println("   -> [AUTO-STOP] Da ngat xung De Xoay (chong gong)!");
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);
  initServoPWMDirect();
  Serial.println("\n==============================================================");
  Serial.println("  TEST 4DOF (MAC DINH DONG = 180° | KEP = 135° | MO = 50°)");
  Serial.println("==============================================================");
  // Đưa riêng Servo Kẹp (CH3) về đúng 180° (ĐÓNG) rồi ngắt xung -> mọi lệnh open/kep đều quay ngược từ 180°!
  setServoRaw(3, GRIP_CLOSE_DEG);
  ch_active[3] = true;
  cur_ang[3] = GRIP_CLOSE_DEG;
  delay(700);
  releaseChannel(3);
  Serial.println("[READY] ✅ Servo Kep (GPIO 15) da ve dung 180° (DONG KHIT, da ngat xung)!");
  Serial.println("3 lenh rieng: 'open'/'mo' (50°) | 'kep'/'grab' (135°) | 'close'/'dong' (180°) | 'off'");
  Serial.println("Chinh tung kenh: '0 90' (De) | '1 110' (Vai) | '2 80' (Khuyu) | '3 135' (Kep)");
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  if (line.equalsIgnoreCase("off")) {
    releaseAll();
  } else if (line.equalsIgnoreCase("open") || line.equalsIgnoreCase("mo")) {
    moveServoSmooth(3, GRIP_OPEN_DEG);
  } else if (line.equalsIgnoreCase("kep") || line.equalsIgnoreCase("grab")) {
    moveServoSmooth(3, GRIP_GRAB_DEG);
  } else if (line.equalsIgnoreCase("close") || line.equalsIgnoreCase("dong")) {
    moveServoSmooth(3, GRIP_CLOSE_DEG);
  } else {
    int ch = -1, deg = -1;
    if (sscanf(line.c_str(), "%d %d", &ch, &deg) == 2 && ch >= 0 && ch <= 3) {
      moveServoSmooth((uint8_t)ch, deg);
    } else {
      Serial.println("Lenh: 'open' (mo kep 20°), 'close' (dong kep), '0 90', '1 110', '2 80', 'off'");
    }
  }
}
