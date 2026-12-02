/*
 * CODE TEST NHANH 4 ĐỘNG CƠ TB6612FNG TRÊN MẠCH PCB AGV (ESP32-S3)
 * LƯU Ý BẮT BUỘC TRONG ARDUINO IDE:
 *   Tools -> PSRAM -> Chọn "Disabled" (để giải phóng GPIO 35 & GPIO 36 cho Motor 2)
 *
 * Mở Serial Monitor (115200 baud) và gõ các phím sau để kiểm tra từng bánh:
 *   '1' : Quay tiến Motor 1 (Trước - Trái) trong 1.5s
 *   '2' : Quay tiến Motor 2 (Trước - Phải) trong 1.5s
 *   '3' : Quay tiến Motor 3 (Sau - Trái) trong 1.5s
 *   '4' : Quay tiến Motor 4 (Sau - Phải) trong 1.5s
 *   'W' : Cả 4 bánh quay TIẾN
 *   'S' : Cả 4 bánh quay LÙI
 *   'X' : DỪNG TẤT CẢ
 */

#define M1_PWM_PIN  21   // Trước - Trái
#define M1_IN1_PIN  48
#define M1_IN2_PIN  47

#define M2_PWM_PIN  36   // Trước - Phải (Cần tắt PSRAM)
#define M2_IN1_PIN  45
#define M2_IN2_PIN  35   // (Cần tắt PSRAM)

#define M3_PWM_PIN  38   // Sau - Trái
#define M3_IN1_PIN  40
#define M3_IN2_PIN  39

#define M4_PWM_PIN  2    // Sau - Phải
#define M4_IN1_PIN  41
#define M4_IN2_PIN  42

const int TEST_PWM = 160; // Tốc độ test (0..255)

void setMotor(int pwmPin, int in1Pin, int in2Pin, int speed) {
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

void stopAll() {
  setMotor(M1_PWM_PIN, M1_IN1_PIN, M1_IN2_PIN, 0);
  setMotor(M2_PWM_PIN, M2_IN1_PIN, M2_IN2_PIN, 0);
  setMotor(M3_PWM_PIN, M3_IN1_PIN, M3_IN2_PIN, 0);
  setMotor(M4_PWM_PIN, M4_IN1_PIN, M4_IN2_PIN, 0);
}

void setup() {
  Serial.begin(115200);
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
  stopAll();
  delay(500);
  Serial.println("\n=== SAN SANG TEST 4 MOTOR TB6612FNG ===");
  Serial.println("Go phim: 1, 2, 3, 4 (test tung banh) | W (Tien) | S (Lui) | X (Dung)");
}

void loop() {
  if (Serial.available()) {
    char c = toupper(Serial.read());
    if (c == '1') {
      Serial.println("[TEST] Quay Motor 1 (Truoc-Trai)...");
      stopAll();
      setMotor(M1_PWM_PIN, M1_IN1_PIN, M1_IN2_PIN, TEST_PWM);
      delay(1500);
      stopAll();
    } else if (c == '2') {
      Serial.println("[TEST] Quay Motor 2 (Truoc-Phai)...");
      stopAll();
      setMotor(M2_PWM_PIN, M2_IN1_PIN, M2_IN2_PIN, TEST_PWM);
      delay(1500);
      stopAll();
    } else if (c == '3') {
      Serial.println("[TEST] Quay Motor 3 (Sau-Trai)...");
      stopAll();
      setMotor(M3_PWM_PIN, M3_IN1_PIN, M3_IN2_PIN, TEST_PWM);
      delay(1500);
      stopAll();
    } else if (c == '4') {
      Serial.println("[TEST] Quay Motor 4 (Sau-Phai)...");
      stopAll();
      setMotor(M4_PWM_PIN, M4_IN1_PIN, M4_IN2_PIN, TEST_PWM);
      delay(1500);
      stopAll();
    } else if (c == 'W') {
      Serial.println("[TEST] Ca 4 banh TIEN!");
      setMotor(M1_PWM_PIN, M1_IN1_PIN, M1_IN2_PIN, TEST_PWM);
      setMotor(M2_PWM_PIN, M2_IN1_PIN, M2_IN2_PIN, TEST_PWM);
      setMotor(M3_PWM_PIN, M3_IN1_PIN, M3_IN2_PIN, TEST_PWM);
      setMotor(M4_PWM_PIN, M4_IN1_PIN, M4_IN2_PIN, TEST_PWM);
    } else if (c == 'S') {
      Serial.println("[TEST] Ca 4 banh LUI!");
      setMotor(M1_PWM_PIN, M1_IN1_PIN, M1_IN2_PIN, -TEST_PWM);
      setMotor(M2_PWM_PIN, M2_IN1_PIN, M2_IN2_PIN, -TEST_PWM);
      setMotor(M3_PWM_PIN, M3_IN1_PIN, M3_IN2_PIN, -TEST_PWM);
      setMotor(M4_PWM_PIN, M4_IN1_PIN, M4_IN2_PIN, -TEST_PWM);
    } else if (c == 'X') {
      Serial.println("[TEST] DUNG TAT CA!");
      stopAll();
    }
  }
}
