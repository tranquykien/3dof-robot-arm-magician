#include <TimerOne.h>

// ==========================================
// ==== CẤU HÌNH CHÂN & THAM SỐ ============
// ==========================================
#define PWM 4
#define DIR1 22
#define DIR2 24
#define HOME_PIN 30  // Chân cảm biến Hall KY-003

// -- PID Tuning --
#define Kp 8.0   
#define Ki 0
#define Kd 0.5

// -- Cấu hình ma sát & Vùng chết --
#define MIN_PWM 50    
#define TOLERANCE 0.2
#define HOMING_SPEED 100 // Tốc độ quay về Home (0-255)

// ==========================================
// ==== BIẾN TOÀN CỤC =======================
// ==========================================
volatile long xung = 0;
float T = 0.01;  
float vitri = 0, vitriFilt = 0, vitrdat = 0;
bool isRunning = false; 

// Biến PID
double E = 0, E1 = 0, E2 = 0;
double Output = 0, LastOutput = 0;
double alpha, beta, gamma;

String serialBuffer = "";

// ==== THÔNG SỐ ENCODER (CHẾ ĐỘ 4X) ====
const float xungGoc = 1075; 
const float tySoTruyen = 4.5;       
const float degPerXung = 360.0 / (xungGoc * 4.0 * tySoTruyen); 

// ==== KALMAN FILTER ====
float kalman_x = 0.0;
float kalman_P = 1.0;
const float Q = 0.01;
const float R = 2.0;

void setup() {
  // Cấu hình chân Encoder
  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  
  // Cấu hình chân Home
  pinMode(HOME_PIN, INPUT_PULLUP); // KY-003 thường cần treo trở dương

  // Cấu hình Motor
  pinMode(PWM, OUTPUT);
  pinMode(DIR1, OUTPUT);
  pinMode(DIR2, OUTPUT);

  // Tắt motor ban đầu
  digitalWrite(DIR1, LOW);
  digitalWrite(DIR2, LOW);
  analogWrite(PWM, 0);

  Serial.begin(115200);
  delay(500);

  // Ngắt 4X cho độ chính xác cao nhất
  attachInterrupt(digitalPinToInterrupt(2), DemXungA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(3), DemXungB, CHANGE);

  Timer1.initialize(10000); 
  Timer1.attachInterrupt(PID);
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (serialBuffer.length() > 0) {
        handleSerialCommand(serialBuffer);
        serialBuffer = "";
      }
    } else {
      serialBuffer += ch;
    }
  }

  Serial.print(vitrdat);
  Serial.print(",");
  Serial.println(vitriFilt);
  delay(20);
}

void handleSerialCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase(); // Chuyển chữ hoa để so sánh dễ hơn

  // === [MỚI] LỆNH VỀ HOME ===
  if (cmd == "HOME") {
    StartHoming();
    return;
  }

  // === LỆNH CHẠY VỊ TRÍ ===
  float val = cmd.toFloat();
  if (val >= -3600 && val <= 3600) { // Mở rộng giới hạn nhập nếu cần
    vitrdat = val;
    isRunning = true; 
    // Reset PID khi có lệnh mới
    E = 0; E1 = 0; E2 = 0; LastOutput = 0;
  }
}

// ==========================================
// ==== HÀM CHẠY VỀ HOME (QUAY NGHỊCH) ======
// ==========================================
void StartHoming() {
  Serial.println("Dang ve Home Base...");
  
  // 1. Tạm ngắt PID để code này chiếm quyền điều khiển
  isRunning = false; 
  
  // 2. Quay nghịch (DIR1=HIGH, DIR2=LOW)
  digitalWrite(DIR1, HIGH);
  digitalWrite(DIR2, LOW);
  analogWrite(PWM, HOMING_SPEED);

  // 3. Chờ cho đến khi chạm cảm biến (Mức LOW) với cơ chế lọc nhiễu
  unsigned long startTimeLoop = millis();
  unsigned long sensorTriggerTime = 0;
  bool sensorTriggered = false;

  while (true) {
    // Bảo vệ motor: Nếu quá 15 giây không tìm thấy Home thì dừng
    if (millis() - startTimeLoop > 15000) {
      Serial.println("LOI: Timeout khong tim thay Home!");
      break; 
    }

    if (digitalRead(HOME_PIN) == LOW) { // Cảm biến Hall KY-003 phát hiện nam châm
      if (!sensorTriggered) {
        sensorTriggered = true;
        sensorTriggerTime = millis(); // Lưu thời điểm bắt đầu chạm
      } else if (millis() - sensorTriggerTime >= 80) { // Nếu giữ mức LOW liên tục >= 80ms
        break; // Thoát vòng lặp, đã xác nhận là Home
      }
    } else {
      sensorTriggered = false; // Nếu tín hiệu bị ngắt quãng, reset bộ đếm
    }
  }

  // 4. Dừng ngay lập tức
  analogWrite(PWM, 0);
  digitalWrite(DIR1, LOW);
  digitalWrite(DIR2, LOW);
  delay(80); // Chờ ổn định quán tính

  // 5. RESET GỐC TỌA ĐỘ
  xung = 0;
  vitri = 0;
  vitriFilt = 0;
  kalman_x = 0;
  vitrdat = 0; 
  E = 0; E1 = 0; E2 = 0; LastOutput = 0;

  Serial.println("Base da ve Home. Vi tri = 0.");
  
  // 6. Bật lại PID
  isRunning = true;
}
// ==========================================
// ==== CÁC HÀM XỬ LÝ XUNG & PID ============
// ==========================================

void DemXungA() {
  bool A = digitalRead(2);
  bool B = digitalRead(3);
  if (A == B) xung++; else xung--; // Đảo chiều ở đây nếu bị ngược
}

void DemXungB() {
  bool A = digitalRead(2);
  bool B = digitalRead(3);
  if (A != B) xung++; else xung--; // Đảo chiều ở đây nếu bị ngược
}

float kalmanUpdate(float measurement) {
  kalman_P += Q;
  float K = kalman_P / (kalman_P + R);
  kalman_x += K * (measurement - kalman_x);
  kalman_P *= (1 - K);
  return kalman_x;
}

void PID() {
  vitri = xung * degPerXung;       
  vitriFilt = kalmanUpdate(vitri); 

  // Nếu chưa chạy hoặc đang Homing thì thoát
  if (!isRunning) {
    return;
  }

  E = vitrdat - vitriFilt;

  if (abs(E) < TOLERANCE) {
      Output = 0; LastOutput = 0; E1 = 0; E2 = 0;
      digitalWrite(DIR1, LOW); digitalWrite(DIR2, LOW); analogWrite(PWM, 0);
      return; 
  }

  alpha = 2 * T * Kp + Ki * T * T + 2 * Kd;
  beta  = T * T * Ki - 4 * Kd - 2 * T * Kp;
  gamma = 2 * Kd;

  Output = (alpha * E + beta * E1 + gamma * E2 + 2 * T * LastOutput) / (2 * T);
  
  LastOutput = Output;
  E2 = E1; E1 = E;

  double motorPWM = Output;
  if (motorPWM > 0) motorPWM += MIN_PWM;
  else if (motorPWM < 0) motorPWM -= MIN_PWM;

  int finalPWM = constrain(motorPWM, -150, 150);

  if (finalPWM > 0) {
    digitalWrite(DIR1, LOW); digitalWrite(DIR2, HIGH); analogWrite(PWM, finalPWM);
  } else {
    digitalWrite(DIR1, HIGH); digitalWrite(DIR2, LOW); analogWrite(PWM, -finalPWM);
  } 
}