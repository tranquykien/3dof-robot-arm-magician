#include <TimerOne.h>
#include <Servo.h> 

// ================================================================
// ========== CẤU HÌNH TRỤC 1 (ĐẾ) ================================
// ================================================================
#define PWM1 4
#define DIR1_A 22
#define DIR1_B 24
#define HOME1_PIN 26
#define ENC1_A 2
#define ENC1_B 3

const float xungGoc1 = 2970; 
const float tySoTruyen1 = 4.5;       
const float degPerXung1 = 360.0 / (xungGoc1 * 4.0 * tySoTruyen1); 

// PID Trục 1
double Kp1 = 2.5, Ki1 = 0.05, Kd1 = 0.1;
#define MAX_PWM1 130      
#define MIN_PWM1 60       
#define HOMING_SPEED1 100 

// ================================================================
// ========== CẤU HÌNH TRỤC 2 (VAI) ===============================
// ================================================================
#define PWM2 5
#define DIR2_A 23
#define DIR2_B 25
#define HOME2_PIN 27
#define ENC2_A 20
#define ENC2_B 21

const float xungGoc2 = 1133; 
const float tySoTruyen2 = 4.5; 
const float degPerXung2 = 360.0 / (xungGoc2 * 4.0 * tySoTruyen2); 

// Dual PID Trục 2
#define KP2_UP 2.5     
#define KI2_UP 0.05  
#define KD2_UP 0.1   
#define MIN_PWM2_UP 140 
#define KP2_DOWN 1.5   
#define KI2_DOWN 0.0   
#define KD2_DOWN 0.2   
#define MIN_PWM2_DOWN 100 
#define MAX_PWM2 130       
#define HOMING_SPEED2 90   

// ================================================================
// ========== CẤU HÌNH TRỤC 3 (KHUỶU) =============================
// ================================================================
#define PWM3 6
#define DIR3_A 29
#define DIR3_B 31
#define HOME3_PIN 33
#define ENC3_A 18  
#define ENC3_B 19

const float xungGoc3 = 1133; 
const float tySoTruyen3 = 4.5; 
const float degPerXung3 = 360.0 / (xungGoc3 * 4.0 * tySoTruyen3); 

// PID Trục 3
#define Kp3 0.6    
#define Ki3 0.2    
#define Kd3 0.1    
#define MIN_PWM3_UP   110 
#define MIN_PWM3_DOWN 40  
#define MAX_PWM3 130       
#define HOMING_SPEED3 120 

// ================================================================
// ========== CẤU HÌNH TRỤC 4 (SERVO) =============================
// ================================================================
#define SERVO_PIN 7
Servo myServo4;
int servoAngleRaw = 180; 
float userAngle4 = 0;    

// ================================================================
// ========== BIẾN TOÀN CỤC CHUNG =================================
// ================================================================
volatile long xung1 = 0, xung2 = 0, xung3 = 0;
float T = 0.01; 

// Biến trạng thái
float setpoint1 = 0, currentAngle1 = 0;
float setpoint2 = 0, currentAngle2 = 0;
float setpoint3 = 0, currentAngle3 = 0;
bool isRunning1 = false, isRunning2 = false, isRunning3 = false;

// Biến PID riêng từng trục
double E1_0=0, E1_1=0, E1_2=0, Out1=0, LastOut1=0;
double E2_0=0, E2_1=0, E2_2=0, Out2=0, LastOut2=0;
double E3_0=0, E3_1=0, E3_2=0, Out3=0, LastOut3=0;

// Biến dynamic cho trục 2
double Kp2_dyn, Ki2_dyn, Kd2_dyn; 

String serialBuffer = "";

// Khai báo hàm
void DemXung1A(); void DemXung1B();
void DemXung2A(); void DemXung2B();
void DemXung3A(); void DemXung3B();
void ControlLoop(); 
void HandleCommand(String cmd);
void StartHoming1();
void StartHoming2();
void StartHoming3();
void StartHoming4(); // Mới
void StartHomingAll(); // Mới
void ActiveBrake2(); 

void setup() {
  Serial.begin(115200);

  // --- SETUP TRỤC 1 ---
  pinMode(PWM1, OUTPUT); pinMode(DIR1_A, OUTPUT); pinMode(DIR1_B, OUTPUT);
  pinMode(ENC1_A, INPUT_PULLUP); pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(HOME1_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC1_A), DemXung1A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC1_B), DemXung1B, CHANGE);

  // --- SETUP TRỤC 2 ---
  pinMode(PWM2, OUTPUT); pinMode(DIR2_A, OUTPUT); pinMode(DIR2_B, OUTPUT);
  pinMode(ENC2_A, INPUT_PULLUP); pinMode(ENC2_B, INPUT_PULLUP);
  pinMode(HOME2_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), DemXung2A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_B), DemXung2B, CHANGE);

  // --- SETUP TRỤC 3 ---
  pinMode(PWM3, OUTPUT); pinMode(DIR3_A, OUTPUT); pinMode(DIR3_B, OUTPUT);
  pinMode(ENC3_A, INPUT_PULLUP); pinMode(ENC3_B, INPUT_PULLUP);
  pinMode(HOME3_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC3_A), DemXung3A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC3_B), DemXung3B, CHANGE);

  // --- SETUP TRỤC 4 ---
  myServo4.attach(SERVO_PIN);
  myServo4.write(180); // Mặc định về Home (0 độ user)
  userAngle4 = 0;

  // --- TIMER CHUNG ---
  Timer1.initialize(10000); 
  Timer1.attachInterrupt(ControlLoop);

  analogWrite(PWM1, 0); analogWrite(PWM2, 0); analogWrite(PWM3, 0);
  delay(500);
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (serialBuffer.length() > 0) {
        HandleCommand(serialBuffer);
        serialBuffer = "";
      }
    } else {
      serialBuffer += ch;
    }
  }

  // Plotter
  Serial.print(setpoint1); Serial.print(","); Serial.print(currentAngle1); Serial.print(",");
  Serial.print(setpoint2); Serial.print(","); Serial.print(currentAngle2); Serial.print(",");
  Serial.print(setpoint3); Serial.print(","); Serial.print(currentAngle3); Serial.print(",");
  Serial.println(userAngle4); 
  delay(20);
}

void HandleCommand(String cmd) {
  cmd.trim(); cmd.toUpperCase();

  // === [MỚI] LỆNH HOME TỔNG (THEO TRÌNH TỰ 3 -> 2 -> 1 -> 4) ===
  if (cmd == "HOME") {
    StartHomingAll();
    return;
  }
  // ==============================================================

  // Các lệnh Home lẻ (để test riêng nếu cần)
  if (cmd == "H1") { StartHoming1(); return; }
  if (cmd == "H2") { StartHoming2(); return; }
  if (cmd == "H3") { StartHoming3(); return; }
  if (cmd == "H4") { StartHoming4(); return; }

  // Các lệnh SET vị trí
  if (cmd.startsWith("SET1 ")) {
    setpoint1 = cmd.substring(5).toFloat(); 
    isRunning1 = true; E1_0=0; E1_1=0; E1_2=0; LastOut1=0;
  }
  else if (cmd.startsWith("SET2 ")) {
    setpoint2 = cmd.substring(5).toFloat(); 
    isRunning2 = true; E2_0=0; E2_1=0; E2_2=0; LastOut2=0;
  }
  else if (cmd.startsWith("SET3 ")) {
    setpoint3 = cmd.substring(5).toFloat(); 
    isRunning3 = true; E3_0=0; E3_1=0; E3_2=0; LastOut3=0;
  }
  else if (cmd.startsWith("SET4 ")) {
    float val = cmd.substring(5).toFloat();
    val = constrain(val, 0, 180);
    userAngle4 = val;
    // Map ngược: 0->180, 180->0
    servoAngleRaw = 180 - (int)val;
    myServo4.write(servoAngleRaw); 
  }
}

// ================================================================
// ========== CONTROL LOOP (TIMER 10ms) ===========================
// ================================================================
void ControlLoop() {
  currentAngle1 = xung1 * degPerXung1; 
  currentAngle2 = xung2 * degPerXung2; 
  currentAngle3 = xung3 * degPerXung3; 

  // --- TRỤC 1 ---
  if (isRunning1) {
    E1_0 = setpoint1 - currentAngle1;
    if (abs(E1_0) < 0.2) {
      Out1 = 0; LastOut1 = 0; E1_0=0; E1_1=0; E1_2=0;
      digitalWrite(DIR1_A, LOW); digitalWrite(DIR1_B, LOW); analogWrite(PWM1, 0);
    } else {
      double alpha1 = 2*T*Kp1 + Ki1*T*T + 2*Kd1;
      double beta1  = T*T*Ki1 - 4*Kd1 - 2*T*Kp1;
      double gamma1 = 2*Kd1;
      Out1 = (alpha1*E1_0 + beta1*E1_1 + gamma1*E1_2 + 2*T*LastOut1) / (2*T);
      LastOut1 = Out1; E1_2 = E1_1; E1_1 = E1_0;

      double pwm = Out1;
      if (pwm > 0) pwm += MIN_PWM1; else if (pwm < 0) pwm -= MIN_PWM1;
      int finalPWM = constrain((int)pwm, -MAX_PWM1, MAX_PWM1);

      if (finalPWM > 0) { digitalWrite(DIR1_A, LOW); digitalWrite(DIR1_B, HIGH); analogWrite(PWM1, finalPWM); }
      else { digitalWrite(DIR1_A, HIGH); digitalWrite(DIR1_B, LOW); analogWrite(PWM1, -finalPWM); }
    }
  }

  // --- TRỤC 2 ---
  if (isRunning2) {
    E2_0 = setpoint2 - currentAngle2;
    if (abs(E2_0) < 0.2) {
      Out2 = 0; LastOut2 = 0; E2_0=0; E2_1=0; E2_2=0; ActiveBrake2(); 
    } else {
      if (E2_0 > 0) { Kp2_dyn = KP2_UP; Ki2_dyn = KI2_UP; Kd2_dyn = KD2_UP; } 
      else { Kp2_dyn = KP2_DOWN; Ki2_dyn = KI2_DOWN; Kd2_dyn = KD2_DOWN; }

      double alpha2 = 2*T*Kp2_dyn + Ki2_dyn*T*T + 2*Kd2_dyn;
      double beta2  = T*T*Ki2_dyn - 4*Kd2_dyn - 2*T*Kp2_dyn;
      double gamma2 = 2*Kd2_dyn;
      Out2 = (alpha2*E2_0 + beta2*E2_1 + gamma2*E2_2 + 2*T*LastOut2) / (2*T);
      LastOut2 = Out2; E2_2 = E2_1; E2_1 = E2_0;

      double pwm = Out2;
      if (pwm > 0) pwm += MIN_PWM2_UP; else if (pwm < 0) pwm -= MIN_PWM2_DOWN;
      int finalPWM = constrain((int)pwm, -MAX_PWM2, MAX_PWM2);

      if (finalPWM > 0) { digitalWrite(DIR2_A, HIGH); digitalWrite(DIR2_B, LOW); analogWrite(PWM2, finalPWM); }
      else if (finalPWM < 0) { digitalWrite(DIR2_A, LOW); digitalWrite(DIR2_B, HIGH); analogWrite(PWM2, -finalPWM); }
      else ActiveBrake2();
    }
  }

  // --- TRỤC 3 ---
  if (isRunning3) {
    E3_0 = setpoint3 - currentAngle3;
    if (abs(E3_0) < 0.2) {
      Out3 = 0; LastOut3 = 0; E3_0=0; E3_1=0; E3_2=0; 
      digitalWrite(DIR3_A, LOW); digitalWrite(DIR3_B, LOW); analogWrite(PWM3, 0); 
    } else {
      double alpha3 = 2*T*Kp3 + Ki3*T*T + 2*Kd3;
      double beta3  = T*T*Ki3 - 4*Kd3 - 2*T*Kp3;
      double gamma3 = 2*Kd3;
      Out3 = (alpha3*E3_0 + beta3*E3_1 + gamma3*E3_2 + 2*T*LastOut3) / (2*T);
      LastOut3 = Out3; E3_2 = E3_1; E3_1 = E3_0;

      double pwm = Out3;
      if (pwm > 0) pwm += MIN_PWM3_UP;  
      else if (pwm < 0) pwm -= MIN_PWM3_DOWN; 

      int finalPWM = constrain((int)pwm, -MAX_PWM3, MAX_PWM3);

      if (finalPWM > 0) { 
        digitalWrite(DIR3_A, HIGH); digitalWrite(DIR3_B, LOW); analogWrite(PWM3, finalPWM); 
      } else { 
        digitalWrite(DIR3_A, LOW); digitalWrite(DIR3_B, HIGH); analogWrite(PWM3, -finalPWM); 
      }
    }
  }
}

// ================================================================
// ========== HÀM HOMING ALL (SEQUENCE: 3 -> 2 -> 1 -> 4) =========
// ================================================================
void StartHomingAll() {
  Serial.println("=== START HOMING SEQUENCE: 3->2->1->4 ===");
  
  // Bước 1: Về Home Khớp 3
  StartHoming3();
  delay(500); // Nghỉ 0.5s cho ổn định

  // Bước 2: Về Home Khớp 2
  StartHoming2();
  delay(500);

  // Bước 3: Về Home Khớp 1
  StartHoming1();
  delay(500);

  // Bước 4: Về Home Khớp 4
  StartHoming4();

  Serial.println("=== HOMING SEQUENCE COMPLETE ===");
}

// --- CÁC HÀM HOMING LẺ ---

void StartHoming1() { 
  Serial.println("H1: Running..."); isRunning1 = false;
  digitalWrite(DIR1_A, HIGH); digitalWrite(DIR1_B, LOW); analogWrite(PWM1, HOMING_SPEED1);
  unsigned long t = millis();
  while (digitalRead(HOME1_PIN) == HIGH) { 
    if (millis() - t > 15000) { analogWrite(PWM1, 0); return; } 
  }
  // Delay 30ms chốt vị trí
  delay(30); 
  
  analogWrite(PWM1, 0); delay(500);
  xung1 = 0; currentAngle1 = 0; setpoint1 = 0;
  Serial.println("H1: Done."); isRunning1 = true; 
}

void StartHoming2() { 
  Serial.println("H2: Running..."); isRunning2 = false; 
  if (digitalRead(HOME2_PIN) == LOW) { 
    digitalWrite(DIR2_A, HIGH); digitalWrite(DIR2_B, LOW); 
    analogWrite(PWM2, HOMING_SPEED2); delay(500); ActiveBrake2(); delay(200);
  }
  unsigned long t = millis();
  digitalWrite(DIR2_A, LOW); digitalWrite(DIR2_B, HIGH); 
  analogWrite(PWM2, HOMING_SPEED2);
  while (digitalRead(HOME2_PIN) == HIGH) { if (millis() - t > 20000) { ActiveBrake2(); return; } }
  ActiveBrake2(); delay(200);
  digitalWrite(DIR2_A, HIGH); digitalWrite(DIR2_B, LOW); analogWrite(PWM2, 130);
  while(digitalRead(HOME2_PIN) == LOW) { delay(1); } delay(10); ActiveBrake2();
  xung2 = 0; currentAngle2 = 0; setpoint2 = 0;
  Serial.println("H2: Done."); isRunning2 = true;
}

void StartHoming3() { 
  Serial.println("H3: Running..."); isRunning3 = false; 
  digitalWrite(DIR3_A, HIGH); digitalWrite(DIR3_B, LOW); analogWrite(PWM3, HOMING_SPEED3);
  unsigned long t = millis();
  while (digitalRead(HOME3_PIN) == HIGH) { 
    if (millis() - t > 15000) { Serial.println("Timeout H3"); analogWrite(PWM3, 0); return; } 
  }
  analogWrite(PWM3, 0); delay(200);
  digitalWrite(DIR3_A, LOW); digitalWrite(DIR3_B, HIGH); analogWrite(PWM3, HOMING_SPEED3); 
  delay(50);
  analogWrite(PWM3, 0); digitalWrite(DIR3_A, LOW); digitalWrite(DIR3_B, LOW); delay(500);
  xung3 = 0; currentAngle3 = 0; setpoint3 = 0;
  Serial.println("H3: Done."); isRunning3 = true;
}

void StartHoming4() {
  Serial.println("H4: Running...");
  userAngle4 = 0;
  myServo4.write(180); // Servo về 180 (Tương ứng 0 độ User)
  Serial.println("H4: Done.");
}

void ActiveBrake2() { digitalWrite(DIR2_A, HIGH); digitalWrite(DIR2_B, HIGH); analogWrite(PWM2, 255); }

// ================================================================
// ========== NGẮT ENCODER ========================================
// ================================================================
void DemXung1A() { if (digitalRead(ENC1_A) == digitalRead(ENC1_B)) xung1++; else xung1--; }
void DemXung1B() { if (digitalRead(ENC1_A) != digitalRead(ENC1_B)) xung1++; else xung1--; }

void DemXung2A() { if (digitalRead(ENC2_A) == digitalRead(ENC2_B)) xung2++; else xung2--; }
void DemXung2B() { if (digitalRead(ENC2_A) != digitalRead(ENC2_B)) xung2++; else xung2--; }

void DemXung3A() { if (digitalRead(ENC3_A) == digitalRead(ENC3_B)) xung3++; else xung3--; }
void DemXung3B() { if (digitalRead(ENC3_A) != digitalRead(ENC3_B)) xung3++; else xung3--; }