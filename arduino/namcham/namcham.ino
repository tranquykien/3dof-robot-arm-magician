#include <TimerOne.h>

// ==========================================
// ==== NAM CHÂM (RELAY) - MỚI THÊM =====
// ==========================================
#define RELAY_PIN 9   // Đổi sang chân 9 để tránh trùng chân 8 (Enable Khớp 2)

// ==========================================
// ==== BASE (DC motor + PID + Encoder) =====
// ==========================================
#define PWM 4
#define DIR1 22
#define DIR2 24
#define HOME_PIN_BASE 30  // cảm biến Hall KY-003

// PID Parameters
#define Kp 8.0   
#define Ki 0
#define Kd 0.5

#define MIN_PWM 50    
#define TOLERANCE 0.2
#define HOMING_SPEED 100
void moveStepperTo(float targetAngle); // Khớp 2
void moveArm1To(float targetAngle);  // Khớp 1
volatile long xung = 0;
float T = 0.01;  
float vitri = 0, vitriFilt = 0, vitrdat = 0;
bool isRunning = false; 

double E=0,E1=0,E2=0,LastOutput=0;
double alpha, beta, gamma;

// Encoder & Kalman filter
const float xungGoc = 1077; 
const float tySoTruyen = 4.5;       
const float degPerXung = 360.0 / (xungGoc * 4.0 * tySoTruyen); 
float kalman_x = 0.0;
float kalman_P = 1.0;
const float Q = 0.01;
const float R = 2.0;

// ==========================================
// ==== KHỚP 2 (Stepper Motor) =============
// ==========================================
#define stepPin2 5
#define dirPin2 18
#define enablePin2 8
#define homePin2 32

float anglePerStepMotor2 = 360.0 / 6400; // microstep
float currentStepAngle2 = 0;
float gearRatio2 = 4.5; // tỉ số truyền motor → khớp 2

// ==========================================
// ==== KHỚP 1 (Stepper Motor) =============
// ==========================================
#define dirPin1 23
#define stepPin1 25
#define enablePin1 7
#define homePin1 31

long microStepsPerRev1 = 6400;          
float anglePerStep1 = 360.0 / microStepsPerRev1;
float currentMotorAngle1 = 0;
float gearRatio1 = 4.5; // tỉ số truyền motor → khớp 1

// ==========================================
// ==== SERIAL BUFFER =======================
// ==========================================
String serialBuffer = "";

// ==========================================
// ==== SETUP ===============================
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(500);

  // --- SETUP RELAY (NAM CHÂM) ---
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW); // Mặc định tắt

  // Base: Encoder
  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  pinMode(PWM, OUTPUT);
  pinMode(DIR1, OUTPUT);
  pinMode(DIR2, OUTPUT);
  digitalWrite(DIR1, LOW);
  digitalWrite(DIR2, LOW);
  analogWrite(PWM,0);
  attachInterrupt(digitalPinToInterrupt(2), DemXungA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(3), DemXungB, CHANGE);
  Timer1.initialize(10000);
  Timer1.attachInterrupt(PID);
  pinMode(HOME_PIN_BASE, INPUT_PULLUP);

  // Khớp 2
  pinMode(stepPin2, OUTPUT);
  pinMode(dirPin2, OUTPUT);
  pinMode(enablePin2, OUTPUT);
  pinMode(homePin2, INPUT_PULLUP);
  digitalWrite(enablePin2, LOW);

  // Khớp 1
  pinMode(stepPin1, OUTPUT);
  pinMode(dirPin1, OUTPUT);
  pinMode(enablePin1, OUTPUT);
  pinMode(homePin1, INPUT_PULLUP);
  digitalWrite(enablePin1, LOW);

  Serial.println("Ready. Lenh: Base,K1,K2 | H | HUT | U");
}

// ==========================================
// ==== LOOP ================================
// ==========================================
void loop() {
  while(Serial.available()) {
    char ch = Serial.read();
    if(ch=='\n' || ch=='\r') {
      if(serialBuffer.length()>0) {
        handleSerialCommand(serialBuffer);
        serialBuffer="";
      }
    } else {
      serialBuffer += ch;
    }
  }
}

// ==========================================
// ==== XỬ LÝ LỆNH SERIAL (ĐÃ CẬP NHẬT) ====
// ==========================================
void handleSerialCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();

  // --- XỬ LÝ NAM CHÂM (MỚI THÊM) ---
  if (cmd == "HUT") {
    digitalWrite(RELAY_PIN, HIGH);
    Serial.println("done hut"); // Gửi đúng chuỗi bạn yêu cầu
    return;
  }
  
  if (cmd == "U") {
    digitalWrite(RELAY_PIN, LOW);
    Serial.println("done nha"); // Gửi phản hồi khi nhả
    return;
  }

  // --- TRƯỜNG HỢP VỀ HOME ---
  if(cmd=="H") {
    Serial.println("Dang ve Home...");
    goHome2();    
    goHome1();    
    goHomeBase(); 
    Serial.println("Da ve Home ca 3 khop");
    Serial.println("DONE"); 
  } 
  // --- TRƯỜNG HỢP DI CHUYỂN ---
  else {
    int commaIndex1 = cmd.indexOf(',');
    int commaIndex2 = cmd.lastIndexOf(',');
    
    if(commaIndex1 != -1 && commaIndex2 != -1 && commaIndex1 != commaIndex2) {
      float baseTarget = cmd.substring(0,commaIndex1).toFloat();
      float khop1Target = cmd.substring(commaIndex1+1, commaIndex2).toFloat();
      float khop2Target = cmd.substring(commaIndex2+1).toFloat();

      // 1. Kiểm tra giới hạn cứng Khớp 1
      if(khop1Target < 0 || khop1Target > 100){
        Serial.println("LOI: Khop 1 phai tu 0 den 100 do!");
        Serial.println("DONE"); 
        return;
      }

      // 2. Tính giới hạn động cho Khớp 2
      float dynamicMinJ2 = 0;
      if (khop1Target <= 20) {
        dynamicMinJ2 = -43.0 + (khop1Target * (-90.0 - (-43.0)) / 20.0);
      } 
      else {
        float deltaAngle = khop1Target - 20.0;
        float rangeAngle = 90.0 - 20.0; 
        dynamicMinJ2 = -90.0 + (deltaAngle * (-60.0 - (-90.0)) / rangeAngle);
      }

      // 3. Kiểm tra Khớp 2
      if(khop2Target > 0 || khop2Target < dynamicMinJ2){
        Serial.print("LOI: Khop 2 out of range. Min: ");
        Serial.println(dynamicMinJ2);
        Serial.println("DONE"); 
        return; 
      }

      // 4. Thực thi 
      vitrdat = baseTarget; 
      isRunning = true;
      E=E1=E2=LastOutput=0;

      moveArm1To(khop1Target); 
      moveStepperTo(khop2Target); 

      // Chờ Base ổn định
      unsigned long startTime = millis();
      while(abs(vitrdat - vitriFilt) > 1.0) { 
        if(millis() - startTime > 5000) break; 
        delay(10); 
      }

      Serial.print("CHAP NHAN -> Base: "); Serial.print(baseTarget);
      Serial.print(" | K1: "); Serial.print(khop1Target);
      Serial.print(" | K2: "); Serial.println(khop2Target);

      Serial.println("DONE"); 

    } else {
      Serial.println("Loi cu phap");
      Serial.println("DONE"); 
    }
  }
}

// ==========================================
// ==== HOMING ==============================
// ==========================================
void goHomeBase() {
  Serial.println("Dang ve Home Base...");
  isRunning = false;
  digitalWrite(DIR1,HIGH);
  digitalWrite(DIR2,LOW);
  analogWrite(PWM,HOMING_SPEED);

  unsigned long startTime = 0;
  bool sensorTriggered = false;

  while(true) {
    if(digitalRead(HOME_PIN_BASE)==LOW) { 
      if(!sensorTriggered){
        sensorTriggered = true;
        startTime = millis(); 
      } else if(millis() - startTime >= 80){ 
        break;
      }
    } else {
      sensorTriggered = false;
    }
  }

  analogWrite(PWM,0);
  digitalWrite(DIR1,LOW);
  digitalWrite(DIR2,LOW);
  delay(80); 

  xung=0; vitri=0; vitriFilt=0; kalman_x=0;
  vitrdat=0; E=E1=E2=LastOutput=0;

  Serial.println("Base ve Home thanh cong");
  isRunning = true;
}

void goHome2() {
  Serial.println("Dang ve Home Khop2...");
  digitalWrite(dirPin2, HIGH);
  unsigned long startTime = 0;
  bool sensorTriggered = false;
  while (true) {
    digitalWrite(stepPin2, HIGH);
    delayMicroseconds(600);
    digitalWrite(stepPin2, LOW);
    delayMicroseconds(600);

    if (digitalRead(homePin2) == LOW) {
      if (!sensorTriggered) { sensorTriggered = true; startTime = millis(); }
      else if (millis()-startTime >= 100) break;
    } else { sensorTriggered=false; }
  }
  currentStepAngle2 = 0;
  Serial.println("Khop2 ve Home thanh cong");
}

void goHome1() {
  Serial.println("Dang ve Home Khop1...");
  digitalWrite(dirPin1, HIGH);
  unsigned long startTime = 0;
  bool sensorTriggered = false;
  while(true){
    digitalWrite(stepPin1,HIGH);
    delayMicroseconds(600);
    digitalWrite(stepPin1,LOW);
    delayMicroseconds(600);

    if(digitalRead(homePin1)==LOW){
      if(!sensorTriggered){ sensorTriggered=true; startTime=millis(); }
      else if(millis()-startTime >= 360) break;
    } else { sensorTriggered=false; }
  }
  currentMotorAngle1 = 0;
  Serial.println("Khop1 ve Home thanh cong");
}

// ==========================================
// ==== STEP MOTOR ==========================
// ==========================================
void moveStepperTo(float targetAngle){
  float delta = targetAngle - currentStepAngle2;
  long steps = abs(delta) * gearRatio2 / anglePerStepMotor2;
  digitalWrite(dirPin2, delta>=0 ? HIGH : LOW);

  for(long i=0;i<steps;i++){
    digitalWrite(stepPin2,HIGH);
    delayMicroseconds(300);
    digitalWrite(stepPin2,LOW);
    delayMicroseconds(300);
  }
  currentStepAngle2 = targetAngle;
}

void moveArm1To(float targetAngle){
  if(targetAngle<0) targetAngle=0;
  if(targetAngle>100) targetAngle=100;
  float motorTarget = targetAngle*gearRatio1;
  float delta = motorTarget - currentMotorAngle1;
  long steps = abs(delta)/anglePerStep1;
  digitalWrite(dirPin1, delta>=0 ? LOW : HIGH);
  for(long i=0;i<steps;i++){
    digitalWrite(stepPin1,HIGH);
    delayMicroseconds(300);
    digitalWrite(stepPin1,LOW);
    delayMicroseconds(300);
  }
  currentMotorAngle1 = motorTarget;
}

// ==========================================
// ==== ENCODER & PID BASE ==================
// ==========================================
void DemXungA(){ bool A=digitalRead(2); bool B=digitalRead(3); if(A==B)xung++;else xung--;}
void DemXungB(){ bool A=digitalRead(2); bool B=digitalRead(3); if(A!=B)xung++;else xung--;}

float kalmanUpdate(float measurement){
  kalman_P += Q;
  float K = kalman_P/(kalman_P+R);
  kalman_x += K*(measurement - kalman_x);
  kalman_P *= (1-K);
  return kalman_x;
}

void PID(){
  vitri = xung*degPerXung;
  vitriFilt = kalmanUpdate(vitri);
  if(!isRunning) return;

  E = vitrdat - vitriFilt;
  if(abs(E)<TOLERANCE){
    analogWrite(PWM,0);
    digitalWrite(DIR1,LOW);
    digitalWrite(DIR2,LOW);
    return;
  }

  alpha = 2*T*Kp + Ki*T*T + 2*Kd;
  beta  = T*T*Ki - 4*Kd - 2*T*Kp;
  gamma = 2*Kd;
  double Output = (alpha*E + beta*E1 + gamma*E2 + 2*T*LastOutput)/(2*T);

  LastOutput = Output;
  E2=E1; E1=E;

  double motorPWM = Output;
  if(motorPWM>0) motorPWM+=MIN_PWM;
  else if(motorPWM<0) motorPWM-=MIN_PWM;

  int finalPWM = constrain(motorPWM,-150,150);
  if(finalPWM>0){ digitalWrite(DIR1,LOW); digitalWrite(DIR2,HIGH); analogWrite(PWM,finalPWM);}
  else{ digitalWrite(DIR1,HIGH); digitalWrite(DIR2,LOW); analogWrite(PWM,-finalPWM);}
}