#define dirPin 18     //LOZ KIEN
#define stepPin 5
#define enablePin 8
#define homePin 32      // công tắc Home

long microStepsPerRev = 6400;          // microstep motor
float anglePerStep = 360.0 / microStepsPerRev;

float currentMotorAngle = 0;           // góc motor hiện tại
float gearRatio = 4.5;                 // tỷ số truyền motor → cánh tay

void setup() {
  pinMode(dirPin, OUTPUT);
  pinMode(stepPin, OUTPUT);
  pinMode(enablePin, OUTPUT);
  pinMode(homePin, INPUT_PULLUP);     // pull-up cho Home switch

  digitalWrite(enablePin, LOW);       // bật TB6600

  Serial.begin(115200);
  Serial.println("Nhap goc canh tay (VD: 90, 0, -45) hoac H de ve Home:");
}

void loop() {
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    if (input == "H" || input == "h") {
      goHome();
    } else {
      float targetArmAngle = input.toFloat(); // nhập góc cánh tay
      moveArmTo(targetArmAngle);
    }
  }
}

// Hàm quay cánh tay đến targetArmAngle
void moveArmTo(float targetArmAngle) {
  // Giới hạn góc nhập
  if (targetArmAngle > 0) targetArmAngle = 0;
  if (targetArmAngle < -50) targetArmAngle = -50;

  float motorTargetAngle = targetArmAngle * gearRatio;  // tính góc motor
  moveToAngle(motorTargetAngle);
}

// Hàm quay motor đến góc targetAngle
void moveToAngle(float targetAngle) {
  float delta = targetAngle - currentMotorAngle;
  long steps = abs(delta) / anglePerStep;

  // chọn hướng
  digitalWrite(dirPin, delta >= 0 ? HIGH : LOW);

  // quay từng bước
  for (long i = 0; i < steps; i++) {
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(300);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(300);
  }

  currentMotorAngle = targetAngle;  // cập nhật góc motor
  Serial.print("Canh tay hien tai = ");
  Serial.println(currentMotorAngle / gearRatio);  // hiển thị góc cánh tay
}

// Quay về Home và reset góc motor/cánh tay
void goHome() {
  Serial.println("Dang ve Home Khop2...");
  digitalWrite(dirPin, HIGH);
  unsigned long startTime = 0;
  bool sensorTriggered = false;
  while (true) {
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(600);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(600);

    if (digitalRead(homePin) == LOW) {
      if (!sensorTriggered) { sensorTriggered = true; startTime = millis(); }
      else if (millis()-startTime >= 100) break;
    } else { sensorTriggered=false; }
  }
  currentMotorAngle = 0;      
  Serial.println("Khop2 ve Home thanh cong");
}
