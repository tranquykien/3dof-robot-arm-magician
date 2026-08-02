#define dirPin 23
#define stepPin 25
#define enablePin 8
#define homePin 31   // công tắc Home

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
  float motorTargetAngle = targetArmAngle * gearRatio;  // tính góc motor
  moveToAngle(motorTargetAngle);
}

// Hàm quay motor đến góc targetAngle
void moveToAngle(float targetAngle) {
  float delta = targetAngle - currentMotorAngle;
  long steps = abs(delta) / anglePerStep;

  // Chọn hướng quay (đã đảo chiều)
  digitalWrite(dirPin, delta >= 0 ? LOW : HIGH);

  for (long i = 0; i < steps; i++) {
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(300);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(300);
  }

  currentMotorAngle = targetAngle;  // cập nhật góc motor
  Serial.print("Canh tay hien tai = ");
  Serial.println(currentMotorAngle / gearRatio);
}

// Quay về Home và reset góc motor/cánh tay
void goHome() {
  Serial.println("Dang ve Home...");

  digitalWrite(dirPin, HIGH);  // đổi chiều nếu cần

  while (digitalRead(homePin) == HIGH) { // chưa chạm Home switch
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(600);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(600);
  }

  currentMotorAngle = 0;
  Serial.println("Da ve Home! Canh tay = 0 do");
}
