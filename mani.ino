// ================== الحساسات ==================
int sensors[6] = {A0, A1, A2, A3, A4, A5};
int s[6];

// ================== المعايرة ==================
int minValues[6];
int maxValues[6];

// ================== المحركات ==================
int in1 = 7;
int in2 = 8;
int in3 = 9;
int in4 = 10;

int ena = 5;
int enb = 6;

// ================== PID سريع ==================
float Kp = 22;
float Ki = 0.00;
float Kd = 16;

int error = 0;
int lastError = 0;

// ================== السرعات ==================
int baseSpeed      = 135;
int straightSpeed  = 190;
int curveSpeed     = 115;
int sharpTurnSpeed = 80;

float rightFactor = 0.95;

// ================== التوقف ==================
bool stopDetected = false;
unsigned long stopStart = 0;

// ================== GAP ==================
unsigned long lastSeenTime = 0;
int gapDelay = 70;

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(9600);

  for (int i = 0; i < 6; i++) {
    pinMode(sensors[i], INPUT);
  }

  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);

  pinMode(ena, OUTPUT);
  pinMode(enb, OUTPUT);

  // Calibration يدوي
  manualCalibrate();
}

// =====================================================
// LOOP
// =====================================================

void loop() {

  readSensors();

  // =====================================================
  // عداد الأسود
  // =====================================================

  int blackCount = 0;

  for (int i = 0; i < 6; i++) {
    if (s[i]) blackCount++;
  }

  // =====================================================
  // توقف عند المربع الأسود الحقيقي فقط
  // =====================================================

  bool centerBlack =
    s[1] && s[2] && s[3] && s[4];

  bool fullBlack =
    s[0] && s[1] && s[2] &&
    s[3] && s[4] && s[5];

  if (fullBlack && centerBlack) {

    if (!stopDetected) {

      stopDetected = true;
      stopStart = millis();
    }

    if (millis() - stopStart > 250) {

      moveMotors(0, 0);

      while (true);
    }

  } else {

    stopDetected = false;
  }

  // =====================================================
  // تجاهل CROSS
  // =====================================================

  if (blackCount >= 4) {

    moveMotors(baseSpeed, baseSpeed);

    return;
  }

  // =====================================================
  // GAP
  // =====================================================

  bool lost = true;

  for (int i = 0; i < 6; i++) {
    if (s[i]) lost = false;
  }

  if (!lost) {
    lastSeenTime = millis();
  }

  if (lost) {

    if (millis() - lastSeenTime < gapDelay) {

      moveMotors(baseSpeed, baseSpeed);

    } else {

      if (lastError > 0) {
        moveMotors(210, -180);
      } else {
        moveMotors(-180, 210);
      }
    }

    return;
  }

  // =====================================================
  // Error أدق بالنص
  // =====================================================

  error =
    (-8 * s[0]) +
    (-4 * s[1]) +
    (-1 * s[2]) +
    ( 1 * s[3]) +
    ( 4 * s[4]) +
    ( 8 * s[5]);

  // =====================================================
  // السرعة
  // =====================================================

  int currentBaseSpeed;

  if (abs(error) <= 1) {

    currentBaseSpeed = straightSpeed;

  } else if (abs(error) <= 4) {

    currentBaseSpeed = curveSpeed;

  } else {

    currentBaseSpeed = sharpTurnSpeed;
  }

  // =====================================================
  // PID
  // =====================================================

  int correction =
    (Kp * error) +
    (Kd * (error - lastError));

  lastError = error;

  int leftSpeed  = currentBaseSpeed + correction;
  int rightSpeed = currentBaseSpeed - correction;

  // =====================================================
  // Pivot Turn سريع
  // =====================================================

  if (abs(error) >= 4) {

    if (error > 0) {

      leftSpeed  = 230;
      rightSpeed = -180;

    } else {

      leftSpeed  = -180;
      rightSpeed = 230;
    }
  }

  // =====================================================
  // ضبط السرعات
  // =====================================================

  rightSpeed *= rightFactor;

  leftSpeed  = constrain(leftSpeed,  -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  moveMotors(leftSpeed, rightSpeed);
}

// =====================================================
// قراءة الحساسات
// =====================================================

void readSensors() {

  for (int i = 0; i < 6; i++) {

    int val = analogRead(sensors[i]);

    // حساسية أعلى للخط الأسود
    int threshold =
      minValues[i] +
      ((maxValues[i] - minValues[i]) * 0.45);

    s[i] = (val > threshold) ? 1 : 0;
  }
}

// =====================================================
// تحريك المحركات
// =====================================================

void moveMotors(int leftSpeed, int rightSpeed) {

  // LEFT
  if (leftSpeed >= 0) {

    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);

  } else {

    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);

    leftSpeed = -leftSpeed;
  }

  // RIGHT
  if (rightSpeed >= 0) {

    digitalWrite(in3, LOW);
    digitalWrite(in4, HIGH);

  } else {

    digitalWrite(in3, HIGH);
    digitalWrite(in4, LOW);

    rightSpeed = -rightSpeed;
  }

  analogWrite(ena, leftSpeed);
  analogWrite(enb, rightSpeed);
}

// =====================================================
// Calibration يدوي 5 ثواني
// =====================================================

void manualCalibrate() {

  for (int i = 0; i < 6; i++) {

    minValues[i] = 1023;
    maxValues[i] = 0;
  }

  unsigned long startTime = millis();

  // حرك الروبوت بإيدك يمين ويسار
  while (millis() - startTime < 5000) {

    for (int i = 0; i < 6; i++) {

      int val = analogRead(sensors[i]);

      if (val < minValues[i]) {
        minValues[i] = val;
      }

      if (val > maxValues[i]) {
        maxValues[i] = val;
      }
    }

    delay(5);
  }

  moveMotors(0, 0);
}
