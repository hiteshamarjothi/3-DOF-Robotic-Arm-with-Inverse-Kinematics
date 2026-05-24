#include <Servo.h>
#include <math.h>

Servo shoulder;
Servo elbow;

// Pins
const int IN1 = 3;
const int IN2 = 4;
const int EN  = 5;
const int SHOULDER_PIN = 9;
const int ELBOW_PIN = 10;

// Arm dimensions (cm)
const float L1 = 10.5;
const float L2 = 9.0;

// Base timing
const float MS_PER_DEG = 1.31;
const int   KICKSTART_MS = 150;
const float BASE_MIN = -90.0;
const float BASE_MAX =  90.0;

float currentBase = 0.0;

// previous joint angles (radians)
float prev_theta2 = 0.0;
float prev_theta3 = 0.0;

// ── safe angle difference ─────────────────────────────────────────
float angleDiff(float a, float b) {
  float d = a - b;
  while (d > PI) d -= 2.0 * PI;
  while (d < -PI) d += 2.0 * PI;
  return fabs(d);
}

// ── base rotation ─────────────────────────────────────────────────
void rotateBase(float targetAngle) {
  targetAngle = max(BASE_MIN, min(BASE_MAX, targetAngle));
  float diff = targetAngle - currentBase;
  if (abs(diff) < 3.0) return;

  int duration = (int)(abs(diff) * MS_PER_DEG);

  if (diff > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }

  digitalWrite(EN, HIGH);
  delay(KICKSTART_MS + duration);
  digitalWrite(EN, LOW);

  currentBase = targetAngle;
}

// ── smooth servo move ─────────────────────────────────────────────
void moveServos(int targetSh, int targetEl) {
  int curSh = shoulder.read();
  int curEl = elbow.read();

  int steps = max(abs(targetSh - curSh), abs(targetEl - curEl));
  steps = max(steps, 1);

  for (int i = 0; i <= steps; i++) {
    float t = (float)i / steps;
    shoulder.write((int)(curSh + (targetSh - curSh) * t));
    elbow.write((int)(curEl + (targetEl - curEl) * t));
    delay(10);
  }
}

// ── FULL IK ───────────────────────────────────────────────
void moveArm(float x, float y, float z) {

  // ── base ───────────────────────────────────────────────────────
  float baseAngle = atan2(y, x) * 180.0 / PI;

  // ── planar conversion ──────────────────────────────────────────
  float r = sqrt(x*x + y*y);
  float d2 = r*r + z*z;

  // ── cosine law ──────────────────────────────────────────────────
  float D = (d2 - L1*L1 - L2*L2) / (2.0 * L1 * L2);

  // only reject truly impossible geometry
  if (D > 1.0 || D < -1.0) {
    Serial.println("OUT_OF_RANGE");
    return;
  }

  // clamp for numerical safety
  if (D > 1.0) D = 1.0;
  if (D < -1.0) D = -1.0;

  // ── two IK solutions ───────────────────────────────────────────
  float sin_el_a = sqrt(1.0 - D*D);
  float sin_el_b = -sqrt(1.0 - D*D);

  float elR_a = atan2(sin_el_a, D);
  float elR_b = atan2(sin_el_b, D);

  auto compute_shoulder = [&](float elR) {
    return atan2(z, r) - atan2(L2 * sin(elR), L1 + L2 * cos(elR));
  };

  float shR_a = compute_shoulder(elR_a);
  float shR_b = compute_shoulder(elR_b);

  // ── choose smoothest solution ──────────────────────────────────
  float err_a = angleDiff(shR_a, prev_theta2) + angleDiff(elR_a, prev_theta3);
  float err_b = angleDiff(shR_b, prev_theta2) + angleDiff(elR_b, prev_theta3);

  float shR, elR;

  if (err_a < err_b) {
    shR = shR_a;
    elR = elR_a;
  } else {
    shR = shR_b;
    elR = elR_b;
  }

  prev_theta2 = shR;
  prev_theta3 = elR;

  // ── convert to degrees ─────────────────────────────────────────
  float shDeg = shR * 180.0 / PI;
  float elDeg = elR * 180.0 / PI;

  // ── IMPORTANT: servo mapping ONLY happens here ────────────────
  int servoSh = constrain((int)(190.0 - shDeg), 30, 170);
  int servoEl = constrain((int)(elDeg + 90), 0, 165);

  // ── execute ───────────────────────────────────────────────────
  rotateBase(baseAngle);
  moveServos(servoSh, servoEl);

  Serial.print("sh:"); Serial.print(servoSh);
  Serial.print(" el:"); Serial.print(servoEl);
  Serial.print(" base:"); Serial.println((int)baseAngle);
  Serial.println("OK");
}

// ── setup ─────────────────────────────────────────────────────────
void setup() {
  shoulder.attach(SHOULDER_PIN);
  elbow.attach(ELBOW_PIN);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(EN, OUTPUT);
  digitalWrite(EN, LOW);

  shoulder.write(100);
  elbow.write(82);

  currentBase = 0.0;
  prev_theta2 = 0.0;
  prev_theta3 = 0.0;

  Serial.begin(9600);
  Serial.println("READY");
  delay(2000);
}

// ── loop ──────────────────────────────────────────────────────────
void loop() {
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    int c1 = input.indexOf(',');
    int c2 = input.indexOf(',', c1 + 1);

    if (c1 != -1 && c2 != -1) {
      float x = input.substring(0, c1).toFloat();
      float y = input.substring(c1 + 1, c2).toFloat();
      float z = input.substring(c2 + 1).toFloat();
      moveArm(x, y, z);
    }
  }
}