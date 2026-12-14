// Arduino Wrist Servo V5
#include <Servo.h>

// Pin mapping must match Form1.cs:
//   Servo 1 (Pin 3) = Flexion (+) / Extension (-)
//   Servo 2 (Pin 5) = Radial Deviation (+) / Ulnar Deviation (-)
const int FLEX_EXT_PIN = 3;
const int DEVIATION_PIN = 5;

const long BAUD_RATE = 115200;

// Extension: 40 deg, Neutral: 90 deg, Flexion: 160 deg
const int FLEX_MIN = 40;
const int FLEX_MAX = 160;
const int FLEX_CENTER = 90;

// Ulnar: 50 deg, Neutral: 90 deg, Radial: 118 deg
const int DEV_MIN = 50;
const int DEV_MAX = 118;
const int DEV_CENTER = 90;

// Speed limit (slew rate): max 1 degree every 10 ms (~100 deg/sec)
const unsigned long SLEW_INTERVAL_MS = 10;
const int MAX_STEP_DEG = 1;

int currentFlex = FLEX_CENTER;
int currentDev = DEV_CENTER;
int targetFlex = FLEX_CENTER;
int targetDev = DEV_CENTER;
unsigned long lastSlewMs = 0;

Servo servoFlexExt;
Servo servoDeviation;

char rxBuf[32];
uint8_t rxIdx = 0;
bool ledState = false;

void moveServos(int flexAngle, int devAngle) {
  targetFlex = constrain(flexAngle, FLEX_MIN, FLEX_MAX);
  targetDev = constrain(devAngle, DEV_MIN, DEV_MAX);

  ledState = !ledState;
  digitalWrite(LED_BUILTIN, ledState ? HIGH : LOW);

  Serial.print(F("OK,"));
  Serial.print(targetFlex);
  Serial.print(',');
  Serial.println(targetDev);
}

void updateServoSlew() {
  unsigned long now = millis();
  if (now - lastSlewMs < SLEW_INTERVAL_MS) return;
  lastSlewMs = now;

  if (currentFlex < targetFlex) {
    currentFlex = min(currentFlex + MAX_STEP_DEG, targetFlex);
    servoFlexExt.write(currentFlex);
  } else if (currentFlex > targetFlex) {
    currentFlex = max(currentFlex - MAX_STEP_DEG, targetFlex);
    servoFlexExt.write(currentFlex);
  }

  if (currentDev < targetDev) {
    currentDev = min(currentDev + MAX_STEP_DEG, targetDev);
    servoDeviation.write(currentDev);
  } else if (currentDev > targetDev) {
    currentDev = max(currentDev - MAX_STEP_DEG, targetDev);
    servoDeviation.write(currentDev);
  }
}

void runTestSweep() {
  servoFlexExt.write(FLEX_CENTER);
  servoDeviation.write(DEV_CENTER);
  delay(250);

  servoFlexExt.write(60);
  delay(300);
  servoFlexExt.write(120);
  delay(300);
  servoFlexExt.write(FLEX_CENTER);
  delay(250);

  servoDeviation.write(60);
  delay(300);
  servoDeviation.write(120);
  delay(300);
  servoDeviation.write(DEV_CENTER);

  Serial.println(F("OK,TEST_DONE"));
}

void processLine(char* line) {
  if (strcmp(line, "TEST") == 0) {
    runTestSweep();
    return;
  }

  // Expected format: S,<flex>,<dev> (also accepts <flex>,<dev>)
  char* p = line;
  if (p[0] == 'S' || p[0] == 's') {
    p++;
    if (*p == ',') p++;
  }

  char* comma = strchr(p, ',');
  if (comma == NULL) {
    Serial.print(F("ERR,FMT:"));
    Serial.println(line);
    return;
  }

  *comma = '\0';
  int flexAngle = atoi(p);
  int devAngle = atoi(comma + 1);

  moveServos(flexAngle, devAngle);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  servoFlexExt.attach(FLEX_EXT_PIN);
  servoDeviation.attach(DEVIATION_PIN);

  servoFlexExt.write(FLEX_CENTER);
  servoDeviation.write(DEV_CENTER);

  Serial.begin(BAUD_RATE);
  Serial.println(F("READY"));
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\n' || c == '\r') {
      if (rxIdx > 0) {
        rxBuf[rxIdx] = '\0';
        processLine(rxBuf);
        rxIdx = 0;
      }
    } else if (rxIdx < sizeof(rxBuf) - 1) {
      rxBuf[rxIdx++] = c;
    } else {
      // Overflow protection: reset buffer
      rxIdx = 0;
    }
  }

  updateServoSlew();
}
