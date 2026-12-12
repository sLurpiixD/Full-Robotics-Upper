#include <Arduino.h>
#include <Servo.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

const byte SERVO_COUNT = 2;
const byte WIRE_CHANNELS = 17;
const byte FIRST_WRIST_CHANNEL = 15;
const byte servoPins[SERVO_COUNT] = {9, 10}; // Pitch, yaw on Arduino Uno.
Servo wristServos[SERVO_COUNT];

int servoPulseUs(float angle)
{
  // Match the ESP32 firmware's 544..2400 microsecond pulse range.
  return lroundf(544.0f + angle * (2400.0f - 544.0f) / 180.0f);
}

void readSerial();
void parseLine(char* buffer);
void moveServo(byte index, float dt);
float targetAngle[SERVO_COUNT];
float currentAngle[SERVO_COUNT];
float velocity[SERVO_COUNT];
float speedLimit[SERVO_COUNT];
float accelLimit[SERVO_COUNT];
float tauSec[SERVO_COUNT];

const unsigned long WATCHDOG_MS = 1000UL;
const float NEUTRAL_ANGLE = 0.0f;
const float MIN_ANGLE[SERVO_COUNT] = {15.0f, 65.0f};  // Pitch, yaw.
const float MAX_ANGLE[SERVO_COUNT] = {165.0f, 140.0f};

unsigned long lastPacketMs = 0;
unsigned long lastLoopMs = 0;
bool wristActive = false;
bool pwmSetupFailed = false;

char lineBuffer[320];
size_t lineIndex = 0;
bool lineOverflow = false;

void setup()
{
  Serial.begin(115200);
  Serial.setTimeout(0);

  for (byte i = 0; i < SERVO_COUNT; i++)
  {
    targetAngle[i] = constrain(NEUTRAL_ANGLE, MIN_ANGLE[i], MAX_ANGLE[i]);
    currentAngle[i] = constrain(NEUTRAL_ANGLE, MIN_ANGLE[i], MAX_ANGLE[i]);
    velocity[i] = 0.0f;
    speedLimit[i] = 45.0f;
    accelLimit[i] = 60.0f;
    tauSec[i] = 0.12f;
  }

  lastPacketMs = millis();
  lastLoopMs = millis();
}

void loop()
{
  readSerial();

  unsigned long now = millis();
  float dt = (now - lastLoopMs) / 1000.0f;
  if (now - lastLoopMs < 10) return;
  lastLoopMs = now;
  if (dt <= 0.0f || dt > 0.25f)
    dt = 0.02f;

  // Failsafe: no valid PC frame for 1 second -> ease back to neutral.
  // Only the channels from the last valid scope are neutralized.
  if (!wristActive) return;
  if (now - lastPacketMs > WATCHDOG_MS)
  {
    for (byte i = 0; i < SERVO_COUNT; i++)
    {
      targetAngle[i] = constrain(NEUTRAL_ANGLE, MIN_ANGLE[i], MAX_ANGLE[i]);
    }
  }

  for (byte i = 0; i < SERVO_COUNT; i++)
    moveServo(i, dt);
}

void readSerial()
{
  while (Serial.available() > 0)
  {
    char c = (char)Serial.read();
    if (c == '\n')
    {
      if (!lineOverflow && lineIndex > 0)
      {
        lineBuffer[lineIndex] = '\0';
        parseLine(lineBuffer);
      }
      lineIndex = 0;
      lineOverflow = false;
    }
    else if (c == '\0') lineOverflow = true;
    else if (c != '\r')
    {
      if (lineIndex < sizeof(lineBuffer) - 1)
        lineBuffer[lineIndex++] = c;
      else
        lineOverflow = true;
    }
  }
}

void parseLine(char* buffer)
{
  // Read-only probe. It must never attach PWM or refresh the watchdog.
  if (strcmp(buffer, "<WRIST?>") == 0)
  {
    if (!wristActive)
      Serial.println(pwmSetupFailed ? F("WRIST PWM ERROR") : F("WRIST IDLE"));
    else if (millis() - lastPacketMs > WATCHDOG_MS)
      Serial.println(F("WRIST TIMEOUT"));
    else
    {
      Serial.print(F("WRIST RX P"));
      Serial.print((int)targetAngle[0]);
      Serial.print(F(" Y"));
      Serial.print((int)targetAngle[1]);
      Serial.write('\n');
    }
    return;
  }
  const bool angles = strncmp(buffer, "<A,", 3) == 0;
  if (!angles && strncmp(buffer, "<C,", 3) != 0) return;
  const int fields = angles ? WIRE_CHANNELS + 4 : WIRE_CHANNELS * 3;
  long values[WIRE_CHANNELS * 3];
  unsigned checksum = 0;
  char* cursor = buffer + 3;
  for (int i = 0; i <= fields; ++i)
  {
    if (*cursor < '0' || *cursor > '9') return;
    char* end;
    errno = 0;
    long value = strtol(cursor, &end, 10);
    if (errno == ERANGE) return;
    if (i == fields)
    {
      if (*end != '>' || end[1] != 0 || value != checksum) return;
      break;
    }
    if (*end != ',') return;
    values[i] = value;
    checksum = (checksum + static_cast<unsigned>(value)) & 0xff;
    cursor = end + 1;
  }
  if (!angles)
  {
    for (byte i = 0; i < SERVO_COUNT; ++i)
    {
      int field = (FIRST_WRIST_CHANNEL + i) * 3;
      speedLimit[i] = constrain((float)values[field], 0.0f, 1000.0f);
      accelLimit[i] = constrain((float)values[field + 1], 0.0f, 10000.0f);
      tauSec[i] = constrain((float)values[field + 2] / 1000.0f, 0.01f, 5.0f);
    }
    return;
  }
  if (values[1] != 6 || values[2] != 32768L || values[3] != 1) return;

  for (byte i = 0; i < SERVO_COUNT; i++)
  {
    targetAngle[i] = constrain((float)values[4 + FIRST_WRIST_CHANNEL + i], MIN_ANGLE[i], MAX_ANGLE[i]);
    if (!wristActive)
    {
      currentAngle[i] = targetAngle[i];
      // Preload the first requested pulse before enabling the output.
      wristServos[i].writeMicroseconds(servoPulseUs(currentAngle[i]));
      if (wristServos[i].attach(servoPins[i]) == INVALID_SERVO)
      {
        pwmSetupFailed = true;
        while (i > 0) wristServos[--i].detach();
        return;
      }
    }
  }
  wristActive = true;
  lastPacketMs = millis();
}

void moveServo(byte index, float dt)
{
  float tau = constrain(tauSec[index], 0.01f, 5.0f);
  float alpha = 1.0f - exp(-dt / tau);
  float smoothed = currentAngle[index] + (targetAngle[index] - currentAngle[index]) * alpha;

  float diff = smoothed - currentAngle[index];
  float speed = constrain(speedLimit[index], 0.0f, 1000.0f);
  float accel = constrain(accelLimit[index], 0.0f, 10000.0f);
  float maxDeltaSpeed = accel * dt;

  float desiredVelocity = diff / dt;
  desiredVelocity = constrain(desiredVelocity, -speed, speed);

  if (desiredVelocity > velocity[index])
    velocity[index] = min(desiredVelocity, velocity[index] + maxDeltaSpeed);
  else
    velocity[index] = max(desiredVelocity, velocity[index] - maxDeltaSpeed);

  float step = velocity[index] * dt;
  if (fabs(step) > fabs(diff))
  {
    step = diff;
    velocity[index] = 0.0f;
  }

  currentAngle[index] = constrain(currentAngle[index] + step, MIN_ANGLE[index], MAX_ANGLE[index]);
  wristServos[index].writeMicroseconds(servoPulseUs(currentAngle[index]));
}
