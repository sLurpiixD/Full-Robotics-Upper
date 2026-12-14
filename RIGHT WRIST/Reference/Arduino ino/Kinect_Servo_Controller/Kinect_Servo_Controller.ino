/*
 * Kinect_Servo_Controller.ino
 * Arduino Mega @ 115200 baud
 *
 * Right wrist pitch on Mega D38 and yaw on D37.
 * Existing PC protocol: 17 wire slots; wrist angles occupy slots 15 and 16.
 * <A,SEQ,6,32768,1,A0,...,A16,CS>
 * <C,S0,A0,T0,...,S16,A16,T16,CS>
 * CS is the low byte of the sum of all integer fields.
 *
 * IMPORTANT: DS3225 servos must use an external 5-6 V supply capable of
 * several amps. Connect that supply ground to the Arduino Mega ground.
 * Do NOT power the servos from the Mega 5V pin or USB.
 */

#include <Servo.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

const byte SERVO_COUNT = 2;
const byte WIRE_CHANNELS = 17;
const byte FIRST_WRIST_CHANNEL = 15;
const byte servoPins[SERVO_COUNT] = {38, 37};
const float minAngle[SERVO_COUNT] = {40.0f, 72.0f};
const float maxAngle[SERVO_COUNT] = {160.0f, 130.0f};

// Right wrist pitch only: emulate 16:16 angular travel using 26:16 gears.
const byte PITCH_INDEX = 0; // Wire channel 15, Mega D38.
const float PITCH_DRIVER_TEETH = 26.0f;
const float PITCH_DRIVEN_TEETH = 16.0f;
const float PITCH_TARGET_RATIO = 16.0f / 16.0f;
const float PITCH_GEAR_FACTOR = PITCH_TARGET_RATIO * PITCH_DRIVEN_TEETH / PITCH_DRIVER_TEETH;
// Calibrated 1:1 reference: adjust these separately if the straight pose shifts.
const float PITCH_COMMAND_CENTER = 90.0f;
const float PITCH_SERVO_CENTER = 90.0f;

// Keep targets and smoothing in logical joint-command degrees.
// Convert only at the hardware boundary, including first attach and watchdog motion.
float servoOutputAngle(byte index, float logicalAngle)
{
  if (index != PITCH_INDEX)
    return logicalAngle;

  float servoAngle = PITCH_SERVO_CENTER +
    (logicalAngle - PITCH_COMMAND_CENTER) * PITCH_GEAR_FACTOR;
  return constrain(servoAngle, minAngle[index], maxAngle[index]);
}

Servo servos[SERVO_COUNT];

float targetAngle[SERVO_COUNT];
float currentAngle[SERVO_COUNT];
float velocity[SERVO_COUNT];
float speedLimit[SERVO_COUNT];
float accelLimit[SERVO_COUNT];
float tauSec[SERVO_COUNT];

const unsigned long WATCHDOG_MS = 1000UL;
const float NEUTRAL_ANGLE[SERVO_COUNT] = {40.0f, 90.0f};

unsigned long lastPacketMs = 0;
unsigned long lastLoopMs = 0;
bool wristActive = false;

char lineBuffer[320];
size_t lineIndex = 0;
bool lineOverflow = false;

void setup()
{
  Serial.begin(115200);
  Serial.setTimeout(0);

  for (byte i = 0; i < SERVO_COUNT; i++)
  {
    targetAngle[i] = NEUTRAL_ANGLE[i];
    currentAngle[i] = NEUTRAL_ANGLE[i];
    velocity[i] = 0.0f;
    speedLimit[i] = 120.0f;
    accelLimit[i] = 600.0f;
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
      targetAngle[i] = NEUTRAL_ANGLE[i];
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
  char* token = strtok(buffer, ",");
  if (token == NULL)
    return;

  if (strcmp(token, "<A") == 0)
    parseAngles();
  else if (strcmp(token, "<C") == 0)
    parseConfig();
}

void parseAngles()
{
  // SEQ, SCOPE, MASKLO, MASKHI, 17 angles, checksum.
  // Use 32-bit longs: MASKLO can be 65535, which does not fit AVR int.
  long values[WIRE_CHANNELS + 5];
  int count = 0;
  char* token;
  while ((token = strtok(NULL, ",")) != NULL && count < WIRE_CHANNELS + 5)
  {
    values[count++] = atol(token);
  }

  if (count != WIRE_CHANNELS + 5)
    return;

  long checksum = 0;
  for (int i = 0; i < WIRE_CHANNELS + 4; i++)
    checksum = (checksum + values[i]) & 0xFF;

  if (checksum != values[WIRE_CHANNELS + 4])
    return;

  if (values[1] != 6 || values[2] != 32768L || values[3] != 1)
    return;

  for (byte i = 0; i < SERVO_COUNT; i++)
  {
    targetAngle[i] = constrain((float)values[4 + FIRST_WRIST_CHANNEL + i], minAngle[i], maxAngle[i]);
    if (!wristActive)
    {
      currentAngle[i] = targetAngle[i];
      servos[i].write((int)round(servoOutputAngle(i, currentAngle[i])));
      servos[i].attach(servoPins[i]);
    }
  }
  wristActive = true;
  lastPacketMs = millis();
}

void parseConfig()
{
  long values[WIRE_CHANNELS * 3 + 1];
  int count = 0;
  char* token;
  while ((token = strtok(NULL, ",")) != NULL && count < WIRE_CHANNELS * 3 + 1)
  {
    values[count++] = atol(token);
  }

  if (count != WIRE_CHANNELS * 3 + 1)
    return;

  long checksum = 0;
  for (int i = 0; i < WIRE_CHANNELS * 3; i++)
    checksum = (checksum + values[i]) & 0xFF;

  if (checksum != values[WIRE_CHANNELS * 3])
    return;

  for (byte i = 0; i < SERVO_COUNT; i++)
  {
    int field = (FIRST_WRIST_CHANNEL + i) * 3;
    speedLimit[i] = constrain((float)values[field], 0.0f, 1000.0f);
    accelLimit[i] = constrain((float)values[field + 1], 0.0f, 10000.0f);
    tauSec[i] = constrain((float)values[field + 2] / 1000.0f, 0.01f, 5.0f);
  }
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

  currentAngle[index] = constrain(currentAngle[index] + step, minAngle[index], maxAngle[index]);
  servos[index].write((int)round(servoOutputAngle(index, currentAngle[index])));
}
