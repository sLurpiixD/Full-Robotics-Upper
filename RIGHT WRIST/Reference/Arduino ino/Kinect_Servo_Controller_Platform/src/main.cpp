#include <Arduino.h>
#include <driver/ledc.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

const byte SERVO_COUNT = 2;
const byte WIRE_CHANNELS = 17;
const byte FIRST_WRIST_CHANNEL = 15;
const byte servoPins[SERVO_COUNT] = {4, 5}; // Pitch, yaw on DevKitC-1 headers.
const ledc_mode_t pwmMode = LEDC_LOW_SPEED_MODE;
const unsigned pwmBits = 14;

uint32_t servoDuty(float angle)
{
  // Match the original Mega Servo library endpoints (544..2400 microseconds).
  float pulseUs = 544.0f + angle * (2400.0f - 544.0f) / 180.0f;
  return lroundf(pulseUs * (1U << pwmBits) / 20000.0f);
}

bool attachWrist()
{
  ledc_timer_config_t timer{};
  timer.speed_mode = pwmMode;
  timer.timer_num = LEDC_TIMER_0;
  timer.duty_resolution = LEDC_TIMER_14_BIT;
  timer.freq_hz = 50;
  timer.clk_cfg = LEDC_AUTO_CLK;
  if (ledc_timer_config(&timer) != ESP_OK) return false;
  return true;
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
    speedLimit[i] = 120.0f; // 10
    accelLimit[i] = 600.0f; // 20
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
      Serial.println(pwmSetupFailed ? "WRIST PWM ERROR" : "WRIST IDLE");
    else if (millis() - lastPacketMs > WATCHDOG_MS)
      Serial.println("WRIST TIMEOUT");
    else
      Serial.printf("WRIST RX P%d Y%d\n", (int)targetAngle[0], (int)targetAngle[1]);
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
  if (!wristActive && !attachWrist()) { pwmSetupFailed = true; return; }

  for (byte i = 0; i < SERVO_COUNT; i++)
  {
    targetAngle[i] = constrain((float)values[4 + FIRST_WRIST_CHANNEL + i], MIN_ANGLE[i], MAX_ANGLE[i]);
    if (!wristActive)
    {
      currentAngle[i] = targetAngle[i];
      ledc_channel_config_t channel{};
      channel.gpio_num = servoPins[i];
      channel.speed_mode = pwmMode;
      channel.channel = static_cast<ledc_channel_t>(i);
      channel.timer_sel = LEDC_TIMER_0;
      channel.duty = servoDuty(currentAngle[i]);
      if (ledc_channel_config(&channel) != ESP_OK)
      {
        pwmSetupFailed = true;
        while (i > 0) ledc_stop(pwmMode, static_cast<ledc_channel_t>(--i), 0);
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
  ledc_channel_t channel = static_cast<ledc_channel_t>(index);
  ledc_set_duty(pwmMode, channel, servoDuty(currentAngle[index]));
  ledc_update_duty(pwmMode, channel);
}

