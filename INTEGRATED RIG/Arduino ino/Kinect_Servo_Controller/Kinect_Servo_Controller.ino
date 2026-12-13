/*
 * Kinect_Servo_Controller.ino
 * Arduino Mega @ 115200 baud
 *
 * Receives tagged ASCII angle frames from every demo build:
 *   <A,SEQ,SCOPE,MASKLO,MASKHI,A0,A1,...,A18,CS>\n
 * Receives conditioning config frames:
 *   <C,S0,A0,T0,MIN0,MAX0,...,S18,A18,T18,MIN18,MAX18,CS>\n
 * Receives the servo safety frame:
 *   <S,MINPARK,ACCELPCT,TIMEOUT,CS>\n
 * Receives the lock frame:
 *   <L,LOCK,CS>\n
 * Receives the neutral frame:
 *   <R,MASKLO,MASKHI,N0,N1,...,N18,CS>\n
 * Receives the release frame:
 *   <X,1,CS>\n
 * CS = (sum of every integer field) & 0xFF
 *
 * MIN/MAX are the per-servo mechanical limits. The PC sends its configured
 * Min/Max columns here, and every received target is clamped to them before
 * it reaches the servo, so a bad calibration cannot drive a joint into its
 * mechanical stop.
 *
 * N is a raw servo degree, not a joint angle, so no remap is applied. The
 * park itself is an ordinary move: N is clamped to the channel's MIN/MAX and
 * then reached through the same speed/acceleration ramp as an angle frame,
 * never slower than MINPARK units/s and never with less than 1 unit/s^2 of
 * acceleration. The channels hold that pose until their next angle frame, and
 * the watchdog parks the last mask the same way after TIMEOUT ms of silence -
 * a lost link stops the arm with the same profile as an E-STOP instead of
 * slamming it. <R> is a separate frame so a sketch that does not know it still
 * reads the config frame instead of rejecting it.
 *
 * <S> carries the park floor, the share of the channel acceleration the park
 * may use, and the watchdog timeout. It is optional: the defaults below apply
 * until the first one arrives.
 *
 * LOCK=1 holds every channel exactly where it is: angle frames are ignored, the
 * park watchdog is suspended and the servo keeps its last pulse, which is the
 * holding torque the PC freezes with during a measurement. LOCK=0 resumes normal
 * frames. <R> always clears the lock, so the E-STOP and the park still work.
 *
 * Sends two frames of its own:
 *   <B,PROTO,1,CS>\n   boot banner, PROTO = 2
 *   <H,PROTO,1,CS>\n   arming complete, once per arm
 * Opening the port asserts DTR and resets this board, so the PC has no way to
 * know when the bootloader has finished and the sketch is reading frames. The
 * banner is that signal: the host waits for it before it sends <C>, <S> and <R>,
 * and counts it to detect a board that restarted underneath a live link.
 *
 * NOTHING IS OUTPUT UNTIL THE HANDSHAKE COMPLETES. setup() does not attach a
 * single servo, so a board powered up with no PC on the other end leaves every
 * signal line high-impedance: the servos stay limp at whatever pose the operator
 * left them in. The board arms on the first <R> that follows a valid <C> - it
 * attaches each masked channel with its neutral already prepared, holds that
 * neutral and answers <H>. Only then do <A> frames and the park watchdog do
 * anything. <X> parks the mask and detaches each channel as it arrives, which is
 * the safe release before the laptop or the servo supply is switched off; the
 * next <R> arms again.
 *
 * SCOPE is 0 for the integrated build and 1..7 for the isolated builds:
 *   1 Neck, 2 Right Shoulder, 3 Left Shoulder, 4 Right Elbow,
 *   5 Left Elbow, 6 Right Wrist, 7 Left Wrist.
 * MASKLO contains active servo bits 0..15; MASKHI contains bits 16..18.
 * Only channels set in the mask are updated. Channels outside the mask keep
 * their last target, and a watchdog timeout only neutralizes the last-active
 * channels.
 *
 * IMPORTANT: DS3225 servos must use an external 5-6 V supply capable of
 * several amps. Connect that supply ground to the Arduino Mega ground.
 * Do NOT power the servos from the Mega 5V pin or USB.
 */

#include <Servo.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

const byte SERVO_COUNT = 19;
// Channel order follows robotics_control ServoIndex: per part the order is
// Pitch, then Yaw, then Roll. The neck is the exception: it is a two-stage
// differential mechanism, so its lower pair keeps channels 0-2 and its upper
// pair sits at the end of the list. Keep this array in step with the PC enum.
//   0 Neck Yaw              9
//   1 Neck Lower1           5
//   2 Neck Lower2           6
//   3 L Shoulder Pitch      26
//   4 L Shoulder Yaw        25
//   5 L Shoulder Roll       27
//   6 L Elbow Pitch         28
//   7 L Elbow Roll          29
//   8 L Wrist Pitch         30
//   9 L Wrist Yaw           31
//  10 R Shoulder Pitch      33
//  11 R Shoulder Yaw        32
//  12 R Shoulder Roll       34
//  13 R Elbow Pitch         35
//  14 R Elbow Roll          36
//  15 R Wrist Pitch         37
//  16 R Wrist Yaw           38
//  17 Neck Upper1           10
//  18 Neck Upper2           11
//
// The neck pins are the mechanism's own wiring: yaw at the base, a mirrored
// pair on the lower plate, a mirrored pair on the upper plate.
// Physical-layout order, identical to ServoIndex in 00_RobotConfig.cs:
// neck (yaw, lower pair, upper pair), then the right arm, then the left.
// Right/Left name the side of the servo. Changing this without changing the PC
// side drives the wrong joints - change both and re-upload before running.
const byte servoPins[SERVO_COUNT] = {
  9,            // neck: yaw
  5, 6,         // neck: lower right, lower left
  10, 11,       // neck: upper right, upper left
  33, 32, 34,   // right shoulder: pitch, yaw, roll
  26, 25, 27,   // left shoulder: pitch, yaw, roll
  35, 36,       // right elbow: pitch, roll
  28, 29,       // left elbow: pitch, roll
  37, 38,       // right wrist: pitch, yaw
  30, 31        // left wrist: pitch, yaw
};

Servo servos[SERVO_COUNT];

float targetAngle[SERVO_COUNT];
float currentAngle[SERVO_COUNT];
float velocity[SERVO_COUNT];
float speedLimit[SERVO_COUNT];
float accelLimit[SERVO_COUNT];
float tauSec[SERVO_COUNT];
float servoMin[SERVO_COUNT];
float servoMax[SERVO_COUNT];
float neutralAngle[SERVO_COUNT];
// True while a channel is parked on its neutral: moveServo leaves it alone
// until the next angle frame for that channel arrives.
bool neutralHold[SERVO_COUNT];
// True while a channel is still ramping towards its neutral.
bool parking[SERVO_COUNT];
bool watchdogPark[SERVO_COUNT] = {};
// True once the channel's pin is being pulsed. A channel is attached only by
// arming, so before the handshake the line is high-impedance and the servo is
// limp - that is what keeps a bare power-up from driving anything.
bool servoAttached[SERVO_COUNT];
// True while a channel is on its way to the neutral for a release: moveServo
// detaches it the moment it arrives.
bool releaseAfterPark[SERVO_COUNT];

// Servo safety frame defaults. The PC overrides them with <S>; they are the
// values a board uses if it never receives one.
float parkMinSpeed = 30.0f;
float parkAccelScale = 1.0f;
unsigned long watchdogMs = 1000UL;

// Nothing moves before the first valid <C> frame, so a freshly flashed board
// can never drive on the default 0..180 travel while its limits are unknown.
bool configReceived = false;

// True once the handshake has delivered the neutral frame for this session. The
// board is armed only while BOTH are true: a config alone teaches the limits,
// the neutral is what actually attaches the servos. <X> clears it again, so a
// released board ignores angle frames until the next <R> re-arms it.
bool neutralApplied = false;

// Protocol revision the PC checks in <B> and <H>. 2 added the arming handshake
// and the release frame; a board that still reports 1 predates them and must be
// re-flashed before the neutral can be trusted at connect.
const int ARM_PROTOCOL = 2;

// True while the PC has frozen the pose. Every channel holds its last pulse and
// nothing - not an angle frame, not the watchdog - moves it.
bool servoLock = false;

// Last config frame, kept for the status line so a rejected <C> is visible
// instead of looking like a dead servo.
int lastConfigCount = 0;
bool lastConfigOk = false;
unsigned long lastStatusMs = 0;

// No compiled-in neutral: the only neutral that exists is the one the PC sends,
// per channel, in <R>. It is a raw servo degree and the left and right sides
// park at opposite ends, so a single constant was never right for both.
const unsigned long ALL_SERVO_MASK = 0x7FFFFUL;
unsigned long lastPacketMs = 0;
unsigned long lastLoopMs = 0;
unsigned long activeMask = ALL_SERVO_MASK;
byte activeScope = 0;

// The config frame carries five fields for each of the 19 servos, so it runs
// past 400 characters; the buffer has to hold a whole line or the frame is
// discarded.
char lineBuffer[640];
// Must be able to index the whole buffer. It was a byte, which wraps at 256, so
// every frame longer than 255 bytes - the config frame is ~340 - overwrote
// itself and was parsed as its own tail. The config was therefore never applied
// on any build; it only went unnoticed while angle frames did not depend on it.
unsigned int lineIndex = 0;
bool lineOverflow = false;

void setup()
{
  // A config frame is ~400 bytes. The receive ring is 64 bytes (AVR default), so
  // the loop must drain it faster than the host fills it: see the alpha note in
  // moveServo, which is what keeps a loop pass well under a millisecond.
  Serial.begin(115200);
  Serial.setTimeout(0);

  for (byte i = 0; i < SERVO_COUNT; i++)
  {
    targetAngle[i] = 0.0f;
    currentAngle[i] = 0.0f;
    velocity[i] = 0.0f;
    speedLimit[i] = 120.0f;
    accelLimit[i] = 600.0f;
    tauSec[i] = 0.12f;
    servoMin[i] = 0.0f;
    servoMax[i] = 180.0f;
    // Only a placeholder until <R> arrives with the real per-channel neutral.
    neutralAngle[i] = 90.0f;
    neutralHold[i] = false;
    parking[i] = false;
    servoAttached[i] = false;
    releaseAfterPark[i] = false;

    // Deliberately NOT attached and NOT written. Attaching here is what made a
    // board power up on its own snap every channel to 0 degrees - the left
    // servos park at 180, so they spun a full half turn, straight past the speed
    // and acceleration ramp, before the PC had said a word. Leaving the pins as
    // inputs means a board with no laptop on the other end does nothing at all:
    // no pulse, no torque, no jump. attachAtNeutral() is what arms a channel,
    // and only <R> calls it.
  }

  lastPacketMs = millis();
  lastLoopMs = millis();
  lastStatusMs = millis();

  // Tell the PC the sketch - not the bootloader - is running, and which
  // protocol it speaks. See the banner note at the top of the file: a board that
  // reports 1 predates the arming handshake and must be re-flashed.
  Serial.print("<B,");
  Serial.print(ARM_PROTOCOL);
  Serial.print(",1,");
  Serial.print((ARM_PROTOCOL + 1) & 0xFF);
  Serial.println(">");
}

void loop()
{
  readSerial();

  unsigned long now = millis();
  float dt = (now - lastLoopMs) / 1000.0f;
  dt = min(dt, 0.05f);
  lastLoopMs = now;

  // Failsafe: no valid PC frame for TIMEOUT ms -> park the last active mask on
  // its neutral. Channels outside the mask keep their last target. A channel
  // already ramping towards its neutral is left alone, so the watchdog cannot
  // restart the ramp it started.
  if (!servoLock && configReceived && neutralApplied &&
      now - lastPacketMs > watchdogMs)
  {
    for (byte i = 0; i < SERVO_COUNT; i++)
    {
      // A released channel has no pulse to lose; parking it would silently
      // re-energize a servo the operator has just been told is limp.
      if (!servoAttached[i])
        continue;
      if ((activeMask & (1UL << i)) && !neutralHold[i] && !parking[i])
      {
        parkServo(i);
        watchdogPark[i] = true;
      }
    }
  }

  if (dt > 0.0f)
  {
    for (byte i = 0; i < SERVO_COUNT; i++)
      moveServo(i, dt);
  }

  // Once a second: what this board believes. cfg tells whether a config frame
  // has been accepted, lock whether the pose is frozen, held how many channels
  // are parked, and the config count/result of the last <C> attempt.
  if (now - lastStatusMs >= 1000UL)
  {
    lastStatusMs = now;
    int held = 0;
    int attached = 0;
    for (byte i = 0; i < SERVO_COUNT; i++)
    {
      if (neutralHold[i])
        held++;
      if (servoAttached[i])
        attached++;
    }
    int armed = (configReceived && neutralApplied) ? 1 : 0;
    int cs = (configReceived ? 1 : 0) + (servoLock ? 1 : 0) +
             (int)(activeMask & 0xFF) + (int)((activeMask >> 8) & 0xFF) +
             held + lastConfigOk + lastConfigCount + attached + armed;
    cs &= 0xFF;
    Serial.print("<K,");
    Serial.print(configReceived ? 1 : 0);
    Serial.print(',');
    Serial.print(servoLock ? 1 : 0);
    Serial.print(',');
    Serial.print(held);
    Serial.print(',');
    Serial.print(lastConfigCount);
    Serial.print(',');
    Serial.print(lastConfigOk ? 1 : 0);
    // Appended for the PC: whether the handshake has completed and how many
    // channels still have a live pulse. The first five fields keep their order,
    // so a host that predates these two still parses the line.
    Serial.print(',');
    Serial.print(armed);
    Serial.print(',');
    Serial.print(attached);
    Serial.print(',');
    Serial.print(cs);
    Serial.println(">");
  }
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

// Lock and reference frames can resume motion. Reject missing fields, junk,
// extra values and truncated delimiters before changing any board state.
bool readUnsignedFields(const char* p, long* values, byte count)
{
  for (byte i = 0; i < count; ++i)
  {
    if (*p < '0' || *p > '9')
      return false;
    long value = 0;
    while (*p >= '0' && *p <= '9')
    {
      value = value * 10 + (*p++ - '0');
      if (value > 65535L)
        return false;
    }
    values[i] = value;
    if (*p++ != (i + 1 == count ? '>' : ','))
      return false;
  }
  return *p == '\0';
}

void parseLine(char* buffer)
{
  if (strncmp(buffer, "<L,", 3) == 0)
  {
    parseLock(buffer + 3);
    return;
  }
  if (strncmp(buffer, "<R,", 3) == 0)
  {
    parseReference(buffer + 3);
    return;
  }
  char* token = strtok(buffer, ",");
  if (token == NULL)
    return;

  if (strcmp(token, "<A") == 0)
    parseAngles();
  else if (strcmp(token, "<C") == 0)
    parseConfig();
  else if (strcmp(token, "<S") == 0)
    parseSafety();
  else if (strcmp(token, "<X") == 0)
    parseRelease();
}

void parseAngles()
{
  // No motion before the limits are known, no motion before the neutral frame
  // has armed the board, and no motion at all while the operator has the pose
  // frozen. An angle frame that arrives between <X> and the next <R> must not
  // wake a released channel.
  if (!configReceived || !neutralApplied || servoLock)
    return;

  // SEQ, SCOPE, MASKLO, MASKHI, 17 angles, checksum.
  // Use 32-bit longs: MASKLO can be 65535, which does not fit AVR int.
  long values[SERVO_COUNT + 5];
  int count = 0;
  char* token;
  while ((token = strtok(NULL, ",")) != NULL && count < SERVO_COUNT + 5)
  {
    values[count++] = atol(token);
  }

  if (count != SERVO_COUNT + 5)
    return;

  long checksum = 0;
  for (int i = 0; i < SERVO_COUNT + 4; i++)
    checksum = (checksum + values[i]) & 0xFF;

  if (checksum != values[SERVO_COUNT + 4])
    return;

  unsigned long mask =
      ((unsigned long)(values[2] & 0xFFFF)) |
      ((unsigned long)(values[3] & 0x07) << 16);
  mask &= ALL_SERVO_MASK;
  if (mask == 0)
    return;

  activeScope = (byte)constrain(values[1], 0, 7);
  activeMask = mask;

  for (byte i = 0; i < SERVO_COUNT; i++)
  {
    if ((activeMask & (1UL << i)) && !releaseAfterPark[i])
    {
      // A real angle frame ends a neutral hold, and cancels a park that is
      // still ramping.
      neutralHold[i] = false;
      parking[i] = false;
      targetAngle[i] = constrain((float)values[i + 4], servoMin[i], servoMax[i]);
    }
  }

  lastPacketMs = millis();
}

void parseConfig()
{
  long values[SERVO_COUNT * 5 + 1];
  int count = 0;
  char* token;
  while ((token = strtok(NULL, ",")) != NULL && count < SERVO_COUNT * 5 + 1)
  {
    values[count++] = atol(token);
  }

  lastConfigCount = count;
  lastConfigOk = false;
  if (count != SERVO_COUNT * 5 + 1)
    return;

  long checksum = 0;
  for (int i = 0; i < SERVO_COUNT * 5; i++)
    checksum = (checksum + values[i]) & 0xFF;

  if (checksum != values[SERVO_COUNT * 5])
    return;

  lastConfigOk = true;

  for (byte i = 0; i < SERVO_COUNT; i++)
  {
    speedLimit[i] = constrain((float)values[i * 5], 0.0f, 1000.0f);
    accelLimit[i] = constrain((float)values[i * 5 + 1], 0.0f, 10000.0f);
    tauSec[i] = constrain((float)values[i * 5 + 2] / 1000.0f, 0.01f, 5.0f);

    float min = constrain((float)values[i * 5 + 3], 0.0f, 180.0f);
    float max = constrain((float)values[i * 5 + 4], 0.0f, 180.0f);
    if (min > max)
    {
      float swap = min;
      min = max;
      max = swap;
    }
    servoMin[i] = min;
    servoMax[i] = max;
  }

  configReceived = true;
  lastPacketMs = millis();
}

void parseSafety()
{
  // MINPARK (units/s), ACCELPCT (percent of the channel acceleration),
  // TIMEOUT (ms), checksum.
  long values[4];
  int count = 0;
  char* token;
  while ((token = strtok(NULL, ",")) != NULL && count < 4)
    values[count++] = atol(token);

  if (count != 4)
    return;

  long checksum = 0;
  for (int i = 0; i < 3; i++)
    checksum = (checksum + values[i]) & 0xFF;

  if (checksum != values[3])
    return;

  parkMinSpeed = constrain((float)values[0], 0.0f, 1000.0f);
  parkAccelScale = constrain((float)values[1], 10.0f, 400.0f) / 100.0f;
  watchdogMs = (unsigned long)constrain(values[2], 200, 5000);
}

void parseLock(const char* fields)
{
  // <X> disarms immediately. A late Freeze must never cancel its detach.
  if (!neutralApplied)
    return;

  // LOCK, checksum. 1 holds every channel exactly where it is; 0 resumes.
  long values[2];
  if (!readUnsignedFields(fields, values, 2) || values[0] > 1 || values[0] != values[1])
    return;

  bool lock = values[0] != 0;
  if (lock == servoLock)
    return;

  servoLock = lock;
  if (lock)
  {
    // A narrower re-arm can leave other channels finishing their release.
    for (byte i = 0; i < SERVO_COUNT; i++)
    {
      if (releaseAfterPark[i])
        continue;
      targetAngle[i] = currentAngle[i];
      velocity[i] = 0.0f;
      parking[i] = false;
    }
  }
  else
  {
    // Give the resumed stream a full watchdog window before anything parks.
    lastPacketMs = millis();
  }
}

void parseReference(const char* fields)
{
  // MASKLO, MASKHI, N degrees for every servo, then the checksum. This is the
  // frame that arms the board: the config has taught it the limits, and the
  // neutral tells it where each channel may hold. Nothing is attached before
  // this, which is why a board with no PC does not move.
  if (!configReceived)
    return;

  long values[SERVO_COUNT + 3];
  if (!readUnsignedFields(fields, values, SERVO_COUNT + 3) || values[1] > 7)
    return;
  for (byte i = 0; i < SERVO_COUNT; ++i)
    if (values[i + 2] > 180)
      return;

  long checksum = 0;
  for (int i = 0; i < SERVO_COUNT + 2; i++)
    checksum = (checksum + values[i]) & 0xFF;

  if (checksum != values[SERVO_COUNT + 2])
    return;

  unsigned long mask =
      ((unsigned long)(values[0] & 0xFFFF)) |
      ((unsigned long)(values[1] & 0x07) << 16);
  mask &= ALL_SERVO_MASK;
  if (mask == 0)
    return;

  // Only a fully validated neutral frame can override Freeze.
  servoLock = false;
  activeMask = mask;
  for (byte i = 0; i < SERVO_COUNT; i++)
  {
    if (!(activeMask & (1UL << i)))
      continue;

    // No remap: this is a servo degree. It is still clamped to the channel's
    // soft travel and reached through the normal ramp.
    neutralAngle[i] = constrain((float)values[i + 2], 0.0f, 180.0f);
    releaseAfterPark[i] = false;

    if (!servoAttached[i])
      attachAtNeutral(i);
    parkServo(i);
  }

  neutralApplied = true;
  lastPacketMs = millis();

  // Answer every <R>, not only the first one. A repeat is an operator E-STOP or
  // a config apply, and it is also how a host that missed the first answer gets
  // a second one: <R> is rare (connect, E-STOP, apply), so a line each time is
  // cheaper than a handshake that can be lost.
  sendArmed();
}

/// Attaches one channel with its neutral pulse already prepared. The Servo
/// library preloads 1500 us when a channel is constructed and attach() starts
/// pulsing at once, so attach first and write second: the first frame the servo
/// sees is its neutral, not the 90 degrees the library defaults to.
void attachAtNeutral(byte index)
{
  float neutral = constrain(neutralAngle[index], servoMin[index], servoMax[index]);
  servos[index].attach(servoPins[index]);
  servos[index].write((int)round(neutral));

  // The horn was limp, so where it actually sits is unknown. The neutral is the
  // only pose the board can honestly claim, so the ramp starts and ends there
  // instead of climbing from 0 through motion that never happened.
  currentAngle[index] = neutral;
  targetAngle[index] = neutral;
  velocity[index] = 0.0f;
  servoAttached[index] = true;
  parking[index] = false;
  neutralHold[index] = true;
}

/// Stops pulsing one channel. The servo goes limp where it stands; the release
/// path only calls this once the channel is on its neutral.
void detachServo(byte index)
{
  if (!servoAttached[index])
    return;

  servos[index].detach();
  servoAttached[index] = false;
  releaseAfterPark[index] = false;
  parking[index] = false;
  neutralHold[index] = false;
  velocity[index] = 0.0f;
}

/// Parks all attached channels and detaches each as it arrives - the safe
/// release before the laptop or the servo supply is switched off. The board
/// does this on its own, so closing the application does not have to wait for
/// the park to finish.
void parseRelease()
{
  // MODE, checksum. Only mode 1 exists: park, then release.
  long values[2];
  int count = 0;
  char* token;
  while ((token = strtok(NULL, ",")) != NULL && count < 2)
    values[count++] = atol(token);

  if (count != 2)
    return;

  if ((values[0] & 0xFF) != values[1])
    return;

  // A release must never be blocked by a freeze, exactly like <R>.
  servoLock = false;
  // Unarmed from here: <A> frames are ignored until the next <R>, so a
  // reconnecting host cannot drive a released arm by accident.
  neutralApplied = false;

  // Every attached channel, not just the current mask: a release is "let go of
  // the arm", so a channel that was armed by an earlier, wider scope must be let
  // go too. Leaving it pulsing would keep holding torque on a joint the operator
  // has just been told is limp.
  for (byte i = 0; i < SERVO_COUNT; i++)
  {
    if (!servoAttached[i])
      continue;

    if (neutralHold[i])
    {
      detachServo(i);
      continue;
    }

    // Still somewhere else: walk it to the neutral first and let moveServo
    // detach it on arrival, instead of dropping it where it stands.
    releaseAfterPark[i] = true;
    parkServo(i);
  }

  lastPacketMs = millis();
}

/// The handshake answer: <H,PROTO,ARMED,CS>, sent for every accepted <R>. It is
/// what lets the PC report "connected" only after the board has really taken the
/// config and the neutral, rather than after the bytes were merely written.
void sendArmed()
{
  int cs = (ARM_PROTOCOL + 1) & 0xFF;
  Serial.print("<H,");
  Serial.print(ARM_PROTOCOL);
  Serial.print(',');
  Serial.print(1);
  Serial.print(',');
  Serial.print(cs);
  Serial.println(">");
}

void parkServo(byte index)
{
  watchdogPark[index] = false;
  // A park is an ordinary move, not a jump: the neutral degree becomes the
  // target, clamped to the channel's soft travel, and moveServo ramps to it at
  // the channel's speed and acceleration. neutralHold is set on arrival, so the
  // E-STOP, the launch pose and a watchdog stop all share one profile.
  targetAngle[index] = constrain(neutralAngle[index], servoMin[index], servoMax[index]);
  parking[index] = true;
  neutralHold[index] = false;
}

void moveServo(byte index, float dt)
{
  // No pulse on this channel: there is nothing to move, and writing a target
  // would re-energize a servo that was deliberately released.
  if (!servoAttached[index])
    return;

  // Parked on the neutral: leave the servo where the park put it.
  if (neutralHold[index])
    return;

  float speed = constrain(speedLimit[index], 0.0f, 1000.0f);
  float accel = constrain(accelLimit[index], 0.0f, 10000.0f);

  if (parking[index])
  {
    // The park shares the normal ramp, but never runs slower than the floor -
    // a channel configured at speed 0 would otherwise never reach its neutral -
    // and never with an acceleration that stalls short of it.
    float floorSpeed = constrain(parkMinSpeed, 0.0f, 1000.0f);
    if (speed < floorSpeed)
      speed = floorSpeed;
    // The acceleration floor is the same number, so a channel configured with
    // accel 0 still parks in seconds instead of crawling for minutes.
    float floorAccel = floorSpeed > 0.0f ? floorSpeed : 1.0f;
    accel = constrain(accel * parkAccelScale, floorAccel, 10000.0f);
    if (watchdogPark[index])
    {
      speed = min(speed, 15.0f);
      velocity[index] = constrain(velocity[index], -speed, speed);
    }
  }

  float tau = constrain(tauSec[index], 0.01f, 5.0f);
  // First-order lag without exp(). exp() costs roughly 150 us on AVR and this runs
  // once per channel per pass - 19 of them per loop - which is what starved the
  // serial reader and overflowed the receive buffer during a config frame. The
  // rational form is the same filter for small dt.
  float alpha = dt / (dt + tau);
  float smoothed = currentAngle[index] + (targetAngle[index] - currentAngle[index]) * alpha;

  float diff = smoothed - currentAngle[index];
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

  currentAngle[index] = constrain(currentAngle[index] + step, servoMin[index], servoMax[index]);

  // Arrived at the neutral: hold there until an angle frame for this channel
  // arrives. The hold is what the watchdog and the E-STOP report as parked.
  if (parking[index] && fabs(targetAngle[index] - currentAngle[index]) < 0.5f)
  {
    currentAngle[index] = targetAngle[index];
    velocity[index] = 0.0f;
    parking[index] = false;
    neutralHold[index] = true;

    // A release that was waiting for this park: the channel is on its neutral,
    // so it can be let go without the arm dropping mid-move.
    if (releaseAfterPark[index])
    {
      detachServo(index);
      return;
    }
  }

  servos[index].write((int)round(currentAngle[index]));
}
