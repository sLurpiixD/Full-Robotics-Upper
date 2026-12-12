#include <Servo.h>

// 5 servo: iisang for-loop lang sa setup at galaw
const int SERVO_COUNT = 5;
const int YAW = 0, LOWER1 = 1, LOWER2 = 2, UPPER1 = 3, UPPER2 = 4;
const int PINS[SERVO_COUNT] = {9, 5, 6, 10, 11};

const float CENTER = 90;

// Limit ng bawat stage (dapat tugma sa SERVO_SWING ng dating C# = {80, 21, 33, 49, 22})
const float MAX_YAW = 80;
const float LOWER_PITCH_LIMIT = 21;
const float UPPER_PITCH_LIMIT = 49;
const float LOWER_ROLL_LIMIT  = 33;
const float UPPER_ROLL_LIMIT  = 22;

// Direction: +1 = original, -1 = mirrored
// Target: upward pitch = positive, rightward roll = positive, rightward yaw = positive
// Kapag mali pa rin ang direksyon ng isang axis, gawing 1 ang constant nito
const float YAW_DIR   = -1;
const float PITCH_DIR = -1;
const float ROLL_DIR  = -1;

const float STEP = 1.0;               // degrees bawat ikot
const unsigned long STEP_TIME = 10;   // ms bawat ikot

Servo servos[SERVO_COUNT];
float current[SERVO_COUNT];
float target[SERVO_COUNT];
unsigned long lastStep = 0;

// Serial input buffer
const int BUF_SIZE = 48;
char buf[BUF_SIZE];
int bufLen = 0;

// ---- IK settings ----
// Head range na galing sa C# (dapat tugma sa YAW_RANGE / PITCH_RANGE / ROLL_RANGE)
const float HEAD_YAW_RANGE   = 45.0;
const float HEAD_PITCH_RANGE = 30.0;
const float HEAD_ROLL_RANGE  = 30.0;

// Gain: servo degrees kada 1 degree ng ulo
const float YAW_GAIN   = MAX_YAW / HEAD_YAW_RANGE;
const float PITCH_GAIN = (LOWER_PITCH_LIMIT + UPPER_PITCH_LIMIT) / HEAD_PITCH_RANGE;
const float ROLL_GAIN  = (LOWER_ROLL_LIMIT + UPPER_ROLL_LIMIT) / HEAD_ROLL_RANGE;

// Bahagi ng galaw na kukunin ng LOWER stage (ang natira ay sa UPPER)
const float LOWER_PITCH_SHARE = 0.3;
const float LOWER_ROLL_SHARE  = 0.6;

// Tumatanggap ng offset PER STAGE (degrees mula sa gitna)
void aimStages(float yaw, float lowerPitch, float lowerRoll, float upperPitch, float upperRoll) {
  yaw        = constrain(yaw,        -MAX_YAW,          MAX_YAW);
  lowerPitch = constrain(lowerPitch, -LOWER_PITCH_LIMIT, LOWER_PITCH_LIMIT);
  lowerRoll  = constrain(lowerRoll,  -LOWER_ROLL_LIMIT,  LOWER_ROLL_LIMIT);
  upperPitch = constrain(upperPitch, -UPPER_PITCH_LIMIT, UPPER_PITCH_LIMIT);
  upperRoll  = constrain(upperRoll,  -UPPER_ROLL_LIMIT,  UPPER_ROLL_LIMIT);

  // Apply direction (mirror)
  yaw        *= YAW_DIR;
  lowerPitch *= PITCH_DIR;
  upperPitch *= PITCH_DIR;
  lowerRoll  *= ROLL_DIR;
  upperRoll  *= ROLL_DIR;

  target[YAW] = CENTER + yaw;

  // Pitch: magkasalungat ang numero (mirror), Roll: pareho ang numero
  target[LOWER1] = CENTER - lowerPitch - lowerRoll;
  target[LOWER2] = CENTER + lowerPitch - lowerRoll;

  // Upper: baligtad ang sign ng roll (nakita sa testing)
  target[UPPER1] = CENTER - upperPitch + upperRoll;
  target[UPPER2] = CENTER + upperPitch + upperRoll;

  for (int i = 0; i < SERVO_COUNT; i++) target[i] = constrain(target[i], 0, 180);
}

int toMicroseconds(float angle) {
  return 544 + (int)(angle * (2400 - 544) / 180.0 + 0.5);
}

// Hatiin ang total sa lower/upper; kapag napuno ang isa, ang sobra ay sa kabila
void splitWithOverflow(float total, float lowerShare,
                       float limLower, float limUpper,
                       float &lower, float &upper) {
  lower = total * lowerShare;
  upper = total - lower;

  // overflow mula lower papuntang upper
  if (lower >  limLower) { upper += lower - limLower; lower =  limLower; }
  if (lower < -limLower) { upper += lower + limLower; lower = -limLower; }

  // overflow mula upper pabalik sa lower
  if (upper >  limUpper) { lower += upper - limUpper; upper =  limUpper; }
  if (upper < -limUpper) { lower += upper + limUpper; upper = -limUpper; }

  lower = constrain(lower, -limLower, limLower);
  upper = constrain(upper, -limUpper, limUpper);
}

// Head angles (degrees) -> stage offsets -> servo targets
void aimHead(float headYaw, float headPitch, float headRoll) {
  float yaw = headYaw * YAW_GAIN;

  float pitchTotal = headPitch * PITCH_GAIN;
  float rollTotal  = headRoll  * ROLL_GAIN;

  float lp, up, lr, ur;
  splitWithOverflow(pitchTotal, LOWER_PITCH_SHARE,
                    LOWER_PITCH_LIMIT, UPPER_PITCH_LIMIT, lp, up);
  splitWithOverflow(rollTotal, LOWER_ROLL_SHARE,
                    LOWER_ROLL_LIMIT, UPPER_ROLL_LIMIT, lr, ur);

  aimStages(yaw, lp, lr, up, ur);
}

// Protocol mula sa C#:
//   "H,<yaw10>,<pitch10>,<roll10>"  anggulo ng ulo sa 0.1 degree (hal. 123 = 12.3)
//   "N,<base>,<lowP>,<lowR>,<upP>,<upR>"  direktang servo degrees
//   "C"  balik sa gitna
void handleLine(char *line) {
  if (line[0] == 'C' && line[1] == '\0') {
    aimStages(0, 0, 0, 0, 0);
    return;
  }

  int a, b, c, d, e;
  if (sscanf(line, "H,%d,%d,%d", &a, &b, &c) == 3) {
    aimHead(a / 10.0, b / 10.0, c / 10.0);
  } else if (sscanf(line, "N,%d,%d,%d,%d,%d", &a, &b, &c, &d, &e) == 5) {
    aimStages(a - CENTER, b - CENTER, c - CENTER, d - CENTER, e - CENTER);
  }
}

void readSerial() {
  while (Serial.available() > 0) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      buf[bufLen] = '\0';
      if (bufLen > 0) handleLine(buf);
      bufLen = 0;
    } else if (bufLen < BUF_SIZE - 1) {
      buf[bufLen++] = ch;
    } else {
      bufLen = 0;   // masyadong mahaba, itapon at magsimula ulit
    }
  }
}

void setup() {
  Serial.begin(115200);   // dapat tugma sa SERVO_BAUD_RATE ng C#

  for (int i = 0; i < SERVO_COUNT; i++) {
    current[i] = CENTER;
    servos[i].attach(PINS[i]);
    servos[i].writeMicroseconds(toMicroseconds(CENTER));
    delay(150);
  }
  aimStages(0, 0, 0, 0, 0);
}

void loop() {
  readSerial();

  if (millis() - lastStep < STEP_TIME) return;
  lastStep = millis();

  for (int i = 0; i < SERVO_COUNT; i++) {
    float diff = target[i] - current[i];
    if (fabs(diff) < 0.001) continue;
    current[i] = (fabs(diff) <= STEP) ? target[i] : current[i] + (diff > 0 ? STEP : -STEP);
    servos[i].writeMicroseconds(toMicroseconds(current[i]));
  }
}