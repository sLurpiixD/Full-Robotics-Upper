#include <Servo.h>
#include <stdlib.h>
#include <string.h>

// E15 = DS5180SSG, elbow flexion/extension (bend)
// E07 = MG996R,    forearm pronation/supination (rotation)
const byte ELBOW_PIN = 9;
const byte ROTATION_PIN = 10;

// Keep these in sync with the constants in Form1.cs.
// E15 starts at 90 (straight elbow) and bends toward 170 (or 10 if the
// direction is reversed in Form1.cs).
// E07 starts at 90 (neutral) and rotates toward 10 or 170.
const int ELBOW_MIN_DEG = 10;   
const int ELBOW_MAX_DEG = 170;
const int ROTATION_MIN_DEG = 10;
const int ROTATION_MAX_DEG = 170;

const byte LINE_BUFFER_SIZE = 32;
char lineBuffer[LINE_BUFFER_SIZE];
byte lineLength = 0;
bool droppingLongLine = false;

Servo elbowServo;
Servo rotationServo;

void setup()
{
  Serial.begin(9600);

  elbowServo.attach(ELBOW_PIN);
  rotationServo.attach(ROTATION_PIN);

  // Start in the calibrated straight/neutral pose.
  elbowServo.write(90);
  rotationServo.write(90);
}

void loop()
{
  while (Serial.available() > 0)
  {
    const char ch = (char)Serial.read();

    if (ch == '\r')
      continue;

    if (ch == '\n')
    {
      if (!droppingLongLine)
      {
        lineBuffer[lineLength] = '\0';
        applyCommand(lineBuffer);
      }

      lineLength = 0;
      droppingLongLine = false;
      continue;
    }

    if (droppingLongLine)
      continue;

    if (lineLength < LINE_BUFFER_SIZE - 1)
      lineBuffer[lineLength++] = ch;
    else
      droppingLongLine = true;
  }
}

// Accept exactly "<elbow>,<rotation>" with integer servo degrees in 0..180.
// Values are then clamped to the conservative mechanical limits above.
void applyCommand(const char *line)
{
  char *comma = (char *)strchr(line, ',');
  if (comma == NULL)
    return;

  char *elbowEnd = NULL;
  long elbow = strtol(line, &elbowEnd, 10);
  if (elbowEnd == line || elbowEnd != comma)
    return;

  char *rotationStart = comma + 1;
  char *rotationEnd = NULL;
  long rotation = strtol(rotationStart, &rotationEnd, 10);
  if (rotationEnd == rotationStart || *rotationEnd != '\0')
    return;

  if (elbow < 0 || elbow > 180 || rotation < 0 || rotation > 180)
    return;

  elbowServo.write(constrain((int)elbow, ELBOW_MIN_DEG, ELBOW_MAX_DEG));
  rotationServo.write(constrain((int)rotation, ROTATION_MIN_DEG, ROTATION_MAX_DEG));
}
