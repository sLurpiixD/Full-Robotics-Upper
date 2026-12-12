// In this directory, run cl /EHsc /I. ReleaseTest.cpp && ReleaseTest.exe
#include <cstdio>
#include <vector>
#include "Servo.h"
// Arduino generates forward declarations when building an .ino.
void readSerial(); void parseLine(char*); void parseAngles(); void parseConfig();
void parseSafety(); void parseLock(const char*); void parseReference(const char*);
void parseRelease(); void sendArmed(); void parkServo(byte); void moveServo(byte,float);
void attachAtNeutral(byte); void detachServo(byte);
#include "../../../Arduino ino/Kinect_Servo_Controller/Kinect_Servo_Controller.ino"

static void send(const std::string& line) {
    Serial.input = line + "\r\n";
    Serial.pos = 0;
    loop();
}
static std::string frame(char type, std::vector<int> fields, int angle = -1) {
    if (angle >= 0) fields.insert(fields.end(), SERVO_COUNT, angle);
    std::string s = "<";
    s += type;
    int sum = 0;
    for (int n : fields) {
        s += "," + std::to_string(n);
        sum = (sum + n) & 255;
    }
    return s + "," + std::to_string(sum) + ">";
}
static void tick(int count) {
    while (count--) { nowMs += 10; loop(); }
}
int main() {
    setup();
    std::vector<int> config;
    for (int i=0; i<SERVO_COUNT; ++i)
        config.insert(config.end(), {45,200,120,0,180});
    send(frame('C',config));
    assert(configReceived);
    const auto arm = frame('R',{65535,7},90);
    const auto move = frame('A',{1,0,65535,7},135);
    for (int partial=0; partial<=1; ++partial) {
        send(arm);
        assert(neutralApplied && !servoLock);
        for (int n=0; n<15; ++n) { send(move); tick(10); }
        send("<L,1,1>");
        assert(servoLock && currentAngle[0] > 120);
        send("<R,1>");
        send(frame('R',{0,0},90));
        send(arm.substr(0,arm.rfind(',')+1)+"0>");
        send(arm.substr(0,arm.size()-1));
        send(arm+",0>");
        send("<L,bad,0>");
        assert(servoLock);
        send(arm);
        assert(!servoLock);
        send("<X,1,1>");
        tick(5);
        send("<L,1,1>");
        assert(!servoLock && !neutralApplied);
        send(move);
        for (int i=0; i<SERVO_COUNT; ++i)
            assert(parking[i] && releaseAfterPark[i] && servos[i].attached);
        if (partial) {
            send(frame('R',{1,0},90));
            send(move);
            send("<L,1,1>");
            assert(servoLock && neutralApplied);
        } else {
            send("<X,1,1>");
        }
        tick(600);
        for (int i=partial; i<SERVO_COUNT; ++i)
            assert(!servos[i].attached && !servoAttached[i] && currentAngle[i]==90);
        if (partial) {
            assert(servos[0].attached);
            send("<X,1,1>");
            tick(600);
            assert(!servos[0].attached);
        }
    }
    puts("PASS: release, late Freeze, invalid frames, repeat stop, partial re-arm, 19 channels");
}
