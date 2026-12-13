#pragma once
// Host-only Arduino substitutes, scoped to this test's include directory.
#include <algorithm>
#include <cassert>
#include <string>
typedef unsigned char byte;
using std::min;
using std::max;
#define constrain(v,lo,hi) ((v)<(lo)?(lo):((v)>(hi)?(hi):(v)))
static unsigned long nowMs;
static unsigned long millis() { return nowMs; }
struct Servo {
    bool attached = false;
    void attach(int) { assert(!attached); attached = true; }
    void detach() { assert(attached); attached = false; }
    void write(int angle) { assert(attached && angle >= 0 && angle <= 180); }
};
struct MockSerial {
    std::string input;
    size_t pos = 0;
    void begin(int) {}
    void setTimeout(int) {}
    int available() { return pos < input.size(); }
    int read() { return input[pos++]; }
    template<class T> void print(T) {}
    template<class T> void println(T) {}
} Serial;
