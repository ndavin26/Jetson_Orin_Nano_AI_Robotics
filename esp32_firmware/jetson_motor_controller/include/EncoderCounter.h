#pragma once



#include <Arduino.h>




class EncoderCounter {
public:
    EncoderCounter(uint8_t pinA, uint8_t pinB) : pinA_(pinA), pinB_(pinB) {}

    void begin() {
        pinMode(pinA_, INPUT_PULLUP);
        pinMode(pinB_, INPUT_PULLUP);
    }

    void updateFromISR() {
        bool a = digitalRead(pinA_);
        bool b = digitalRead(pinB_);
        ticks_ += (a == b) ? 1 : -1;
    }

    long read() const { return ticks_; }

    long readAndResetDelta() {
        long now = ticks_;
        long delta = now - lastTicks_;
        lastTicks_ = now;
        return delta;
    }

private:
    uint8_t pinA_;
    uint8_t pinB_;
    volatile long ticks_ = 0;
    long lastTicks_ = 0;
};
