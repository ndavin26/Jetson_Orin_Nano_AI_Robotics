#pragma once


#include <Arduino.h>




class MotorDriver {
public:
    MotorDriver(uint8_t pwmPin, uint8_t in1Pin, uint8_t in2Pin, uint8_t pwmChannel)
        : pwmPin_(pwmPin), in1Pin_(in1Pin), in2Pin_(in2Pin), pwmChannel_(pwmChannel) {}

    void begin() {
        pinMode(in1Pin_, OUTPUT);
        pinMode(in2Pin_, OUTPUT);
        ledcSetup(pwmChannel_, 20000, 10);
        ledcAttachPin(pwmPin_, pwmChannel_);
        set(0.0f);
    }

    void set(float value) {
        value = constrain(value, -1.0f, 1.0f);
        if (value > 0.001f) {
            digitalWrite(in1Pin_, HIGH);
            digitalWrite(in2Pin_, LOW);
        } else if (value < -0.001f) {
            digitalWrite(in1Pin_, LOW);
            digitalWrite(in2Pin_, HIGH);
        } else {
            digitalWrite(in1Pin_, LOW);
            digitalWrite(in2Pin_, LOW);
        }
        int duty = int(fabs(value) * 1023.0f);
        ledcWrite(pwmChannel_, duty);
    }

private:
    uint8_t pwmPin_;
    uint8_t in1Pin_;
    uint8_t in2Pin_;
    uint8_t pwmChannel_;
};
