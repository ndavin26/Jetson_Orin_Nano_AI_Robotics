#pragma once

class PIDController {
public:
    PIDController(float kp, float ki, float kd, float outMin, float outMax)
        : kp_(kp), ki_(ki), kd_(kd), outMin_(outMin), outMax_(outMax) {}

    float update(float setpoint, float measurement, float dt) {
        if (dt <= 0.0001f) dt = 0.0001f;
        float error = setpoint - measurement;
        integral_ += error * dt;
        float derivative = (error - prevError_) / dt;
        float output = kp_ * error + ki_ * integral_ + kd_ * derivative;
        if (output > outMax_) {
            output = outMax_;
            integral_ *= 0.96f;
        } else if (output < outMin_) {
            output = outMin_;
            integral_ *= 0.96f;
        }
        prevError_ = error;
        return output;
    }

    void reset() {
        integral_ = 0.0f;
        prevError_ = 0.0f;
    }

private:
    float kp_;
    float ki_;
    float kd_;
    float outMin_;
    float outMax_;
    float integral_ = 0.0f;
    float prevError_ = 0.0f;
};
