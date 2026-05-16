#include <Arduino.h>
#include "PID.h"
#include "EncoderCounter.h"



#include "MotorDriver.h"

// Pin map for ESP32 DevKit + TB6612/DRV8833-style motor driver.


static constexpr uint8_t LEFT_PWM  = 25;
static constexpr uint8_t LEFT_IN1  = 26;
static constexpr uint8_t LEFT_IN2  = 27;
static constexpr uint8_t RIGHT_PWM = 14;



static constexpr uint8_t RIGHT_IN1 = 12;

static constexpr uint8_t RIGHT_IN2 = 13;

static constexpr uint8_t LEFT_ENC_A  = 34;
static constexpr uint8_t LEFT_ENC_B  = 35;

static constexpr uint8_t RIGHT_ENC_A = 32;
static constexpr uint8_t RIGHT_ENC_B = 33;

static constexpr uint8_t ESTOP_PIN = 4;
static constexpr uint8_t BATTERY_ADC_PIN = 36;

static constexpr float TICKS_PER_REV = 600.0f;
static constexpr float TWO_PI = 6.28318530718f;
static constexpr uint32_t CONTROL_PERIOD_US = 10000; // 100 Hz
static constexpr uint32_t COMMAND_TIMEOUT_MS = 500;

EncoderCounter leftEncoder(LEFT_ENC_A, LEFT_ENC_B);
EncoderCounter rightEncoder(RIGHT_ENC_A, RIGHT_ENC_B);
MotorDriver leftMotor(LEFT_PWM, LEFT_IN1, LEFT_IN2, 0);
MotorDriver rightMotor(RIGHT_PWM, RIGHT_IN1, RIGHT_IN2, 1);

PIDController leftPID(0.075f, 0.22f, 0.0015f, -1.0f, 1.0f);
PIDController rightPID(0.075f, 0.22f, 0.0015f, -1.0f, 1.0f);

volatile bool leftTickFlag = false;
volatile bool rightTickFlag = false;

float targetLeftRadS = 0.0f;
float targetRightRadS = 0.0f;
float measuredLeftRadS = 0.0f;
float measuredRightRadS = 0.0f;
uint32_t lastCommandMs = 0;
uint32_t lastControlUs = 0;
uint32_t lastTelemetryMs = 0;

void IRAM_ATTR leftEncoderISR() {
    leftEncoder.updateFromISR();
    leftTickFlag = true;
}


void IRAM_ATTR rightEncoderISR() {

    rightEncoder.updateFromISR();
    rightTickFlag = true;
}

static float parseFloatField(const String& s, int index) {
    int start = 0;
    int field = 0;
    while (field < index) {
        int comma = s.indexOf(',', start);
        if (comma < 0) return 0.0f;
        start = comma + 1;
        field++;
    }
    int end = s.indexOf(',', start);
    if (end < 0) end = s.length();
    return s.substring(start, end).toFloat();

}

static void parseCommand(const String& line) {
    if (!line.startsWith("CMD,")) return;
    targetLeftRadS = parseFloatField(line, 1);
    targetRightRadS = parseFloatField(line, 2);
    lastCommandMs = millis();
}

static int readBatteryMv() {
    int raw = analogRead(BATTERY_ADC_PIN);
    // Assumes 100k/33k divider and 3.3V ADC reference approximation.
    float adcV = (float(raw) / 4095.0f) * 3300.0f;
    float packMv = adcV * (100.0f + 33.0f) / 33.0f;
    return int(packMv);
}


static void controlUpdate() {
    uint32_t nowUs = micros();
    if (nowUs - lastControlUs < CONTROL_PERIOD_US) return;
    float dt = (nowUs - lastControlUs) / 1000000.0f;
    lastControlUs = nowUs;

    long dLeft = leftEncoder.readAndResetDelta();
    long dRight = rightEncoder.readAndResetDelta();
    measuredLeftRadS = (float(dLeft) / TICKS_PER_REV) * TWO_PI / dt;
    measuredRightRadS = (float(dRight) / TICKS_PER_REV) * TWO_PI / dt;


    bool commandExpired = millis() - lastCommandMs > COMMAND_TIMEOUT_MS;
    bool estopPressed = digitalRead(ESTOP_PIN) == LOW;
    if (commandExpired || estopPressed) {
        targetLeftRadS = 0.0f;
        targetRightRadS = 0.0f;
        leftPID.reset();
        rightPID.reset();
        leftMotor.set(0.0f);
        rightMotor.set(0.0f);
        return;
    }


    float leftOut = leftPID.update(targetLeftRadS, measuredLeftRadS, dt);
    float rightOut = rightPID.update(targetRightRadS, measuredRightRadS, dt);
    leftMotor.set(leftOut);
    rightMotor.set(rightOut);
}

static void sendTelemetry() {
    uint32_t now = millis();
    if (now - lastTelemetryMs < 50) return;
    lastTelemetryMs = now;


    float leftRpm = measuredLeftRadS * 60.0f / TWO_PI;
    float rightRpm = measuredRightRadS * 60.0f / TWO_PI;
    float yawRateDps = (rightRpm - leftRpm) * 0.30f;
    int batteryMv = readBatteryMv();
    bool estop = digitalRead(ESTOP_PIN) == LOW;

    Serial.print("TEL,");
    Serial.print(leftEncoder.read());
    Serial.print(',');
    Serial.print(rightEncoder.read());
    Serial.print(',');
    Serial.print(leftRpm, 3);
    Serial.print(',');

    Serial.print(rightRpm, 3);
    Serial.print(',');
    Serial.print(yawRateDps, 3);
    Serial.print(',');
    Serial.print(batteryMv);
    Serial.print(',');
    Serial.println(now);
}

void setup() {
    Serial.begin(115200);
    pinMode(ESTOP_PIN, INPUT_PULLUP);

    analogReadResolution(12);

    leftEncoder.begin();
    rightEncoder.begin();
    leftMotor.begin();
    rightMotor.begin();

    attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), leftEncoderISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), rightEncoderISR, CHANGE);

    lastCommandMs = millis();
    lastControlUs = micros();


    
    Serial.println("READY,ESP32_MOTOR_CONTROLLER,100HZ");
}

void loop() {
    while (Serial.available()) {
        String line = Serial.readStringUntil('\n');
        line.trim();
        parseCommand(line);
    }
    controlUpdate();
    sendTelemetry();
}
