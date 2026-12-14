#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_arduino_version.h>
#include <math.h>
#include "sensor.h"

namespace {
#ifndef PITCH_SERVO_GPIO
#define PITCH_SERVO_GPIO -1
#endif
constexpr int servoPin = PITCH_SERVO_GPIO;
#if CONFIG_IDF_TARGET_ESP32S3
static_assert(servoPin == -1 || servoPin == 12,
              "The ESP32-S3 wiring routes the pitch servo to S5 on GPIO12");
#else
static_assert(servoPin == -1 || (GPIO_IS_VALID_OUTPUT_GPIO(servoPin) &&
              !(servoPin >= 6 && servoPin <= 11) &&
              servoPin != 1 && servoPin != 3 && servoPin != 16 &&
              servoPin != 17 && servoPin != 21 && servoPin != 22),
              "Choose an available output GPIO for the pitch servo");
#endif

constexpr uint8_t pwmResolution = 14;
constexpr uint32_t pwmHz = 50;
#if ESP_ARDUINO_VERSION_MAJOR < 3
constexpr uint8_t pwmChannel = 0;
#endif
constexpr int neutralUs = 1500;
constexpr float maxCorrectionUs = 150.0f;
constexpr float targetPitchDeg = 0.0f;
constexpr float servoDirection = 1.0f;
constexpr float kp = 3.0f;
constexpr float ki = 0.4f;
constexpr float kd = 0.15f;
constexpr float maxIntegralUs = 30.0f;
constexpr float rateFilterTimeSec = 0.08f;
constexpr uint32_t controlPeriodMs = 20;
constexpr uint32_t maxSampleAgeMs = 100;

bool servoReady = false;
bool havePreviousSample = false;
uint32_t previousSampleMs = 0;
float previousPitch = 0.0f;
float integralUs = 0.0f;
float filteredPitchRate = 0.0f;

void resetPitchPid() {
    havePreviousSample = false;
    integralUs = 0.0f;
    filteredPitchRate = 0.0f;
}

void writeServo(int pulseUs) {
    const uint32_t duty = pulseUs * (1UL << pwmResolution) / (1000000UL / pwmHz);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(servoPin, duty);
#else
    ledcWrite(pwmChannel, duty);
#endif
}

void updatePitchServo(const SensorState& reading) {
    if (!reading.imu_valid || !isfinite(reading.pitch_deg) ||
        millis() - reading.imu_sample_ms > maxSampleAgeMs) {
        resetPitchPid();
        writeServo(neutralUs);
        return;
    }

    const uint32_t elapsedMs = reading.imu_sample_ms - previousSampleMs;
    if (havePreviousSample && elapsedMs < controlPeriodMs) return;

    const float error = targetPitchDeg - reading.pitch_deg;
    float correctionUs = kp * error;
    if (havePreviousSample && elapsedMs <= maxSampleAgeMs) {
        const float dt = elapsedMs * 0.001f;
        const float pitchRate = (reading.pitch_deg - previousPitch) / dt;
        const float alpha = dt / (rateFilterTimeSec + dt);
        filteredPitchRate += alpha * (pitchRate - filteredPitchRate);
        correctionUs -= kd * filteredPitchRate;

        const float proposedIntegral = constrain(integralUs + ki * error * dt,
                                                 -maxIntegralUs, maxIntegralUs);
        // Allow integration to bring a saturated command back into range.
        const float proposedOutput = correctionUs + proposedIntegral;
        const bool drivesUpperLimit = proposedOutput > maxCorrectionUs && error > 0.0f;
        const bool drivesLowerLimit = proposedOutput < -maxCorrectionUs && error < 0.0f;
        if (!drivesUpperLimit && !drivesLowerLimit) integralUs = proposedIntegral;
    } else {
        resetPitchPid();
    }

    correctionUs = constrain(correctionUs + integralUs, -maxCorrectionUs, maxCorrectionUs);
    writeServo(neutralUs + lroundf(servoDirection * correctionUs));
    previousPitch = reading.pitch_deg;
    previousSampleMs = reading.imu_sample_ms;
    havePreviousSample = true;
}
}

void setup() {
    Serial.begin(115200);
    Sensors_begin();
    if (servoPin < 0) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    servoReady = ledcAttach(servoPin, pwmHz, pwmResolution);
#else
    servoReady = ledcSetup(pwmChannel, pwmHz, pwmResolution) > 0.0;
    if (servoReady) {
        writeServo(neutralUs);
        ledcAttachPin(servoPin, pwmChannel);
    }
#endif
    if (servoReady) writeServo(neutralUs);
    else Serial.println("Pitch servo PWM initialization failed");
}

void loop() {
    const SensorState reading = Sensors_read();
    if (servoReady) updatePitchServo(reading);
    Sensors_print(reading);
}
