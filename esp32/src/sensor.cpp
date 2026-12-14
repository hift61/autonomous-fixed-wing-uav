#include "sensor.h"

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <TinyGPS++.h>
#include <MPU9250.h>
#include <math.h>

namespace {
constexpr uint8_t MPU_ADDR = 0x68;
constexpr uint8_t BMP_ADDR = 0x76;
#if CONFIG_IDF_TARGET_ESP32S3
constexpr int i2cSda = 4;
constexpr int i2cScl = 5;
#else
constexpr int i2cSda = 21;
constexpr int i2cScl = 22;
#endif
constexpr float METERS_PER_DEGREE = 111319.49f;
constexpr float GPS_POSITION_GAIN = 0.6f;
constexpr float GPS_VELOCITY_GAIN = 0.15f;

MPU9250 imu;
Adafruit_BMP280 bmp;
TinyGPSPlus gps;
SensorState state;
bool imuReady = false;
bool bmpReady = false;
bool originReady = false;
double originLat = 0.0;
double originLon = 0.0;
float originCosLat = 1.0f;
uint32_t lastGpsFixMs = 0;
uint32_t lastBmpReadMs = 0;
float baroReferencePa = 0.0f;
float previousBaroRelativeM = 0.0f;
}

void Sensors_begin() {
    Wire.begin(i2cSda, i2cScl);
    Serial2.begin(9600, SERIAL_8N1, 16, 17);

    imu.setMagneticDeclination(0.0f);  // Output magnetic heading, not true north.
    imuReady = imu.setup(MPU_ADDR);
    bmpReady = bmp.begin(BMP_ADDR);
}

void Sensors_update() {
    while (Serial2.available()) gps.encode(Serial2.read());
    const uint32_t now = millis();

    if (imuReady && imu.update()) {
        state.imu_valid = true;
        state.imu_sample_ms = now;
        state.roll_deg = imu.getRoll();
        state.pitch_deg = imu.getPitch();
        state.magnetic_heading_deg = imu.getYaw();
        state.magnetic_heading_valid = true;
    }
    if (now - state.imu_sample_ms > 500) {
        state.imu_valid = false;
        state.magnetic_heading_valid = false;
    }

    if (bmpReady && now - lastBmpReadMs >= 50) {
        lastBmpReadMs = now;
        const float temperature = bmp.readTemperature();
        const float pressure = bmp.readPressure();
        state.bmp_valid = isfinite(temperature) && isfinite(pressure) && pressure > 0.0f;
        if (state.bmp_valid) {
            state.temperature_c = temperature;
            state.pressure_pa = pressure;
            if (state.altitude_valid) {
                if (baroReferencePa == 0.0f) {
                    baroReferencePa = pressure;
                    previousBaroRelativeM = 0.0f;
                }
                const float relativeM = 44330.0f *
                    (1.0f - powf(pressure / baroReferencePa, 0.190295f));
                state.altitude_m += relativeM - previousBaroRelativeM;
                previousBaroRelativeM = relativeM;
            }
        }
    }

    if (gps.location.isUpdated() && gps.location.isValid()) {
        const double latitude = gps.location.lat();
        const double longitude = gps.location.lng();
        if (!originReady) {
            originLat = latitude;
            originLon = longitude;
            originCosLat = cosf((float)(originLat * DEG_TO_RAD));
            originReady = true;
        } else {
            const float measuredN = (float)((latitude - originLat) * METERS_PER_DEGREE);
            const float measuredE = (float)((longitude - originLon) * METERS_PER_DEGREE * originCosLat);
            const float dt = (now - lastGpsFixMs) * 0.001f;
            if (dt > 0.0f && dt < 10.0f) {
                const float predictedN = state.north_m + state.velocity_n_mps * dt;
                const float predictedE = state.east_m + state.velocity_e_mps * dt;
                const float errorN = measuredN - predictedN;
                const float errorE = measuredE - predictedE;
                state.north_m = predictedN + GPS_POSITION_GAIN * errorN;
                state.east_m = predictedE + GPS_POSITION_GAIN * errorE;
                state.velocity_n_mps += GPS_VELOCITY_GAIN * errorN / dt;
                state.velocity_e_mps += GPS_VELOCITY_GAIN * errorE / dt;
            } else {
                state.north_m = measuredN;
                state.east_m = measuredE;
            }
        }
        lastGpsFixMs = now;
        if (gps.speed.isValid() && gps.course.isValid()) {
            const float courseRad = (float)(gps.course.deg() * DEG_TO_RAD);
            state.ground_speed_mps = (float)gps.speed.mps();
            state.gps_course_deg = (float)gps.course.deg();
            state.velocity_n_mps = 0.5f * state.velocity_n_mps +
                0.5f * state.ground_speed_mps * cosf(courseRad);
            state.velocity_e_mps = 0.5f * state.velocity_e_mps +
                0.5f * state.ground_speed_mps * sinf(courseRad);
        }
        state.latitude_deg = originLat + state.north_m / METERS_PER_DEGREE;
        state.longitude_deg = originLon + state.east_m / (METERS_PER_DEGREE * originCosLat);
    }
    state.gps_valid = originReady && now - lastGpsFixMs < 3000;

    if (gps.altitude.isUpdated() && gps.altitude.isValid()) {
        const float gpsAltitude = (float)gps.altitude.meters();
        if (!state.altitude_valid) {
            state.altitude_m = gpsAltitude;
            state.altitude_valid = true;
        } else {
            state.altitude_m = 0.98f * state.altitude_m + 0.02f * gpsAltitude;
        }
    }
    state.updated_ms = now;
}

const SensorState& Sensors_state() {
    return state;
}

SensorState Sensors_read() {
    Sensors_update();
    return state;
}

void Sensors_print(const SensorState& reading) {
    static uint32_t lastPrintMs = 0;
    const uint32_t now = millis();
    if (now - lastPrintMs < 1000) return;
    lastPrintMs = now;

    if (reading.imu_valid) {
        Serial.printf("자세: roll %.1f deg, pitch %.1f deg, magnetic heading %.1f deg\n",
                      reading.roll_deg, reading.pitch_deg, reading.magnetic_heading_deg);
    }
    if (reading.gps_valid) {
        Serial.printf("위치: %.6f, %.6f | 수평속도: %.2f m/s | GPS 이동방향: %.1f deg\n",
                      reading.latitude_deg, reading.longitude_deg,
                      reading.ground_speed_mps, reading.gps_course_deg);
    }
    if (reading.altitude_valid) Serial.printf("고도: %.1f m\n", reading.altitude_m);
    if (reading.bmp_valid) {
        Serial.printf("온도: %.1f C | 기압: %.0f Pa\n",
                      reading.temperature_c, reading.pressure_pa);
    }
}
