#pragma once

#include <stdint.h>

struct SensorState {
    bool imu_valid = false;
    bool bmp_valid = false;
    bool gps_valid = false;
    bool altitude_valid = false;
    bool magnetic_heading_valid = false;

    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    float magnetic_heading_deg = 0.0f;

    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    float north_m = 0.0f;
    float east_m = 0.0f;
    float velocity_n_mps = 0.0f;
    float velocity_e_mps = 0.0f;
    float ground_speed_mps = 0.0f;
    float gps_course_deg = 0.0f;

    float altitude_m = 0.0f;
    float temperature_c = 0.0f;
    float pressure_pa = 0.0f;
    uint32_t updated_ms = 0;
    uint32_t imu_sample_ms = 0;
};

void Sensors_begin();
void Sensors_update();
const SensorState& Sensors_state();
SensorState Sensors_read();
void Sensors_print(const SensorState& reading);
