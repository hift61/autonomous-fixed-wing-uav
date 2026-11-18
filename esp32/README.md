# ESP32 sensor module

This directory is a separate PlatformIO project. Open `esp32` in VS Code and build the `esp32dev` environment. It does not use the STM32 `Core/` sources.

Sensors: MPU-9250 with built-in AK8963 magnetometer, BMP280, and UART GPS. Connect both I2C sensors to SDA 21 and SCL 22; GPS TX to ESP32 RX 16 and GPS RX to ESP32 TX 17. Default I2C addresses are 0x68 and 0x76, and GPS UART is 9600 baud.

Call `Sensors_begin()` once from `setup()`. Each call to `Sensors_read()` parses pending GPS bytes, updates sensors and filters, and **returns a `SensorState` copy**. For example:

```cpp
SensorState current = Sensors_read();
if (current.gps_valid && current.imu_valid) {
    // Use current.latitude_deg, current.longitude_deg,
    // current.roll_deg, current.pitch_deg, current.magnetic_heading_deg.
}
```

Check the matching `*_valid` field before using a measurement. `north_m`, `east_m`, and horizontal velocity are GPS-based local estimates. `altitude_m` starts from GPS altitude and tracks BMP280 pressure changes. `magnetic_heading_deg` is magnetic heading, while `gps_course_deg` is direction of travel. This is a sensor-state module, not an inertial dead-reckoning or flight-control system. Sensor wiring, calibration, and real readings still need hardware verification.
