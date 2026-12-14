# ESP32 sensor and pitch servo

This directory is a separate PlatformIO project. The default `esp32-s3` environment uses the ESP32-S3-DevKitC-1 board definition (8 MB flash). Confirm the module's flash size before uploading. The `esp32dev` environment is available for the original ESP32 wiring.

The MPU-9250 and BMP280 share the I2C bus at addresses 0x68 and 0x76. The GPS UART runs at 9600 baud.

| Signal | ESP32-S3 GPIO | Use in firmware |
| --- | --- | --- |
| MPU-9250 and BMP280 SDA / SCL | 4 / 5 | I2C |
| GPS TX / GPS RX | 16 / 17 | GPS RX input / optional TX for GPS setup |
| S1 front left / S2 front right | 8 / 9 | No PWM |
| S3 rear left / S4 rear right | 10 / 11 | No PWM |
| S5 tail | 12 | Pitch servo PWM |
| ESC signal | 18 | No PWM |

For the original `esp32dev` environment, I2C uses GPIO21/22 and GPS uses GPIO16/17.

Call `Sensors_begin()` once from `setup()`. Each call to `Sensors_read()` parses pending GPS bytes, updates sensors and filters, and **returns a `SensorState` copy**. For example:

```cpp
SensorState current = Sensors_read();
if (current.gps_valid && current.imu_valid) {
    // Use current.latitude_deg, current.longitude_deg,
    // current.roll_deg, current.pitch_deg, current.magnetic_heading_deg.
}
```

Check the matching `*_valid` field before using a measurement. `north_m`, `east_m`, and horizontal velocity are GPS-based local estimates. `altitude_m` starts from GPS altitude and tracks BMP280 pressure changes. `magnetic_heading_deg` is magnetic heading, while `gps_course_deg` is direction of travel. `imu_sample_ms` records the latest IMU sample time in ESP32 uptime milliseconds.

## Pitch servo bench setup

The default ESP32-S3 build uses MPU-9250 pitch to drive the S5 tail servo toward a 0° setpoint. Confirm that S5 moves the elevator before powering the servo. The original ESP32 build leaves PWM disabled unless you add `build_flags = -DPITCH_SERVO_GPIO=<confirmed GPIO number>` under `[env:esp32dev]` in `platformio.ini`.

In `src/main.cpp`, set `neutralUs`, `maxCorrectionUs`, and `servoDirection` for the actual servo and linkage. The initial bench settings are 50 Hz, 1500 µs neutral, and ±150 µs correction. With propulsion disconnected, tilt the aircraft by hand and verify that the surface moves in the direction that would restore level pitch. Change `servoDirection` to `-1.0f` if the response is reversed.

The pitch controller uses all three PID terms. Starting bench gains are `kp = 3.0` µs/°, `ki = 0.4` µs/(°·s), and `kd = 0.15` µs·s/°. The derivative uses a filtered measured pitch rate, and the integral contribution is limited to ±30 µs and stops accumulating toward a saturated output. An invalid or non-finite pitch reading or an IMU sample older than 100 ms commands neutral and clears the controller state. Tune the gains and setpoint for the actual airframe and IMU mounting.
