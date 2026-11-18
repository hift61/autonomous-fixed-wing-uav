#include <Arduino.h>
#include "sensor.h"

void setup() {
    Serial.begin(115200);
    Sensors_begin();
}

void loop() {
    Sensors_print(Sensors_read());
}
