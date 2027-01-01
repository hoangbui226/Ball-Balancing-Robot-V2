// Ball balancing robot V2, runs on one ESP32-CAM
#include <Arduino.h>
#include "src/vision/cam.h"
#include "src/control/control.h"

static const int usb_baud = 1500000;  // same as in view.py

void setup() {
  Serial.setTxBufferSize(65536);
  Serial.begin(usb_baud);
  delay(300);
  if (!control_begin()) {
    while (true) {
      delay(1000);
    }
  }
  cam_begin();
}

void loop() {
  cam_loop();
}
