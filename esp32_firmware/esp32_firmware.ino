// ESP32-CAM ball balancer: cam.cpp finds the ball, control.cpp drives the servos.
#include <Arduino.h>
#include "cam.h"
#include "control.h"

static const int usb_baud = 1500000;  // USB, must match view.py

// USB, servos (startup sweep), then camera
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
