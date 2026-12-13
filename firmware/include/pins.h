// Wiring. The same GPIO numbers are broken out on the XIAO ESP32S3 (D0-D3, D8, D9)
// and on the ESP32-S3-Zero / SuperMini (GP1-GP4, GP7, GP8).
#pragma once

#define PIN_HIP_L 1    // XIAO D0
#define PIN_HIP_R 2    // XIAO D1
#define PIN_ANKLE_L 3  // XIAO D2
#define PIN_ANKLE_R 4  // XIAO D3
#define PIN_BUZZER 7   // XIAO D8, passive piezo to GND (optional)
#define PIN_TOUCH 8    // XIAO D9, wire to copper tape inside the head (optional)
#define PIN_LED 21     // on-board LED
