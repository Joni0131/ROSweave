#ifndef MAIN_H
#define MAIN_H

#define MAX_PUBLISHER 7
#define MAX_SUBSCRIBER 5
// Must not exceed RMW_UXRCE_MAX_SERVICES in the prebuilt libmicroros
// (the micro_ros_platformio metas set it to 1). A larger value makes the
// second rclc_service_init_default() fail and RCCHECK() enter error_loop().
#define MAX_SERVICES 1
// Executor slice, in milliseconds. Configuration::spin() runs three
// rclc_executor_spin_some() calls per loop, so this is the maximum time each
// one may block. The old value (100 ms) plus an extra delay(100) stretched
// the loop to as much as ~400 ms; 10 ms keeps it around 30 ms worst case
// while still yielding to the Wi-Fi/IDF tasks between slices.
#define SPINTIME_MS 10
#define NODE_NAME "carcore"
// Mode pin: GPIO5. Was GPIO15, but this board routes UART1 to GPIO15/16 and
// the scanner UART would collide with the mode check at boot.
#define MODE_PIN 5

#include <Arduino.h>

#include "Configuration.h"
#include "MyWebServer.h"

void setup();

void loop();

#endif