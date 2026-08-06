#pragma once
#include <Arduino.h>

// OLED I2C is on Wire1 for this board.  On the QT Py ESP32-S3 that is
// SDA1/GPIO 41 and SCL1/GPIO 40, leaving GPIO 6/7 available for CAN.
constexpr auto P_OLED_SDA = SDA1;
constexpr auto P_OLED_SCL = SCL1;

constexpr auto P_BUTTON = A0;
constexpr auto P_ENC_CLK = 37;
constexpr auto P_ENC_DT = 36;
constexpr auto P_ENC_SW = 35;

constexpr auto P_CAN_TX = 6;
constexpr auto P_CAN_RX = 7;
