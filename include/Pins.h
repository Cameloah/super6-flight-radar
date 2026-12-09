#pragma once

// Wiring: ESP32-S3 Super Mini <-> Waveshare 1.28" round LCD module (GC9A01, 240x240)
// GPIO 10/11/12 are the S3's native FSPI pins (CS/MOSI/SCLK), so SPI runs at full speed.
namespace pins {
constexpr int kLcdSclk = 12; // LCD "CLK"
constexpr int kLcdMosi = 11; // LCD "DIN"
constexpr int kLcdCs = 10;   // LCD "CS"
constexpr int kLcdDc = 9;    // LCD "DC"
constexpr int kLcdRst = 8;   // LCD "RST"
constexpr int kLcdBl = 7;    // LCD "BL" (PWM brightness)
constexpr int kButton = 4;   // push button to GND, internal pull-up
} // namespace pins
