#pragma once

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

#include "Pins.h"

// LovyanGFX setup for the Waveshare 1.28" round LCD module (GC9A01, 240x240, SPI, no touch).
class Display : public lgfx::LGFX_Device {
  public:
    Display() {
        {
            auto cfg = bus_.config();
            cfg.spi_host = SPI2_HOST;
            cfg.spi_mode = 0;
            cfg.freq_write = 80000000;
            cfg.freq_read = 20000000;
            cfg.dma_channel = SPI_DMA_CH_AUTO;
            cfg.pin_sclk = pins::kLcdSclk;
            cfg.pin_mosi = pins::kLcdMosi;
            cfg.pin_miso = -1;
            cfg.pin_dc = pins::kLcdDc;
            bus_.config(cfg);
            panel_.setBus(&bus_);
        }
        {
            auto cfg = panel_.config();
            cfg.pin_cs = pins::kLcdCs;
            cfg.pin_rst = pins::kLcdRst;
            cfg.pin_busy = -1;
            cfg.panel_width = 240;
            cfg.panel_height = 240;
            cfg.invert = true;
            cfg.rgb_order = false;
            cfg.readable = false;
            cfg.bus_shared = false;
            panel_.config(cfg);
        }
        {
            auto cfg = light_.config();
            cfg.pin_bl = pins::kLcdBl;
            cfg.invert = false;
            cfg.freq = 44100;
            cfg.pwm_channel = 7;
            light_.config(cfg);
            panel_.setLight(&light_);
        }
        setPanel(&panel_);
    }

  private:
    lgfx::Bus_SPI bus_;
    lgfx::Panel_GC9A01 panel_;
    lgfx::Light_PWM light_;
};
