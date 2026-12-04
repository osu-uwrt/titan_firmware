/**
 * @file ledc_driver.h
 * @author Ohio State Underwater Robotic Team (UWRT)
 * @brief Header File for describing the LED drivers for Talos.
 * @version 0.1
 * @date 2026-09-18
 *
 * @copyright Copyright (c) 2026
 *
 */

#ifndef LEDC_DRIVER_H_
#define LEDC_DRIVER_H_

// #include "stdio.h"
#include "pico/types.h"

typedef enum status_mode { MODE_SOLID, MODE_SLOW_FLASH, MODE_FAST_FLASH, MODE_BREATH } status_mode;
typedef struct led_rgb_t led_rgb_t;

void led_set(status_mode mode, uint8_t red, uint8_t green, uint8_t blue);
void led_flash(uint8_t red, uint8_t green, uint8_t blue);
void led_singleton(uint8_t red, uint8_t green, uint8_t blue);
void led_enable(void);
void led_disable(void);

static inline void led_clear(void) {
    led_set(MODE_SOLID, 0, 0, 0);
}

void ledc_init();
void led_depth_set(float depth);

void update_led_status();
void monitor_depth();
void monitor_temperature();

#endif
