#pragma once

#include <stdint.h>

/**
 * @brief Get last non-zero LED brightness that followed backlight
 *
 * This value is NOT cleared when LED fades to 0.
 */
uint8_t custom_led_get_last_valid_brightness(void);
void custom_led_show_speed(uint16_t speed_percent, uint16_t min_percent, uint16_t max_percent);
