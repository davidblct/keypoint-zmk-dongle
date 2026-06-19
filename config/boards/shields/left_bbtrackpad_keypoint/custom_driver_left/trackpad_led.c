/*
 * Copyright (c) 2023 ZitaoTech
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/led.h>
#include <zephyr/logging/log.h>

#include "trackpad_led.h"

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

BUILD_ASSERT(DT_HAS_CHOSEN(zmk_trackpad_led),
             "CONFIG_ZMK_TRACKPAD_LED enabled but no zmk,trackpad_led chosen node found");

static const struct device *const led_dev = DEVICE_DT_GET(DT_CHOSEN(zmk_trackpad_led));

#define CHILD_COUNT(...) +1
#define DT_NUM_CHILD(node_id) (DT_FOREACH_CHILD(node_id, CHILD_COUNT))
#define INDICATOR_LED_NUM_LEDS (DT_NUM_CHILD(DT_CHOSEN(zmk_trackpad_led)))

#define BRT_MIN 10
#define OFF_DELAY_MS 3000

static struct k_work_delayable auto_off_work;

static void set_led_brightness(uint8_t level) {
    if (!device_is_ready(led_dev)) {
        LOG_ERR("LED device not ready");
        return;
    }

    for (int i = 0; i < INDICATOR_LED_NUM_LEDS; i++) {
        int err = led_set_brightness(led_dev, i, level);
        if (err < 0) {
            LOG_ERR("Failed to set LED[%d] brightness: %d", i, err);
        }
    }
}

uint8_t indicator_tp_get_last_valid_brightness(void) { return 0; }

static void auto_off_handler(struct k_work *work) { set_led_brightness(0); }

void indicator_tp_show_speed(uint16_t speed_percent, uint16_t min_percent, uint16_t max_percent) {
    uint8_t led_level = BRT_MIN;

    if (max_percent > min_percent) {
        uint16_t clamped = CLAMP(speed_percent, min_percent, max_percent);
        uint32_t range = max_percent - min_percent;
        uint32_t scaled = (uint32_t)(clamped - min_percent) * (100 - BRT_MIN);
        led_level = BRT_MIN + (scaled / range);
    }

    set_led_brightness(led_level);
    k_work_cancel_delayable(&auto_off_work);
    k_work_reschedule(&auto_off_work, K_MSEC(OFF_DELAY_MS));
}

static int indicator_tp_init(void) {
    if (!device_is_ready(led_dev)) {
        LOG_ERR("LED indicator_tp device not ready");
        return -ENODEV;
    }

    k_work_init_delayable(&auto_off_work, auto_off_handler);
    set_led_brightness(0);
    LOG_INF("Trackpad LED disabled");
    return 0;
}

SYS_INIT(indicator_tp_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
