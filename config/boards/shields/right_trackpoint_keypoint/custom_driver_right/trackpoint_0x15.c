/*
 * TrackPoint HID over I2C Driver (Zephyr Input Subsystem)
 * Copyright (c) 2025 ZitaoTech
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT zmk_trackpoint

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <stdlib.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#if IS_ENABLED(CONFIG_SETTINGS)
#include <zephyr/settings/settings.h>
#endif
#include <math.h>
#include <zmk/event_manager.h>
#include <zmk/events/position_state_changed.h>

#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

#include "custom_led.h"

LOG_MODULE_REGISTER(trackpoint, LOG_LEVEL_DBG);

#define TP_WORKQ_STACK_SIZE 2048
#define TP_WORKQ_PRIORITY 5

static struct k_mutex trackpoint_i2c_mutex;

K_THREAD_STACK_DEFINE(tp_workq_stack, TP_WORKQ_STACK_SIZE);
static struct k_work_q tp_workq;

#define MOUSE_BASE_SPEED (CONFIG_TRACKPOINT_MOUSE_BASE_SPEED_PERCENT / 100.0f)
#define MOUSE_SENS_BASE (CONFIG_TRACKPOINT_MOUSE_SENS_BASE_PERCENT / 100.0f)
#define MOUSE_SENS_STEP (CONFIG_TRACKPOINT_MOUSE_SENS_STEP_PERCENT / 100.0f)
#define TRACKPOINT_SPEED_DEFAULT CONFIG_TRACKPOINT_SPEED_DEFAULT_PERCENT
#define TRACKPOINT_SPEED_STEP CONFIG_TRACKPOINT_SPEED_STEP_PERCENT
#define TRACKPOINT_SPEED_MIN CONFIG_TRACKPOINT_SPEED_MIN_PERCENT
#define TRACKPOINT_SPEED_MAX CONFIG_TRACKPOINT_SPEED_MAX_PERCENT
#define TRACKPOINT_ACCEL_DEFAULT CONFIG_TRACKPOINT_ACCEL_DEFAULT_PERCENT
#define TRACKPOINT_ACCEL_STEP CONFIG_TRACKPOINT_ACCEL_STEP_PERCENT
#define TRACKPOINT_ACCEL_MIN CONFIG_TRACKPOINT_ACCEL_MIN_PERCENT
#define TRACKPOINT_ACCEL_MAX CONFIG_TRACKPOINT_ACCEL_MAX_PERCENT
#define TRACKPOINT_ACCEL_MAX_MULT (CONFIG_TRACKPOINT_ACCEL_MAX_MULT_PERCENT / 100.0f)
#define TRACKPOINT_SPEED_DOWN_KEY_POSITION 34
#define TRACKPOINT_SPEED_UP_KEY_POSITION 35
#define TRACKPOINT_ACCEL_ADJUST_KEY_POSITION 51
#define TRACKPOINT_SCROLL_KEY_POSITION 50
#define TRACKPOINT_SCROLL_SCALE 0.03f

#define MOTION_GPIO_NODE DT_NODELABEL(gpio0)
#define MOTION_GPIO_PIN 7
#define MOTION_GPIO_FLAGS (GPIO_ACTIVE_LOW | GPIO_PULL_UP)

#define TRACKPOINT_PACKET_LEN 7
#define TRACKPOINT_MAGIC_BYTE0 0x50
#define TRACKPOINT_WDT_TIMEOUT 200

static uint32_t last_activity_time = 0;
static uint16_t trackpoint_speed_percent = TRACKPOINT_SPEED_DEFAULT;
static uint16_t trackpoint_accel_percent = TRACKPOINT_ACCEL_DEFAULT;
#if IS_ENABLED(CONFIG_SETTINGS)
static struct k_work_delayable trackpoint_speed_save_work;
#endif
static bool accel_adjust_key_pressed = false;
static bool scroll_key_pressed = false;
static float scroll_residual_x = 0.0f;
static float scroll_residual_y = 0.0f;

#if IS_ENABLED(CONFIG_SETTINGS)
static void trackpoint_speed_save_work_handler(struct k_work *work) {
    settings_save_one("keypoint/trackpoint_speed", &trackpoint_speed_percent,
                      sizeof(trackpoint_speed_percent));
    settings_save_one("keypoint/trackpoint_accel", &trackpoint_accel_percent,
                      sizeof(trackpoint_accel_percent));
}

static int trackpoint_speed_settings_load_cb(const char *name, size_t len,
                                             settings_read_cb read_cb, void *cb_arg) {
    const char *next;
    if (settings_name_steq(name, "trackpoint_speed", &next) && next == NULL) {
        if (len != sizeof(trackpoint_speed_percent)) {
            return -EINVAL;
        }

        uint16_t loaded_speed;
        int rc = read_cb(cb_arg, &loaded_speed, sizeof(loaded_speed));
        if (rc >= 0) {
            trackpoint_speed_percent = CLAMP(loaded_speed, TRACKPOINT_SPEED_MIN, TRACKPOINT_SPEED_MAX);
        }

        return MIN(rc, 0);
    }

    if (settings_name_steq(name, "trackpoint_accel", &next) && next == NULL) {
        if (len != sizeof(trackpoint_accel_percent)) {
            return -EINVAL;
        }

        uint16_t loaded_accel;
        int rc = read_cb(cb_arg, &loaded_accel, sizeof(loaded_accel));
        if (rc >= 0) {
            trackpoint_accel_percent = CLAMP(loaded_accel, TRACKPOINT_ACCEL_MIN, TRACKPOINT_ACCEL_MAX);
        }

        return MIN(rc, 0);
    }

    return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(keypoint_trackpoint_speed, "keypoint", NULL,
                               trackpoint_speed_settings_load_cb, NULL, NULL);
#endif

static int trackpoint_speed_adjust(int direction) {
    int next_speed = trackpoint_speed_percent + (direction * TRACKPOINT_SPEED_STEP);
    trackpoint_speed_percent = CLAMP(next_speed, TRACKPOINT_SPEED_MIN, TRACKPOINT_SPEED_MAX);
    custom_led_show_speed(trackpoint_speed_percent, TRACKPOINT_SPEED_MIN, TRACKPOINT_SPEED_MAX);
#if IS_ENABLED(CONFIG_SETTINGS)
    k_work_reschedule(&trackpoint_speed_save_work, K_MSEC(CONFIG_ZMK_SETTINGS_SAVE_DEBOUNCE));
#endif
    LOG_INF("TrackPoint speed: %u%%", trackpoint_speed_percent);
    return 0;
}

static int trackpoint_accel_adjust(int direction) {
    int next_accel = trackpoint_accel_percent + (direction * TRACKPOINT_ACCEL_STEP);
    trackpoint_accel_percent = CLAMP(next_accel, TRACKPOINT_ACCEL_MIN, TRACKPOINT_ACCEL_MAX);
    custom_led_show_speed(trackpoint_accel_percent, TRACKPOINT_ACCEL_MIN, TRACKPOINT_ACCEL_MAX);
#if IS_ENABLED(CONFIG_SETTINGS)
    k_work_reschedule(&trackpoint_speed_save_work, K_MSEC(CONFIG_ZMK_SETTINGS_SAVE_DEBOUNCE));
#endif
    LOG_INF("TrackPoint acceleration: %u%%", trackpoint_accel_percent);
    return 0;
}

static int trackpoint_position_listener_cb(const zmk_event_t *eh) {
    const struct zmk_position_state_changed *ev = as_zmk_position_state_changed(eh);

    if (ev == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    if (ev->position == TRACKPOINT_ACCEL_ADJUST_KEY_POSITION) {
        accel_adjust_key_pressed = ev->state;
        return ZMK_EV_EVENT_BUBBLE;
    }

    if (ev->state && ev->position == TRACKPOINT_SPEED_DOWN_KEY_POSITION) {
        if (accel_adjust_key_pressed) {
            trackpoint_accel_adjust(-1);
        } else {
            trackpoint_speed_adjust(-1);
        }
        return ZMK_EV_EVENT_BUBBLE;
    }

    if (ev->state && ev->position == TRACKPOINT_SPEED_UP_KEY_POSITION) {
        if (accel_adjust_key_pressed) {
            trackpoint_accel_adjust(1);
        } else {
            trackpoint_speed_adjust(1);
        }
        return ZMK_EV_EVENT_BUBBLE;
    }

    if (ev->position != TRACKPOINT_SCROLL_KEY_POSITION) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    scroll_key_pressed = ev->state;
    if (!scroll_key_pressed) {
        scroll_residual_x = 0.0f;
        scroll_residual_y = 0.0f;
    }

    LOG_DBG("TrackPoint scroll key position %d %s", TRACKPOINT_SCROLL_KEY_POSITION,
            scroll_key_pressed ? "pressed" : "released");
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(trackpoint_position_listener, trackpoint_position_listener_cb);
ZMK_SUBSCRIPTION(trackpoint_position_listener, zmk_position_state_changed);

struct trackpoint_config {
    struct i2c_dt_spec i2c;
    struct gpio_dt_spec motion_gpio;
};

struct trackpoint_data {
    const struct device *dev;
    struct k_work work;
    struct gpio_callback motion_cb_data;
    struct k_work_delayable enable_irq_work;
    uint32_t last_packet_time;
};

#ifdef CONFIG_TRACKPOINT_EXPONENTIAL
#define TRACKPOINT_ACCEL_BASE_GAIN 1.307357f
static inline float trackpoint_exponential_factor(int8_t dx, int8_t dy, uint32_t delta_ms) {
    if (delta_ms == 0) {
        delta_ms = 1;
    }

    int dist = abs(dx) + abs(dy);
    if (dist < 1) {
        return 1.0f;
    }

    float speed = (float)dist / (float)delta_ms;
    float accel_gain = TRACKPOINT_ACCEL_BASE_GAIN * (trackpoint_accel_percent / 100.0f);
    float mult = expf(speed * accel_gain);

    return (mult > TRACKPOINT_ACCEL_MAX_MULT) ? TRACKPOINT_ACCEL_MAX_MULT : mult;
}
#endif

static int trackpoint_read_packet(const struct device *dev, int8_t *dx, int8_t *dy) {
    const struct trackpoint_config *cfg = dev->config;
    uint8_t buf[TRACKPOINT_PACKET_LEN] = {0};

    k_mutex_lock(&trackpoint_i2c_mutex, K_FOREVER);
    int ret = i2c_read_dt(&cfg->i2c, buf, TRACKPOINT_PACKET_LEN);
    k_mutex_unlock(&trackpoint_i2c_mutex);

    if (ret < 0) {
        return ret;
    }

    if (buf[0] != TRACKPOINT_MAGIC_BYTE0) {
        return -EIO;
    }

    *dx = (int8_t)buf[2];
    *dy = (int8_t)buf[3];
    return 0;
}

static void trackpoint_work_cb(struct k_work *work) {
    struct trackpoint_data *data = CONTAINER_OF(work, struct trackpoint_data, work);
    const struct device *dev = data->dev;
    uint32_t now = k_uptime_get_32();

    if (now - last_activity_time > TRACKPOINT_WDT_TIMEOUT) {
        LOG_WRN("TrackPoint watchdog recovery");
        return;
    }

    int8_t dx = 0;
    int8_t dy = 0;
    int ret = trackpoint_read_packet(dev, &dx, &dy);

    if (ret != 0) {
        LOG_WRN("TrackPoint I2C read failed (soft recover)");
        return;
    }

    last_activity_time = now;

    float tp_factor = MOUSE_SENS_BASE + (MOUSE_SENS_STEP * trackpoint_speed_percent);

#ifdef CONFIG_TRACKPOINT_EXPONENTIAL
    uint32_t delta = now - data->last_packet_time;
    float exp_mult = trackpoint_exponential_factor(dx, dy, delta);
#else
    float exp_mult = 1.0f;
#endif

    float fx = dx * MOUSE_BASE_SPEED * tp_factor * exp_mult;
    float fy = dy * MOUSE_BASE_SPEED * tp_factor * exp_mult;

    if (scroll_key_pressed) {
        scroll_residual_x += fx * TRACKPOINT_SCROLL_SCALE;
        scroll_residual_y += fy * TRACKPOINT_SCROLL_SCALE;

        int16_t out_x = (int16_t)scroll_residual_x;
        int16_t out_y = (int16_t)scroll_residual_y;

        scroll_residual_x -= out_x;
        scroll_residual_y -= out_y;

        input_report_rel(dev, INPUT_REL_HWHEEL, -out_x, false, K_NO_WAIT);
        input_report_rel(dev, INPUT_REL_WHEEL, out_y, true, K_NO_WAIT);
    } else {
        input_report_rel(dev, INPUT_REL_X, -(int)fx, false, K_NO_WAIT);
        input_report_rel(dev, INPUT_REL_Y, -(int)fy, true, K_NO_WAIT);
    }

    data->last_packet_time = now;
    k_msleep(5);
}

static void motion_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins) {
    struct trackpoint_data *data = CONTAINER_OF(cb, struct trackpoint_data, motion_cb_data);

    last_activity_time = k_uptime_get_32();
    k_work_submit_to_queue(&tp_workq, &data->work);
}

static void trackpoint_enable_irq_work_cb(struct k_work *work) {
    struct k_work_delayable *dwork = CONTAINER_OF(work, struct k_work_delayable, work);
    struct trackpoint_data *data = CONTAINER_OF(dwork, struct trackpoint_data, enable_irq_work);
    const struct device *dev = data->dev;
    const struct trackpoint_config *cfg = dev->config;

    gpio_pin_interrupt_configure_dt(&cfg->motion_gpio, GPIO_INT_EDGE_TO_ACTIVE);

    LOG_INF("TrackPoint IRQ enabled (delayed)");
}

static int trackpoint_init(const struct device *dev) {
    const struct trackpoint_config *cfg = dev->config;
    struct trackpoint_data *data = dev->data;

    if (!i2c_is_ready_dt(&cfg->i2c)) {
        return -ENODEV;
    }
    if (!gpio_is_ready_dt(&cfg->motion_gpio)) {
        return -ENODEV;
    }

    k_mutex_init(&trackpoint_i2c_mutex);
#if IS_ENABLED(CONFIG_SETTINGS)
    k_work_init_delayable(&trackpoint_speed_save_work, trackpoint_speed_save_work_handler);
#endif

    data->dev = dev;
    data->last_packet_time = k_uptime_get_32();

    k_work_init(&data->work, trackpoint_work_cb);
    k_work_queue_start(&tp_workq, tp_workq_stack, K_THREAD_STACK_SIZEOF(tp_workq_stack),
                       TP_WORKQ_PRIORITY, NULL);

    gpio_pin_configure_dt(&cfg->motion_gpio, GPIO_INPUT);
    gpio_init_callback(&data->motion_cb_data, motion_isr, BIT(cfg->motion_gpio.pin));
    gpio_add_callback(cfg->motion_gpio.port, &data->motion_cb_data);

    k_work_init_delayable(&data->enable_irq_work, trackpoint_enable_irq_work_cb);
    k_work_schedule(&data->enable_irq_work, K_MSEC(5));

    LOG_INF("TrackPoint Driver Initialized as always-mouse device");
    return 0;
}

#define TRACKPOINT_DEFINE(inst)                                                                    \
    static struct trackpoint_data trackpoint_data_##inst;                                          \
    static const struct trackpoint_config trackpoint_config_##inst = {                             \
        .i2c = I2C_DT_SPEC_INST_GET(inst),                                                         \
        .motion_gpio = {.port = DEVICE_DT_GET(MOTION_GPIO_NODE),                                   \
                        .pin = MOTION_GPIO_PIN,                                                    \
                        .dt_flags = MOTION_GPIO_FLAGS},                                            \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(inst, trackpoint_init, NULL, &trackpoint_data_##inst,                    \
                          &trackpoint_config_##inst, POST_KERNEL, 90, NULL);

DT_INST_FOREACH_STATUS_OKAY(TRACKPOINT_DEFINE);
