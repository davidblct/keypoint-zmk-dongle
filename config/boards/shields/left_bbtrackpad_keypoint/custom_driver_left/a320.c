/*
 * A320 trackpad HID over I2C Driver (Zephyr Input Subsystem)
 * Copyright (c) 2025 ZitaoTech
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT avago_a320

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

#include "a320.h"
#include "trackpad_led.h"

LOG_MODULE_REGISTER(a320, CONFIG_A320_LOG_LEVEL);

#define A320_WORKQ_STACK_SIZE 2048
#define A320_WORKQ_PRIORITY 5

static struct k_mutex a320_i2c_mutex;

K_THREAD_STACK_DEFINE(a320_workq_stack, A320_WORKQ_STACK_SIZE);
static struct k_work_q a320_workq;

#define SCROLL_X_DIR (-CONFIG_A320_SCROLL_X_DIR)
#define SCROLL_Y_DIR CONFIG_A320_SCROLL_Y_DIR
#define SCROLL_DEADZONE CONFIG_A320_SCROLL_DEADZONE
#define SCROLL_INPUT_MAX CONFIG_A320_SCROLL_INPUT_MAX
#define A320_SPEED_DEFAULT CONFIG_A320_SPEED_DEFAULT_PERCENT
#define A320_SPEED_STEP CONFIG_A320_SPEED_STEP_PERCENT
#define A320_SPEED_MIN CONFIG_A320_SPEED_MIN_PERCENT
#define A320_SPEED_MAX CONFIG_A320_SPEED_MAX_PERCENT
#define A320_ACCEL_DEFAULT CONFIG_A320_ACCEL_DEFAULT_PERCENT
#define A320_ACCEL_STEP CONFIG_A320_ACCEL_STEP_PERCENT
#define A320_ACCEL_MIN CONFIG_A320_ACCEL_MIN_PERCENT
#define A320_ACCEL_MAX CONFIG_A320_ACCEL_MAX_PERCENT
#define A320_SPEED_DOWN_KEY_POSITION 32
#define A320_SPEED_UP_KEY_POSITION 33
#define A320_ACCEL_ADJUST_KEY_POSITION 48

#define MOTION_GPIO_NODE DT_NODELABEL(gpio0)
#define MOTION_GPIO_PIN 8
#define MOTION_GPIO_FLAGS (GPIO_ACTIVE_LOW | GPIO_PULL_UP)

#define A320_PACKET_LEN 3
#define TOUCH_IDLE_TIMEOUT 50
#define A320_WDT_TIMEOUT 200

static float scroll_residual_x = 0;
static float scroll_residual_y = 0;
static uint32_t last_activity_time = 0;
static uint16_t a320_speed_percent = A320_SPEED_DEFAULT;
static uint16_t a320_accel_percent = A320_ACCEL_DEFAULT;
#if IS_ENABLED(CONFIG_SETTINGS)
static struct k_work_delayable a320_speed_save_work;
#endif
static bool accel_adjust_key_pressed = false;
uint32_t last_packet_time = 0;
static bool touched = false;

struct a320_config {
    struct i2c_dt_spec i2c;
    struct gpio_dt_spec motion_gpio;
};

struct a320_data {
    const struct device *dev;
    struct k_work work;
    struct gpio_callback motion_cb_data;
    struct k_work_delayable enable_irq_work;
    uint32_t last_packet_time;
    int16_t scroll_residue_x;
    int16_t scroll_residue_y;
};

#if IS_ENABLED(CONFIG_SETTINGS)
static void a320_speed_save_work_handler(struct k_work *work) {
    settings_save_one("keypoint/a320_speed", &a320_speed_percent, sizeof(a320_speed_percent));
    settings_save_one("keypoint/a320_accel", &a320_accel_percent, sizeof(a320_accel_percent));
}

static int a320_speed_settings_load_cb(const char *name, size_t len, settings_read_cb read_cb,
                                          void *cb_arg) {
    const char *next;
    if (settings_name_steq(name, "a320_speed", &next) && next == NULL) {
        if (len != sizeof(a320_speed_percent)) {
            return -EINVAL;
        }

        uint16_t loaded_speed;
        int rc = read_cb(cb_arg, &loaded_speed, sizeof(loaded_speed));
        if (rc >= 0) {
            a320_speed_percent = CLAMP(loaded_speed, A320_SPEED_MIN, A320_SPEED_MAX);
        }

        return MIN(rc, 0);
    }

    if (settings_name_steq(name, "a320_accel", &next) && next == NULL) {
        if (len != sizeof(a320_accel_percent)) {
            return -EINVAL;
        }

        uint16_t loaded_accel;
        int rc = read_cb(cb_arg, &loaded_accel, sizeof(loaded_accel));
        if (rc >= 0) {
            a320_accel_percent = CLAMP(loaded_accel, A320_ACCEL_MIN, A320_ACCEL_MAX);
        }

        return MIN(rc, 0);
    }

    return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(keypoint_a320_speed, "keypoint", NULL,
                               a320_speed_settings_load_cb, NULL, NULL);
#endif

static int a320_speed_adjust(int direction) {
    int next_speed = a320_speed_percent + (direction * A320_SPEED_STEP);
    a320_speed_percent = CLAMP(next_speed, A320_SPEED_MIN, A320_SPEED_MAX);
    indicator_tp_show_speed(a320_speed_percent, A320_SPEED_MIN, A320_SPEED_MAX);
#if IS_ENABLED(CONFIG_SETTINGS)
    k_work_reschedule(&a320_speed_save_work, K_MSEC(CONFIG_ZMK_SETTINGS_SAVE_DEBOUNCE));
#endif
    LOG_INF("A320 speed: %u%%", a320_speed_percent);
    return 0;
}

static int a320_accel_adjust(int direction) {
    int next_accel = a320_accel_percent + (direction * A320_ACCEL_STEP);
    a320_accel_percent = CLAMP(next_accel, A320_ACCEL_MIN, A320_ACCEL_MAX);
    indicator_tp_show_speed(a320_accel_percent, A320_ACCEL_MIN, A320_ACCEL_MAX);
#if IS_ENABLED(CONFIG_SETTINGS)
    k_work_reschedule(&a320_speed_save_work, K_MSEC(CONFIG_ZMK_SETTINGS_SAVE_DEBOUNCE));
#endif
    LOG_INF("A320 acceleration: %u%%", a320_accel_percent);
    return 0;
}

static int a320_position_listener_cb(const zmk_event_t *eh) {
    const struct zmk_position_state_changed *ev = as_zmk_position_state_changed(eh);

    if (ev == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    if (ev->position == A320_ACCEL_ADJUST_KEY_POSITION) {
        accel_adjust_key_pressed = ev->state;
        return ZMK_EV_EVENT_BUBBLE;
    }

    if (!ev->state) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    if (ev->position == A320_SPEED_DOWN_KEY_POSITION) {
        if (accel_adjust_key_pressed) {
            a320_accel_adjust(-1);
        } else {
            a320_speed_adjust(-1);
        }
    } else if (ev->position == A320_SPEED_UP_KEY_POSITION) {
        if (accel_adjust_key_pressed) {
            a320_accel_adjust(1);
        } else {
            a320_speed_adjust(1);
        }
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(a320_position_listener, a320_position_listener_cb);
ZMK_SUBSCRIPTION(a320_position_listener, zmk_position_state_changed);

static int a320_read_packet(const struct device *dev, int8_t *dx, int8_t *dy) {
    const struct a320_config *cfg = dev->config;
    uint8_t buf[A320_PACKET_LEN] = {0};
    uint8_t reg = 0x82;
    int ret;

    k_mutex_lock(&a320_i2c_mutex, K_FOREVER);

    ret = i2c_write_dt(&cfg->i2c, &reg, 1);
    if (ret < 0) {
        goto out;
    }

    ret = i2c_burst_read_dt(&cfg->i2c, 0x82, buf, sizeof(buf));
    if (ret < 0) {
        goto out;
    }

    *dx = (int8_t)buf[1];
    *dy = -(int8_t)buf[2];

out:
    k_mutex_unlock(&a320_i2c_mutex);
    return ret;
}

static void a320_work_cb(struct k_work *work) {
    struct a320_data *data = CONTAINER_OF(work, struct a320_data, work);
    const struct device *dev = data->dev;
    uint32_t now = k_uptime_get_32();

    if (now - last_activity_time > A320_WDT_TIMEOUT) {
        LOG_WRN("A320 watchdog recovery");
        data->scroll_residue_x = 0;
        data->scroll_residue_y = 0;
        scroll_residual_x = 0;
        scroll_residual_y = 0;
        touched = false;
        return;
    }

    int8_t dx = 0;
    int8_t dy = 0;
    int8_t total_dx = 0;
    int8_t total_dy = 0;
    bool got_data = false;

    while (1) {
        int ret = a320_read_packet(dev, &dx, &dy);
        if (ret != 0 || (dx == 0 && dy == 0)) {
            break;
        }

        total_dx += dx;
        total_dy += dy;
        got_data = true;
    }

    static uint32_t last_touch_time = 0;

    if (got_data) {
        last_touch_time = now;
        touched = true;
    } else {
        if (now - last_touch_time > TOUCH_IDLE_TIMEOUT) {
            touched = false;
        }
        return;
    }

    dx = total_dx;
    dy = total_dy;

    int abs_dx = abs(dx);
    int abs_dy = abs(dy);

    if (abs_dx <= SCROLL_DEADZONE) {
        dx = 0;
    } else if (abs_dx > SCROLL_INPUT_MAX) {
        dx = (dx > 0) ? SCROLL_INPUT_MAX : -SCROLL_INPUT_MAX;
    }

    if (abs_dy <= SCROLL_DEADZONE) {
        dy = 0;
    } else if (abs_dy > SCROLL_INPUT_MAX) {
        dy = (dy > 0) ? SCROLL_INPUT_MAX : -SCROLL_INPUT_MAX;
    }

    float speed = sqrtf((float)(dx * dx + dy * dy));
    float scale = (speed > 80)   ? 0.05f
                  : (speed > 40) ? 0.04f
                  : (speed > 20) ? 0.03f
                  : (speed > 5)  ? 0.02f
                                 : 0.015f;
    scale *= a320_accel_percent / 100.0f;
    scale *= a320_speed_percent / 100.0f;

    scroll_residual_x += dx * SCROLL_X_DIR * scale;
    scroll_residual_y += dy * SCROLL_Y_DIR * scale;

    int16_t out_x = (int16_t)scroll_residual_x;
    int16_t out_y = (int16_t)scroll_residual_y;

    scroll_residual_x -= out_x;
    scroll_residual_y -= out_y;

    input_report_rel(dev, INPUT_REL_HWHEEL, out_x, false, K_FOREVER);
    input_report_rel(dev, INPUT_REL_WHEEL, out_y, true, K_FOREVER);

    touched = false;
    data->last_packet_time = now;
    k_msleep(25);
}

static void motion_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins) {
    struct a320_data *data = CONTAINER_OF(cb, struct a320_data, motion_cb_data);

    last_activity_time = k_uptime_get_32();
    k_work_submit_to_queue(&a320_workq, &data->work);
}

bool tp_is_touched(void) { return touched; }

static void a320_enable_irq_work_cb(struct k_work *work) {
    struct k_work_delayable *dwork = CONTAINER_OF(work, struct k_work_delayable, work);
    struct a320_data *data = CONTAINER_OF(dwork, struct a320_data, enable_irq_work);
    const struct device *dev = data->dev;
    const struct a320_config *cfg = dev->config;

    gpio_pin_interrupt_configure_dt(&cfg->motion_gpio, GPIO_INT_EDGE_TO_ACTIVE);

    LOG_INF("A320 IRQ enabled (delayed)");
}

static int a320_init(const struct device *dev) {
    const struct a320_config *cfg = dev->config;
    struct a320_data *data = dev->data;

    if (!i2c_is_ready_dt(&cfg->i2c)) {
        return -ENODEV;
    }
    if (!gpio_is_ready_dt(&cfg->motion_gpio)) {
        return -ENODEV;
    }

    k_mutex_init(&a320_i2c_mutex);
#if IS_ENABLED(CONFIG_SETTINGS)
    k_work_init_delayable(&a320_speed_save_work, a320_speed_save_work_handler);
#endif

    data->dev = dev;
    data->scroll_residue_x = 0;
    data->scroll_residue_y = 0;
    data->last_packet_time = k_uptime_get_32();

    k_work_init(&data->work, a320_work_cb);
    k_work_queue_start(&a320_workq, a320_workq_stack, K_THREAD_STACK_SIZEOF(a320_workq_stack),
                       A320_WORKQ_PRIORITY, NULL);

    gpio_pin_configure_dt(&cfg->motion_gpio, GPIO_INPUT);
    gpio_init_callback(&data->motion_cb_data, motion_isr, BIT(cfg->motion_gpio.pin));
    gpio_add_callback(cfg->motion_gpio.port, &data->motion_cb_data);

    gpio_pin_interrupt_configure_dt(&cfg->motion_gpio, GPIO_INT_EDGE_TO_ACTIVE);

    k_work_init_delayable(&data->enable_irq_work, a320_enable_irq_work_cb);
    k_work_schedule(&data->enable_irq_work, K_MSEC(5));

    LOG_INF("A320 Driver Initialized as always-scroll device");
    return 0;
}

#define A320_DEFINE(inst)                                                                          \
    static struct a320_data a320_data_##inst;                                                      \
    static const struct a320_config a320_config_##inst = {                                         \
        .i2c = I2C_DT_SPEC_INST_GET(inst),                                                         \
        .motion_gpio = {.port = DEVICE_DT_GET(MOTION_GPIO_NODE),                                   \
                        .pin = MOTION_GPIO_PIN,                                                    \
                        .dt_flags = MOTION_GPIO_FLAGS},                                            \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(inst, a320_init, NULL, &a320_data_##inst, &a320_config_##inst,           \
                          POST_KERNEL, 70, NULL);

DT_INST_FOREACH_STATUS_OKAY(A320_DEFINE);
