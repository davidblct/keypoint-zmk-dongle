/*
 * Copyright (c) 2023 The ZMK Contributors
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/kernel.h>
#include <zephyr/random/random.h>
#if IS_ENABLED(CONFIG_HWINFO)
#include <zephyr/drivers/hwinfo.h>
#endif
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#include <zmk/battery.h>
#include <zmk/display.h>
#include <zmk/events/usb_conn_state_changed.h>
#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/split/bluetooth/peripheral.h>
#include <zmk/events/split_peripheral_status_changed.h>
#include <zmk/usb.h>
#include <zmk/ble.h>

#include "peripheral_status.h"

LV_IMG_DECLARE(capy_01);
LV_IMG_DECLARE(capy_02);
LV_IMG_DECLARE(capy_03);
LV_IMG_DECLARE(capy_04);
LV_IMG_DECLARE(capy_05);
LV_IMG_DECLARE(capy_06);
LV_IMG_DECLARE(capy_07);
LV_IMG_DECLARE(capy_08);
LV_IMG_DECLARE(capy_09);

static sys_slist_t widgets = SYS_SLIST_STATIC_INIT(&widgets);

struct peripheral_status_state
{
    bool connected;
};

static const lv_img_dsc_t *art_frames[] = {
    &capy_01,
    &capy_02,
    &capy_03,
    &capy_04,
    &capy_05,
    &capy_06,
    &capy_07,
    &capy_08,
    &capy_09,
};

#define ART_FRAME_COUNT (sizeof(art_frames) / sizeof(art_frames[0]))
#define IMAGE_INTERVAL_SECONDS 600

static uint8_t current_img_index = 0;
static uint32_t image_random_salt;
static struct k_work_delayable img_switch_work;

static uint32_t get_image_random_salt(void)
{
    uint32_t salt = 2166136261u;

#if IS_ENABLED(CONFIG_HWINFO)
    uint8_t device_id[8] = {0};
    ssize_t id_size = hwinfo_get_device_id(device_id, sizeof(device_id));

    for (ssize_t i = 0; i < id_size; i++)
    {
        salt = (salt ^ device_id[i]) * 16777619u;
    }
#endif

#if IS_ENABLED(CONFIG_BOARD_ZITAOTECH_KEYPOINT_RIGHT_DG)
    salt ^= 0x9e3779b9u;
#else
    salt ^= 0x85ebca6bu;
#endif

    return salt;
}

static uint32_t next_image_random(void)
{
    return sys_rand32_get() ^ image_random_salt;
}

static void schedule_next_image(void)
{
    k_work_schedule(&img_switch_work, K_SECONDS(IMAGE_INTERVAL_SECONDS));
}

static void draw_top(lv_obj_t *widget, lv_color_t cbuf[], const struct status_state *state)
{
    lv_obj_t *canvas = lv_obj_get_child(widget, 0);

    lv_draw_label_dsc_t label_dsc;
    init_label_dsc(&label_dsc, LVGL_FOREGROUND, &lv_font_montserrat_16, LV_TEXT_ALIGN_RIGHT);

    lv_draw_rect_dsc_t rect_black_dsc;
    init_rect_dsc(&rect_black_dsc, LVGL_BACKGROUND);

    lv_canvas_draw_rect(canvas, 0, 0, CANVAS_SIZE, CANVAS_SIZE, &rect_black_dsc);
    draw_battery(canvas, state);
    lv_canvas_draw_text(canvas, 0, 0, CANVAS_SIZE, &label_dsc,
                        state->connected ? LV_SYMBOL_WIFI : LV_SYMBOL_CLOSE);
    rotate_canvas(canvas, cbuf);
}

static void switch_image(struct k_work *work)
{
    struct zmk_widget_status *widget;

    current_img_index = (current_img_index + 1) % ART_FRAME_COUNT;

    SYS_SLIST_FOR_EACH_CONTAINER(&widgets, widget, node)
    {
        lv_obj_t *art = lv_obj_get_child(widget->obj, 1);
        lv_img_set_src(art, art_frames[current_img_index]);
    }

    schedule_next_image();
}

static void set_battery_status(struct zmk_widget_status *widget,
                               struct battery_status_state state)
{
#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
    widget->state.charging = state.usb_present;
#endif
    widget->state.battery = state.level;
    draw_top(widget->obj, widget->cbuf, &widget->state);
}

static void battery_status_update_cb(struct battery_status_state state)
{
    struct zmk_widget_status *widget;
    SYS_SLIST_FOR_EACH_CONTAINER(&widgets, widget, node) { set_battery_status(widget, state); }
}

static struct battery_status_state battery_status_get_state(const zmk_event_t *eh)
{
    return (struct battery_status_state){
        .level = zmk_battery_state_of_charge(),
#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
        .usb_present = zmk_usb_is_powered(),
#endif
    };
}

ZMK_DISPLAY_WIDGET_LISTENER(widget_battery_status, struct battery_status_state,
                            battery_status_update_cb, battery_status_get_state)
ZMK_SUBSCRIPTION(widget_battery_status, zmk_battery_state_changed);
#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
ZMK_SUBSCRIPTION(widget_battery_status, zmk_usb_conn_state_changed);
#endif

static struct peripheral_status_state get_state(const zmk_event_t *eh)
{
    return (struct peripheral_status_state){.connected = zmk_split_bt_peripheral_is_connected()};
}

static void set_connection_status(struct zmk_widget_status *widget,
                                  struct peripheral_status_state state)
{
    widget->state.connected = state.connected;
    draw_top(widget->obj, widget->cbuf, &widget->state);
}

static void output_status_update_cb(struct peripheral_status_state state)
{
    struct zmk_widget_status *widget;
    SYS_SLIST_FOR_EACH_CONTAINER(&widgets, widget, node) { set_connection_status(widget, state); }
}

ZMK_DISPLAY_WIDGET_LISTENER(widget_peripheral_status, struct peripheral_status_state,
                            output_status_update_cb, get_state)
ZMK_SUBSCRIPTION(widget_peripheral_status, zmk_split_peripheral_status_changed);

int zmk_widget_status_init(struct zmk_widget_status *widget, lv_obj_t *parent)
{
    widget->obj = lv_obj_create(parent);
    lv_obj_set_size(widget->obj, 144, 72);

    lv_obj_t *top = lv_canvas_create(widget->obj);
    lv_obj_align(top, LV_ALIGN_BOTTOM_LEFT, 0, 0);
    lv_canvas_set_buffer(top, widget->cbuf, CANVAS_SIZE, CANVAS_SIZE, LV_IMG_CF_TRUE_COLOR);

    image_random_salt = get_image_random_salt();
    current_img_index = next_image_random() % ART_FRAME_COUNT;

    lv_obj_t *art = lv_img_create(widget->obj);
    lv_img_set_src(art, art_frames[current_img_index]);
    lv_obj_align(art, LV_ALIGN_TOP_LEFT, 20, 0);

    sys_slist_append(&widgets, &widget->node);

    widget_battery_status_init();
    widget_peripheral_status_init();

    static bool work_initialized = false;
    if (!work_initialized)
    {
        k_work_init_delayable(&img_switch_work, switch_image);
        schedule_next_image();
        work_initialized = true;
    }

    return 0;
}

lv_obj_t *zmk_widget_status_obj(struct zmk_widget_status *widget) { return widget->obj; }
