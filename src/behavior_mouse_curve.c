/*
 * Copyright (c) 2026 Jared Meakin
 * SPDX-License-Identifier: MIT
 *
 * Uses the same direct press/release and input-listener model as ZMK's
 * behavior_input_two_axis.c; only the speed curve differs.
 */

#define DT_DRV_COMPAT zmk_behavior_mouse_curve

#include <drivers/behavior.h>
#include <dt-bindings/zmk/pointing.h>
#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zmk/behavior.h>

struct axis_state {
    int16_t speed;
    int64_t started_ms;
    float remainder;
};

struct mouse_curve_data {
    struct k_work_delayable tick_work;
    const struct device *dev;
    struct axis_state x;
    struct axis_state y;
};

struct mouse_curve_config {
    uint16_t x_code;
    uint16_t y_code;
    uint8_t trigger_period_ms;
    uint16_t tap_ramp_ms;
    uint16_t tap_speed;
    uint16_t cruise_at_ms;
    uint8_t cruise_percent;
    uint16_t max_at_ms;
};

static float smoothstep(float fraction) { return fraction * fraction * (3.0f - 2.0f * fraction); }

static float mouse_speed(const struct mouse_curve_config *cfg, int16_t maximum, int64_t elapsed_ms) {
    const float full = maximum < 0 ? -(float)maximum : (float)maximum;
    const float tap = MIN((float)cfg->tap_speed, full);
    const float cruise = MAX(tap, full * cfg->cruise_percent / 100.0f);

    if (elapsed_ms < cfg->tap_ramp_ms) {
        return tap * (float)elapsed_ms / cfg->tap_ramp_ms;
    }
    if (elapsed_ms < cfg->cruise_at_ms) {
        const float part = (float)(elapsed_ms - cfg->tap_ramp_ms) /
                           (cfg->cruise_at_ms - cfg->tap_ramp_ms);
        return tap + (cruise - tap) * smoothstep(part);
    }
    if (elapsed_ms < cfg->max_at_ms) {
        const float part = (float)(elapsed_ms - cfg->cruise_at_ms) /
                           (cfg->max_at_ms - cfg->cruise_at_ms);
        return cruise + (full - cruise) * smoothstep(part);
    }
    return full;
}

static int16_t axis_step(const struct mouse_curve_config *cfg, struct axis_state *axis, int64_t now) {
    if (axis->speed == 0) {
        return 0;
    }

    const float magnitude = mouse_speed(cfg, axis->speed, MAX(0, now - axis->started_ms));
    const float signed_speed = axis->speed < 0 ? -magnitude : magnitude;
    const float movement = signed_speed * cfg->trigger_period_ms / 1000.0f + axis->remainder;
    const int16_t integral = (int16_t)movement;
    axis->remainder = movement - integral;
    return integral;
}

static void tick_work_cb(struct k_work *work) {
    struct mouse_curve_data *data = CONTAINER_OF(k_work_delayable_from_work(work),
                                                struct mouse_curve_data, tick_work);
    const struct mouse_curve_config *cfg = data->dev->config;
    const int64_t now = k_uptime_get();
    const int16_t x = axis_step(cfg, &data->x, now);
    const int16_t y = axis_step(cfg, &data->y, now);

    if (x != 0) {
        input_report_rel(data->dev, cfg->x_code, x, y == 0, K_NO_WAIT);
    }
    if (y != 0) {
        input_report_rel(data->dev, cfg->y_code, y, true, K_NO_WAIT);
    }
    if (data->x.speed != 0 || data->y.speed != 0) {
        k_work_schedule(&data->tick_work, K_MSEC(cfg->trigger_period_ms));
    }
}

static void update_axis(struct axis_state *axis, int16_t amount, int64_t now) {
    const int16_t previous = axis->speed;
    axis->speed += amount;
    if (previous == 0 && axis->speed != 0) {
        axis->started_ms = now;
        axis->remainder = 0;
    } else if (axis->speed == 0) {
        axis->started_ms = 0;
        axis->remainder = 0;
    }
}

static void adjust(const struct device *dev, int16_t dx, int16_t dy) {
    struct mouse_curve_data *data = dev->data;
    const struct mouse_curve_config *cfg = dev->config;
    const int64_t now = k_uptime_get();

    update_axis(&data->x, dx, now);
    update_axis(&data->y, dy, now);
    if (data->x.speed != 0 || data->y.speed != 0) {
        k_work_schedule(&data->tick_work, K_MSEC(cfg->trigger_period_ms));
    } else {
        k_work_cancel_delayable(&data->tick_work);
    }
}

static int on_pressed(struct zmk_behavior_binding *binding, struct zmk_behavior_binding_event event) {
    const struct device *dev = zmk_behavior_get_binding(binding->behavior_dev);
    adjust(dev, MOVE_X_DECODE(binding->param1), MOVE_Y_DECODE(binding->param1));
    return 0;
}

static int on_released(struct zmk_behavior_binding *binding, struct zmk_behavior_binding_event event) {
    const struct device *dev = zmk_behavior_get_binding(binding->behavior_dev);
    adjust(dev, -MOVE_X_DECODE(binding->param1), -MOVE_Y_DECODE(binding->param1));
    return 0;
}

static int mouse_curve_init(const struct device *dev) {
    struct mouse_curve_data *data = dev->data;
    data->dev = dev;
    k_work_init_delayable(&data->tick_work, tick_work_cb);
    return 0;
}

static const struct behavior_driver_api mouse_curve_driver = {
    .binding_pressed = on_pressed,
    .binding_released = on_released,
};

#define MOUSE_CURVE_INST(n)                                                                         \
    static struct mouse_curve_data mouse_curve_data_##n = {};                                      \
    static const struct mouse_curve_config mouse_curve_config_##n = {                               \
        .x_code = DT_INST_PROP(n, x_input_code),                                                    \
        .y_code = DT_INST_PROP(n, y_input_code),                                                    \
        .trigger_period_ms = DT_INST_PROP(n, trigger_period_ms),                                    \
        .tap_ramp_ms = DT_INST_PROP(n, tap_ramp_ms),                                                \
        .tap_speed = DT_INST_PROP(n, tap_speed),                                                    \
        .cruise_at_ms = DT_INST_PROP(n, cruise_at_ms),                                              \
        .cruise_percent = DT_INST_PROP(n, cruise_percent),                                         \
        .max_at_ms = DT_INST_PROP(n, max_at_ms),                                                    \
    };                                                                                             \
    BEHAVIOR_DT_INST_DEFINE(n, mouse_curve_init, NULL, &mouse_curve_data_##n,                       \
                            &mouse_curve_config_##n, POST_KERNEL,                                  \
                            CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &mouse_curve_driver);

DT_INST_FOREACH_STATUS_OKAY(MOUSE_CURVE_INST)
