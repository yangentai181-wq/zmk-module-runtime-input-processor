/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT zmk_input_processor_runtime

#include <drivers/input_processor.h>
#include <math.h>
#include <zephyr/device.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/dlist.h>

#if IS_ENABLED(CONFIG_SETTINGS)
#include <zephyr/settings/settings.h>
#endif

#include <zmk/behavior.h>
#include <zmk/event_manager.h>
#include <zmk/events/input_processor_state_changed.h>
#include <zmk/events/keycode_state_changed.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/hid.h>
#include <zmk/keymap.h>
#include <zmk/keys.h>
#include <zmk/pointing/input_processor_runtime.h>

#if DT_HAS_COMPAT_STATUS_OKAY(pixart_pmw3610)
#include <zmk/drivers/pmw3610_runtime.h>
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

struct runtime_processor_config {
    const char *name;
    uint8_t type;
    size_t x_codes_len;
    size_t y_codes_len;
    const uint16_t *x_codes;
    const uint16_t *y_codes;
    uint32_t initial_scale_multiplier;
    uint32_t initial_scale_divisor;
    int32_t initial_rotation_degrees;
    // Temp-layer behavior references for efficient comparison
    const struct device *temp_layer_transparent_behavior;
    const struct device *temp_layer_kp_behavior;
    size_t temp_layer_keep_keycodes_len;
    const uint16_t *temp_layer_keep_keycodes;
    // Temp-layer default settings from DT
    bool initial_temp_layer_enabled;
    uint8_t initial_temp_layer_layer;
    uint16_t initial_temp_layer_activation_delay_ms;
    uint16_t initial_temp_layer_deactivation_delay_ms;
    // Active layers bitmask from DT
    uint32_t initial_active_layers;
    // Axis snap default settings from DT
    uint8_t initial_axis_snap_mode;
    uint16_t initial_axis_snap_threshold;
    uint16_t initial_axis_snap_timeout_ms;
    // Code mapping default settings from DT
    bool initial_xy_to_scroll_enabled;
    bool initial_xy_swap_enabled;
    // Axis reverse default settings from DT
    bool initial_x_invert;
    bool initial_y_invert;
    const char *scroll_device_name;
};

struct runtime_processor_data {
    const struct device *dev;
    /* The scroll-capable pointing device named by scroll-device-name, resolved on the first
     * successful lookup and kept.
     *
     * device_get_binding() walks the whole device list comparing strings, and the temp-layer
     * guard added below asks for this from the activation work item - which is rescheduled on
     * every pointer event while the layer is down (see the temp-layer block in the event
     * handler), so a layer the guard keeps refusing would otherwise pay for a full walk at
     * report rate.
     *
     * Only a success is cached. The lookup returns NULL for a device that is not ready yet, and
     * this module deliberately declares no devicetree dependency on the trackball (see
     * scroll-device-name in the binding), so an early NULL has to stay retryable rather than
     * being frozen in. */
    const struct device *scroll_device;
#if IS_ENABLED(CONFIG_SETTINGS)
    struct k_work_delayable save_work;
#endif
    // Current active values (may be temporary from behavior)
    uint32_t scale_multiplier;
    uint32_t scale_divisor;
    int32_t rotation_degrees;

    // Persistent values (saved to settings, not affected by behavior)
    uint32_t persistent_scale_multiplier;
    uint32_t persistent_scale_divisor;
    int32_t persistent_rotation_degrees;

    // Precomputed rotation values
    int32_t cos_val; // cos * 1000
    int32_t sin_val; // sin * 1000

    // Last seen X/Y values for rotation
    int16_t last_x;
    int16_t last_y;
    bool has_x;
    bool has_y;

    // Temp-layer layer settings
    bool temp_layer_enabled;
    uint8_t temp_layer_layer;
    uint16_t temp_layer_activation_delay_ms;
    uint16_t temp_layer_deactivation_delay_ms;

    // Persistent temp-layer settings
    bool persistent_temp_layer_enabled;
    uint8_t persistent_temp_layer_layer;
    uint16_t persistent_temp_layer_activation_delay_ms;
    uint16_t persistent_temp_layer_deactivation_delay_ms;

    // Active layers bitmask (0 = all layers)
    uint32_t active_layers;
    uint32_t persistent_active_layers;

    // Axis snap settings
    uint8_t axis_snap_mode;
    uint16_t axis_snap_threshold;
    uint16_t axis_snap_timeout_ms;

    // Persistent axis snap settings
    uint8_t persistent_axis_snap_mode;
    uint16_t persistent_axis_snap_threshold;
    uint16_t persistent_axis_snap_timeout_ms;

    // Axis snap runtime state
    int16_t axis_snap_cross_axis_accum;     // Accumulated movement on cross axis
    int64_t axis_snap_last_decay_timestamp; // Last time accumulator was decayed

    // Code mapping settings
    bool xy_to_scroll_enabled;
    bool xy_swap_enabled;

    // Persistent code mapping settings
    bool persistent_xy_to_scroll_enabled;
    bool persistent_xy_swap_enabled;

    // Axis reverse settings
    bool x_invert;
    bool y_invert;

    // Persistent axis reverse settings
    bool persistent_x_invert;
    bool persistent_y_invert;

    // Temp-layer runtime state
    struct k_work_delayable temp_layer_activation_work;
    struct k_work_delayable temp_layer_deactivation_work;
    bool temp_layer_layer_active;
    /* The layer this processor actually turned on.
     *
     * The RPC setters below overwrite temp_layer_layer, and every release path used to
     * read that same field, so a release issued after a reconfiguration targeted the NEW
     * number and left the old layer up with nobody to take it down. It failed silently:
     * zmk_keymap_layer_deactivate() returns 0 for a layer that is already off (keymap.c
     * set_layer_state() only reports when a bit actually changes), so the module recorded
     * the release as successful while the stranded layer stayed in the keymap forever.
     *
     * Reproduced 2026-08-16 following a customer report: enable the temp layer, move the
     * pointer (layer 3 goes up), change the layer number from the app - and layer 3 is
     * stuck. Keys still reach the central (the transport counters stay at zero) but they
     * resolve on the stranded layer, and with scroll-layers=<3> the pointer turns into a
     * scroll wheel at the same time. Recording what we turned on removes the whole class:
     * the setters can write whatever they like, releases still target the live layer. */
    uint8_t temp_layer_active_layer;
    bool temp_layer_keep_active; // Set by behavior to prevent deactivation
    int64_t last_input_timestamp;
    int64_t last_keypress_timestamp;
};

static void update_rotation_values(struct runtime_processor_data *data) {
    if (data->rotation_degrees == 0) {
        data->cos_val = 1000;
        data->sin_val = 0;
        return;
    }

    // Convert degrees to radians and compute sin/cos
    double angle_rad = (double)data->rotation_degrees * 3.14159265359 / 180.0;
    data->cos_val = (int32_t)(cos(angle_rad) * 1000.0);
    data->sin_val = (int32_t)(sin(angle_rad) * 1000.0);

    LOG_DBG("Rotation %d degrees: cos=%d, sin=%d", data->rotation_degrees, data->cos_val,
            data->sin_val);
}

/* True when raising this layer would turn the pointer into a scroll wheel.
 *
 * The driver switches the pointer to scrolling whenever the topmost active layer is in its
 * scroll mask (pmw3610.c), and the temp layer exists to be raised by pointer movement - so
 * aiming both at the same layer means the first movement scrolls and the cursor can never
 * move again. No setting of the two does anything useful.
 *
 * The RPC entry in custom_handler.c already refuses the combination. This check is the one
 * that reaches the two cases the entry cannot: a value already written to NVS before that
 * refusal existed, and any future write path that forgets to ask. Refusing here costs the
 * auto-mouse layer - it simply does not come up - and keeps the cursor. That is the right way
 * round: a feature that does nothing can be fixed from the app, whereas a pointer that only
 * scrolls is the fault the customer reported, and the keys land on the wrong layer with it.
 *
 * Asked at the moment of use rather than at boot on purpose. scroll-device-name is resolved by
 * name precisely so this module inherits no init-priority constraint from the trackball, which
 * also means the trackball may not exist yet when we initialise and its saved mask is restored
 * later still. By the time a pointer event has raised this work item, both are up. */
static bool temp_layer_would_scroll(struct runtime_processor_data *data, uint8_t layer) {
#if DT_HAS_COMPAT_STATUS_OKAY(pixart_pmw3610)
    /* Bounded before shifting, and 32 is also the driver's own limit on the mask. */
    if (layer >= 32) {
        return false;
    }

    const struct device *scroll_device = zmk_input_processor_runtime_get_scroll_device(data->dev);
    if (!scroll_device) {
        return false;
    }

    uint32_t scroll_layers = 0;
    if (pmw3610_get_scroll_layers(scroll_device, &scroll_layers) != 0) {
        return false;
    }

    return (scroll_layers & (1U << layer)) != 0;
#else
    ARG_UNUSED(data);
    ARG_UNUSED(layer);
    return false;
#endif
}

// Temp-layer layer work handlers
static void temp_layer_activation_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct runtime_processor_data *data =
        CONTAINER_OF(dwork, struct runtime_processor_data, temp_layer_activation_work);

    if (!data->temp_layer_enabled || data->temp_layer_layer_active) {
        return;
    }

    // Activate the temp-layer layer. Read the configured number once and use that
    // snapshot everywhere below, so what we record can never disagree with what we
    // actually handed to the keymap.
    uint8_t layer = data->temp_layer_layer;

    if (temp_layer_would_scroll(data, layer)) {
        /* Silent to the user by design: there is no way to report this from here, and the
         * visible result - the auto-mouse layer not coming up - is the safe half of the two
         * outcomes. The app is what tells them why; the firmware only refuses. */
        LOG_WRN("Not raising temp-layer layer %d: it is a scroll layer, so raising it would turn "
                "the pointer into a scroll wheel and the cursor could never move",
                layer);
        return;
    }

    int ret = zmk_keymap_layer_activate(layer);
    if (ret == 0) {
        data->temp_layer_active_layer = layer;
        data->temp_layer_layer_active = true;
        LOG_INF("Temp-layer layer %d activated", layer);
    } else {
        LOG_ERR("Failed to activate temp-layer layer %d: %d", layer, ret);
    }
}

static void temp_layer_deactivation_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct runtime_processor_data *data =
        CONTAINER_OF(dwork, struct runtime_processor_data, temp_layer_deactivation_work);

    if (!data->temp_layer_layer_active || data->temp_layer_keep_active) {
        return;
    }

    // Release the layer that is actually up, not whatever the setters have written into
    // temp_layer_layer since it went up.
    uint8_t layer = data->temp_layer_active_layer;
    int ret = zmk_keymap_layer_deactivate(layer);
    if (ret == 0) {
        data->temp_layer_layer_active = false;
        LOG_INF("Temp-layer layer %d deactivated", layer);
    } else {
        LOG_ERR("Failed to deactivate temp-layer layer %d: %d", layer, ret);
    }
}

/* Take down whatever layer is currently up, before the configuration changes under it.
 *
 * The RPC setters call this. Leaving it to the ordinary release paths does not work:
 * movement-driven release and key-press release are both gated on temp_layer_enabled, so
 * switching the feature off while the layer was up used to remove the last thing that
 * could ever take it down - the user could type forever and never escape.
 *
 * temp_layer_keep_active is deliberately ignored. It exists so a behavior can hold the
 * layer across keystrokes; it is not a licence to survive the user reconfiguring the
 * feature out from under it.
 *
 * k_work_cancel_delayable() does not wait for a handler that is already running, so an
 * activation in flight can still set the layer up again just after this returns. That is
 * survivable and no longer a leak: the handler records what it turned on, so the next
 * ordinary release takes down the right layer. */
static void temp_layer_release_now(struct runtime_processor_data *data) {
    k_work_cancel_delayable(&data->temp_layer_activation_work);
    k_work_cancel_delayable(&data->temp_layer_deactivation_work);

    if (!data->temp_layer_layer_active) {
        return;
    }

    int ret = zmk_keymap_layer_deactivate(data->temp_layer_active_layer);
    if (ret == 0) {
        data->temp_layer_layer_active = false;
        LOG_INF("Temp-layer layer %d released before reconfiguration",
                data->temp_layer_active_layer);
    } else {
        LOG_ERR("Failed to release temp-layer layer %d before reconfiguration: %d",
                data->temp_layer_active_layer, ret);
    }
}

static int code_idx(uint16_t code, const uint16_t *list, size_t len) {
    for (int i = 0; i < len; i++) {
        if (list[i] == code) {
            return i;
        }
    }
    return -ENODEV;
}

static bool is_processor_active_for_current_layers(uint32_t active_layers_mask) {
    // If mask is 0, processor is active for all layers
    if (active_layers_mask == 0) {
        return true;
    }

    // Check only the layers that are set in the bitmask
    // This is more efficient than checking all layers
    uint32_t remaining_mask = active_layers_mask;
    int layer_idx = 0;

    while (remaining_mask != 0 && layer_idx < ZMK_KEYMAP_LAYERS_LEN) {
        // Check if this bit is set
        if (remaining_mask & 1) {
            zmk_keymap_layer_id_t layer_id = zmk_keymap_layer_index_to_id(layer_idx);

            if (layer_id != ZMK_KEYMAP_LAYER_ID_INVAL && zmk_keymap_layer_active(layer_id)) {
                return true;
            }
        }

        remaining_mask >>= 1;
        layer_idx++;
    }

    return false;
}

static int scale_val(struct input_event *event, uint32_t mul, uint32_t div,
                     struct zmk_input_processor_state *state) {
    if (mul == 0 || div == 0) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int16_t value_mul = event->value * (int16_t)mul;

    if (state && state->remainder) {
        value_mul += *state->remainder;
    }

    int16_t scaled = value_mul / (int16_t)div;

    if (state && state->remainder) {
        *state->remainder = value_mul - (scaled * (int16_t)div);
    }

    LOG_DBG("scaled %d with %d/%d to %d", event->value, mul, div, scaled);

    event->value = scaled;
    return 0;
}

static int runtime_processor_handle_event(const struct device *dev, struct input_event *event,
                                          uint32_t param1, uint32_t param2,
                                          struct zmk_input_processor_state *state) {
    const struct runtime_processor_config *cfg = dev->config;
    struct runtime_processor_data *data = dev->data;

    if (event->type != cfg->type) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int x_idx = code_idx(event->code, cfg->x_codes, cfg->x_codes_len);
    int y_idx = code_idx(event->code, cfg->y_codes, cfg->y_codes_len);

    if (x_idx < 0 && y_idx < 0) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    // Check if processor should be active for current layers
    if (!is_processor_active_for_current_layers(data->active_layers)) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    bool is_x = (x_idx >= 0);
    int16_t value = event->value;

    // Apply code mapping (XY swap and XY-to-scroll)
    // These mappings are mutually exclusive - XY-to-scroll takes precedence
    if (data->xy_to_scroll_enabled) {
        // Map X/Y to horizontal/vertical scroll
        // X (0x00) -> HWHEEL (0x06), Y (0x01) -> WHEEL (0x08)
        if (is_x) {
            event->code = INPUT_REL_HWHEEL;
            LOG_DBG("XY-to-scroll: mapped X to HWHEEL");
        } else {
            event->code = INPUT_REL_WHEEL;
            LOG_DBG("XY-to-scroll: mapped Y to WHEEL");
        }
    } else if (data->xy_swap_enabled) {
        // Swap X and Y axes
        // X (0x00) -> Y (0x01), Y (0x01) -> X (0x00)
        if (is_x) {
            event->code = INPUT_REL_Y;
            LOG_DBG("XY-swap: swapped X to Y");
        } else {
            event->code = INPUT_REL_X;
            LOG_DBG("XY-swap: swapped Y to X");
        }
    }

    // Handle temp-layer layer activation
    if (data->temp_layer_enabled && event->value != 0) {
        int64_t now = k_uptime_get();
        data->last_input_timestamp = now;

        // Check if we should activate the layer
        if (!data->temp_layer_layer_active) {
            // Only activate if no key press within activation delay window
            if (data->last_keypress_timestamp == 0 ||
                (now - data->last_keypress_timestamp) >= data->temp_layer_activation_delay_ms) {
                // Schedule activation
                k_work_reschedule(&data->temp_layer_activation_work, K_NO_WAIT);
            }
        }
    }

    // Apply rotation
    if (data->rotation_degrees != 0) {
        if (is_x) {
            data->last_x = value;
            data->has_x = true;

            // If we have both X and Y, apply rotation
            if (data->has_y) {
                // X' = X * cos - Y * sin
                // Using 1000 as scaling factor for fixed-point arithmetic
                // (precision: 0.001)
                int32_t rotated_x =
                    (data->last_x * data->cos_val - data->last_y * data->sin_val) / 1000;
                event->value = (int16_t)rotated_x;
                data->has_y = false;
            } else {
                event->value = 0;
            }
        } else {
            data->last_y = value;
            data->has_y = true;

            // If we have both X and Y, apply rotation
            if (data->has_x) {
                // Y' = X * sin + Y * cos
                int32_t rotated_y =
                    (data->last_x * data->sin_val + data->last_y * data->cos_val) / 1000;
                event->value = (int16_t)rotated_y;
                data->has_x = false;
            } else {
                event->value = 0;
            }
        }
    }

    // Apply axis inversion after rotation
    if ((is_x && data->x_invert) || (!is_x && data->y_invert)) {
        event->value = -event->value;
    }
    value = event->value;

    // Apply axis snapping if configured
    if (data->axis_snap_mode != ZMK_INPUT_PROCESSOR_AXIS_SNAP_MODE_NONE && event->value != 0) {
        int64_t now = k_uptime_get();
        bool is_snapped_axis =
            (data->axis_snap_mode == ZMK_INPUT_PROCESSOR_AXIS_SNAP_MODE_X && is_x) ||
            (data->axis_snap_mode == ZMK_INPUT_PROCESSOR_AXIS_SNAP_MODE_Y && !is_x);
        bool is_cross_axis = !is_snapped_axis;

        // Decay accumulator over time
        if (data->axis_snap_timeout_ms > 0 && data->axis_snap_last_decay_timestamp > 0) {
            int64_t elapsed = now - data->axis_snap_last_decay_timestamp;
            if (elapsed > 0) {
                // Decay rate: threshold per timeout period
                // Decay every 50ms
                int64_t decay_periods = elapsed / 50;
                if (decay_periods > 0) {
                    int16_t decay_per_50ms =
                        data->axis_snap_threshold / (data->axis_snap_timeout_ms / 50);
                    if (decay_per_50ms < 1) {
                        decay_per_50ms = 1; // Minimum decay of 1
                    }

                    int16_t total_decay = decay_per_50ms * decay_periods;

                    // Decay towards zero
                    if (data->axis_snap_cross_axis_accum > 0) {
                        data->axis_snap_cross_axis_accum -= total_decay;
                        if (data->axis_snap_cross_axis_accum < 0) {
                            data->axis_snap_cross_axis_accum = 0;
                        }
                    } else if (data->axis_snap_cross_axis_accum < 0) {
                        data->axis_snap_cross_axis_accum += total_decay;
                        if (data->axis_snap_cross_axis_accum > 0) {
                            data->axis_snap_cross_axis_accum = 0;
                        }
                    }

                    data->axis_snap_last_decay_timestamp = now;
                    LOG_DBG("Axis snap: decayed accum to %d (decay=%d)",
                            data->axis_snap_cross_axis_accum, total_decay);
                }
            }
        }

        bool should_unlock = false;

        if (is_cross_axis) {
            int16_t current_abs_accum = data->axis_snap_cross_axis_accum < 0
                                            ? -data->axis_snap_cross_axis_accum
                                            : data->axis_snap_cross_axis_accum;
            bool is_unsnapped = current_abs_accum >= data->axis_snap_threshold;

            if (is_unsnapped) {
                // Just increase accumulator when already unsnapped
                data->axis_snap_cross_axis_accum = current_abs_accum + (value > 0 ? value : -value);
            } else {
                // Accumulate normally when snapped (no abs)
                data->axis_snap_cross_axis_accum += value;
            }
            // Reset decay timer on movement
            data->axis_snap_last_decay_timestamp = now;

            // Check if threshold exceeded (check absolute value)
            int16_t abs_accum = data->axis_snap_cross_axis_accum < 0
                                    ? -data->axis_snap_cross_axis_accum
                                    : data->axis_snap_cross_axis_accum;

            if (abs_accum >= data->axis_snap_threshold) {
                LOG_DBG("Axis snap: unlocked (threshold=%d exceeded with accum=%d)",
                        data->axis_snap_threshold, data->axis_snap_cross_axis_accum);
                // cap the accumulator to twice the threshold so that it decays
                // under threshold within timeout
                if (abs_accum > data->axis_snap_threshold * 2) {
                    data->axis_snap_cross_axis_accum =
                        (data->axis_snap_cross_axis_accum > 0 ? data->axis_snap_threshold
                                                              : -data->axis_snap_threshold) *
                        2;
                }
            } else {
                // Suppress cross-axis movement while locked
                event->value = 0;
                LOG_DBG("Axis snap: suppressing cross-axis movement (accum=%d, "
                        "threshold=%d)",
                        data->axis_snap_cross_axis_accum, data->axis_snap_threshold);
            }
        }

        // Update value after snap processing
        value = event->value;
    }

    // Apply scaling
    if (data->scale_multiplier > 0 && data->scale_divisor > 0) {
        scale_val(event, data->scale_multiplier, data->scale_divisor, state);
        value = event->value;
    }

    // Schedule deactivation after input stops
    if (data->temp_layer_enabled && data->temp_layer_layer_active &&
        !data->temp_layer_keep_active) {
        k_work_reschedule(&data->temp_layer_deactivation_work,
                          K_MSEC(data->temp_layer_deactivation_delay_ms));
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static struct zmk_input_processor_driver_api runtime_processor_driver_api = {
    .handle_event = runtime_processor_handle_event,
};

#if IS_ENABLED(CONFIG_SETTINGS)
struct processor_settings {
    uint32_t scale_multiplier;
    uint32_t scale_divisor;
    int32_t rotation_degrees;
    bool temp_layer_enabled;
    uint8_t temp_layer_layer;
    uint16_t temp_layer_activation_delay_ms;
    uint16_t temp_layer_deactivation_delay_ms;
    uint32_t active_layers;
    uint8_t axis_snap_mode;
    uint16_t axis_snap_threshold;
    uint16_t axis_snap_timeout_ms;
    bool xy_to_scroll_enabled;
    bool xy_swap_enabled;
    bool x_invert;
    bool y_invert;
};

/* Frozen on purpose. load_processor_settings_cb() below accepts a stored blob only when
 * its length equals sizeof(struct processor_settings), and silently ignores it otherwise.
 * There is no version field to fall back on, so adding, removing or reordering a member
 * here does not migrate anybody - it discards every existing customer's saved trackball
 * settings without a word, on the next boot after the update. If this assert fires, that
 * is the decision being asked for: add a versioned load path first, or do not change the
 * struct. The number is whatever the current layout produces; the compiler prints the
 * real one when it disagrees. */
BUILD_ASSERT(sizeof(struct processor_settings) == 36,
             "processor_settings layout changed: existing saved settings would be dropped "
             "silently on upgrade (see load_processor_settings_cb length check)");

static void save_processor_settings_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct runtime_processor_data *data =
        CONTAINER_OF(dwork, struct runtime_processor_data, save_work);
    const struct device *dev = data->dev;
    const struct runtime_processor_config *cfg = dev->config;

    struct processor_settings settings = {
        .scale_multiplier = data->persistent_scale_multiplier,
        .scale_divisor = data->persistent_scale_divisor,
        .rotation_degrees = data->persistent_rotation_degrees,
        .temp_layer_enabled = data->persistent_temp_layer_enabled,
        .temp_layer_layer = data->persistent_temp_layer_layer,
        .temp_layer_activation_delay_ms = data->persistent_temp_layer_activation_delay_ms,
        .temp_layer_deactivation_delay_ms = data->persistent_temp_layer_deactivation_delay_ms,
        .active_layers = data->persistent_active_layers,
        .axis_snap_mode = data->persistent_axis_snap_mode,
        .axis_snap_threshold = data->persistent_axis_snap_threshold,
        .axis_snap_timeout_ms = data->persistent_axis_snap_timeout_ms,
        .xy_to_scroll_enabled = data->persistent_xy_to_scroll_enabled,
        .xy_swap_enabled = data->persistent_xy_swap_enabled,
        .x_invert = data->persistent_x_invert,
        .y_invert = data->persistent_y_invert,
    };

    char path[64];
    snprintf(path, sizeof(path), "input_proc/%s", cfg->name);

    int ret = settings_save_one(path, &settings, sizeof(settings));
    if (ret < 0) {
        LOG_ERR("Failed to save settings for %s: %d", cfg->name, ret);
    } else {
        LOG_INF("Saved settings for %s", cfg->name);
    }
}

static int schedule_save_processor_settings(const struct device *dev) {
    struct runtime_processor_data *data = dev->data;
    return k_work_reschedule(&data->save_work, K_MSEC(CONFIG_ZMK_SETTINGS_SAVE_DEBOUNCE));
}

static int load_processor_settings_cb(const char *name, size_t len, settings_read_cb read_cb,
                                      void *cb_arg, void *param) {
    const struct device *dev = (const struct device *)param;
    struct runtime_processor_data *data = dev->data;
    const struct runtime_processor_config *cfg = dev->config;

    if (len == sizeof(struct processor_settings)) {
        struct processor_settings settings;
        int rc = read_cb(cb_arg, &settings, sizeof(settings));
        if (rc >= 0) {
            data->persistent_scale_multiplier = settings.scale_multiplier;
            data->persistent_scale_divisor = settings.scale_divisor;
            data->persistent_rotation_degrees = settings.rotation_degrees;
            data->persistent_temp_layer_enabled = settings.temp_layer_enabled;
            data->persistent_temp_layer_layer = settings.temp_layer_layer;
            data->persistent_temp_layer_activation_delay_ms =
                settings.temp_layer_activation_delay_ms;
            data->persistent_temp_layer_deactivation_delay_ms =
                settings.temp_layer_deactivation_delay_ms;
            data->persistent_active_layers = settings.active_layers;
            data->persistent_axis_snap_mode = settings.axis_snap_mode;
            data->persistent_axis_snap_threshold = settings.axis_snap_threshold;
            data->persistent_axis_snap_timeout_ms = settings.axis_snap_timeout_ms;
            data->persistent_xy_to_scroll_enabled = settings.xy_to_scroll_enabled;
            data->persistent_xy_swap_enabled = settings.xy_swap_enabled;
            data->persistent_x_invert = settings.x_invert;
            data->persistent_y_invert = settings.y_invert;

            // Apply to current values
            data->scale_multiplier = settings.scale_multiplier;
            data->scale_divisor = settings.scale_divisor;
            data->rotation_degrees = settings.rotation_degrees;
            data->temp_layer_enabled = settings.temp_layer_enabled;
            data->temp_layer_layer = settings.temp_layer_layer;
            data->temp_layer_activation_delay_ms = settings.temp_layer_activation_delay_ms;
            data->temp_layer_deactivation_delay_ms = settings.temp_layer_deactivation_delay_ms;
            data->active_layers = settings.active_layers;
            data->axis_snap_mode = settings.axis_snap_mode;
            data->axis_snap_threshold = settings.axis_snap_threshold;
            data->axis_snap_timeout_ms = settings.axis_snap_timeout_ms;
            data->xy_to_scroll_enabled = settings.xy_to_scroll_enabled;
            data->xy_swap_enabled = settings.xy_swap_enabled;
            data->x_invert = settings.x_invert;
            data->y_invert = settings.y_invert;
            update_rotation_values(data);

            LOG_INF("Loaded settings for %s: scale=%d/%d, rotation=%d, "
                    "temp_layer=%d, active_layers=0x%08x, axis_snap=%d",
                    cfg->name, settings.scale_multiplier, settings.scale_divisor,
                    settings.rotation_degrees, settings.temp_layer_enabled, settings.active_layers,
                    settings.axis_snap_mode);
            return 0;
        }
    }
    return -EINVAL;
}

static int runtime_processor_settings_load_cb(const char *name, size_t len,
                                              settings_read_cb read_cb, void *cb_arg);

SETTINGS_STATIC_HANDLER_DEFINE(input_proc, "input_proc", NULL, runtime_processor_settings_load_cb,
                               NULL, NULL);
#endif

static int runtime_processor_init(const struct device *dev) {
    const struct runtime_processor_config *cfg = dev->config;
    struct runtime_processor_data *data = dev->data;

    // Initialize with default values
    data->scale_multiplier = cfg->initial_scale_multiplier;
    data->scale_divisor = cfg->initial_scale_divisor;
    data->rotation_degrees = cfg->initial_rotation_degrees;

    // Initialize persistent values same as current
    data->persistent_scale_multiplier = cfg->initial_scale_multiplier;
    data->persistent_scale_divisor = cfg->initial_scale_divisor;
    data->persistent_rotation_degrees = cfg->initial_rotation_degrees;

    // Initialize rotation state
    data->has_x = false;
    data->has_y = false;
    data->last_x = 0;
    data->last_y = 0;

    // Initialize temp-layer settings from DT defaults
    data->temp_layer_enabled = cfg->initial_temp_layer_enabled;
    data->temp_layer_layer = cfg->initial_temp_layer_layer;
    data->temp_layer_activation_delay_ms = cfg->initial_temp_layer_activation_delay_ms;
    data->temp_layer_deactivation_delay_ms = cfg->initial_temp_layer_deactivation_delay_ms;
    data->persistent_temp_layer_enabled = cfg->initial_temp_layer_enabled;
    data->persistent_temp_layer_layer = cfg->initial_temp_layer_layer;
    data->persistent_temp_layer_activation_delay_ms = cfg->initial_temp_layer_activation_delay_ms;
    data->persistent_temp_layer_deactivation_delay_ms =
        cfg->initial_temp_layer_deactivation_delay_ms;

    // Initialize temp-layer runtime state
    data->temp_layer_layer_active = false;
    data->temp_layer_keep_active = false;
    data->last_input_timestamp = 0;
    data->last_keypress_timestamp = 0;

    // Initialize active layers from DT defaults
    data->active_layers = cfg->initial_active_layers;
    data->persistent_active_layers = cfg->initial_active_layers;

    // Initialize axis snap settings from DT defaults
    data->axis_snap_mode = cfg->initial_axis_snap_mode;
    data->axis_snap_threshold = cfg->initial_axis_snap_threshold;
    data->axis_snap_timeout_ms = cfg->initial_axis_snap_timeout_ms;
    data->persistent_axis_snap_mode = cfg->initial_axis_snap_mode;
    data->persistent_axis_snap_threshold = cfg->initial_axis_snap_threshold;
    data->persistent_axis_snap_timeout_ms = cfg->initial_axis_snap_timeout_ms;

    // Initialize axis snap runtime state
    data->axis_snap_cross_axis_accum = 0;
    data->axis_snap_last_decay_timestamp = 0;

    // Initialize code mapping settings from DT defaults
    data->xy_to_scroll_enabled = cfg->initial_xy_to_scroll_enabled;
    data->xy_swap_enabled = cfg->initial_xy_swap_enabled;
    data->persistent_xy_to_scroll_enabled = cfg->initial_xy_to_scroll_enabled;
    data->persistent_xy_swap_enabled = cfg->initial_xy_swap_enabled;
    // Initialize axis invert settings from DT defaults
    data->x_invert = cfg->initial_x_invert;
    data->y_invert = cfg->initial_y_invert;
    data->persistent_x_invert = cfg->initial_x_invert;
    data->persistent_y_invert = cfg->initial_y_invert;

    update_rotation_values(data);

    data->dev = dev;
#if IS_ENABLED(CONFIG_SETTINGS)
    k_work_init_delayable(&data->save_work, save_processor_settings_work_handler);
#endif
    // Initialize temp-layer work queues
    k_work_init_delayable(&data->temp_layer_activation_work, temp_layer_activation_work_handler);
    k_work_init_delayable(&data->temp_layer_deactivation_work,
                          temp_layer_deactivation_work_handler);

    LOG_INF("Runtime processor '%s' initialized", cfg->name);

    return 0;
}

// Helper to raise state changed event
static void raise_state_changed_event(const struct device *dev) {
    const char *name;
    struct zmk_input_processor_runtime_config config;

    int ret = zmk_input_processor_runtime_get_config(dev, &name, &config);
    if (ret < 0) {
        return;
    }

    raise_zmk_input_processor_state_changed(
        (struct zmk_input_processor_state_changed){.name = name, .config = config});
}

// Public API for runtime configuration
int zmk_input_processor_runtime_set_scaling(const struct device *dev, uint32_t multiplier,
                                            uint32_t divisor, bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;

    if (multiplier > 0) {
        data->scale_multiplier = multiplier;
        if (persistent) {
            data->persistent_scale_multiplier = multiplier;
        }
    }
    if (divisor > 0) {
        data->scale_divisor = divisor;
        if (persistent) {
            data->persistent_scale_divisor = divisor;
        }
    }

    LOG_INF("Set scaling to %d/%d%s", data->scale_multiplier, data->scale_divisor,
            persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        // Raise event for persistent changes
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_set_rotation(const struct device *dev, int32_t degrees,
                                             bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;
    data->rotation_degrees = degrees;
    if (persistent) {
        data->persistent_rotation_degrees = degrees;
    }
    update_rotation_values(data);

    LOG_INF("Set rotation to %d degrees%s", degrees, persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        // Raise event for persistent changes
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_reset(const struct device *dev) {
    if (!dev) {
        return -EINVAL;
    }

    const struct runtime_processor_config *cfg = dev->config;
    struct runtime_processor_data *data = dev->data;

    // Reset to initial values
    data->scale_multiplier = cfg->initial_scale_multiplier;
    data->scale_divisor = cfg->initial_scale_divisor;
    data->rotation_degrees = cfg->initial_rotation_degrees;

    data->persistent_scale_multiplier = cfg->initial_scale_multiplier;
    data->persistent_scale_divisor = cfg->initial_scale_divisor;
    data->persistent_rotation_degrees = cfg->initial_rotation_degrees;

    // Reset temp-layer settings to defaults
    data->temp_layer_enabled = cfg->initial_temp_layer_enabled;
    data->temp_layer_layer = cfg->initial_temp_layer_layer;
    data->temp_layer_activation_delay_ms = cfg->initial_temp_layer_activation_delay_ms;
    data->temp_layer_deactivation_delay_ms = cfg->initial_temp_layer_deactivation_delay_ms;
    data->persistent_temp_layer_enabled = cfg->initial_temp_layer_enabled;
    data->persistent_temp_layer_layer = cfg->initial_temp_layer_layer;
    data->persistent_temp_layer_activation_delay_ms = cfg->initial_temp_layer_activation_delay_ms;
    data->persistent_temp_layer_deactivation_delay_ms =
        cfg->initial_temp_layer_deactivation_delay_ms;

    // Reset active layers to defaults
    data->active_layers = cfg->initial_active_layers;
    data->persistent_active_layers = cfg->initial_active_layers;

    // Deactivate temp-layer layer if active.
    //
    // This releases temp_layer_active_layer, not temp_layer_layer. The two differ here:
    // temp_layer_layer was already reset to the configured default about fifteen lines
    // above, so releasing it would have taken down the default rather than whatever is
    // actually up - which is why a stranded layer used to survive the app's own reset
    // button. Cancel a queued activation too, or the reset is undone milliseconds later
    // by work that was already scheduled.
    k_work_cancel_delayable(&data->temp_layer_activation_work);
    k_work_cancel_delayable(&data->temp_layer_deactivation_work);
    if (data->temp_layer_layer_active) {
        zmk_keymap_layer_deactivate(data->temp_layer_active_layer);
        data->temp_layer_layer_active = false;
    }

    // Reset axis invert settings to defaults
    data->x_invert = cfg->initial_x_invert;
    data->y_invert = cfg->initial_y_invert;
    data->persistent_x_invert = cfg->initial_x_invert;
    data->persistent_y_invert = cfg->initial_y_invert;

    update_rotation_values(data);

    LOG_INF("Reset processor '%s' to defaults", cfg->name);

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    ret = schedule_save_processor_settings(dev);
    // Raise event
    raise_state_changed_event(dev);
#endif

    return ret;
}

void zmk_input_processor_runtime_restore_persistent(const struct device *dev) {
    if (!dev) {
        return;
    }

    struct runtime_processor_data *data = dev->data;

    // Restore persistent values (used after temporary behavior changes)
    data->scale_multiplier = data->persistent_scale_multiplier;
    data->scale_divisor = data->persistent_scale_divisor;
    data->rotation_degrees = data->persistent_rotation_degrees;
    update_rotation_values(data);

    // Restore axis snap settings
    data->axis_snap_mode = data->persistent_axis_snap_mode;
    data->axis_snap_threshold = data->persistent_axis_snap_threshold;
    data->axis_snap_timeout_ms = data->persistent_axis_snap_timeout_ms;
    // Reset snap state when restoring
    data->axis_snap_cross_axis_accum = 0;
    data->axis_snap_last_decay_timestamp = 0;

    // Restore axis invert settings
    data->x_invert = data->persistent_x_invert;
    data->y_invert = data->persistent_y_invert;

    LOG_DBG("Restored persistent values");
}

int zmk_input_processor_runtime_get_config(const struct device *dev, const char **name,
                                           struct zmk_input_processor_runtime_config *config) {
    if (!dev) {
        return -EINVAL;
    }

    const struct runtime_processor_config *cfg = dev->config;
    struct runtime_processor_data *data = dev->data;

    if (name) {
        *name = cfg->name;
    }
    if (config) {
        config->scale_multiplier = data->persistent_scale_multiplier;
        config->scale_divisor = data->persistent_scale_divisor;
        config->rotation_degrees = data->persistent_rotation_degrees;
        config->temp_layer_enabled = data->persistent_temp_layer_enabled;
        config->temp_layer_layer = data->persistent_temp_layer_layer;
        config->temp_layer_activation_delay_ms = data->persistent_temp_layer_activation_delay_ms;
        config->temp_layer_deactivation_delay_ms =
            data->persistent_temp_layer_deactivation_delay_ms;
        config->active_layers = data->persistent_active_layers;
        config->axis_snap_mode = data->persistent_axis_snap_mode;
        config->axis_snap_threshold = data->persistent_axis_snap_threshold;
        config->axis_snap_timeout_ms = data->persistent_axis_snap_timeout_ms;
        config->xy_to_scroll_enabled = data->persistent_xy_to_scroll_enabled;
        config->xy_swap_enabled = data->persistent_xy_swap_enabled;
        config->x_invert = data->persistent_x_invert;
        config->y_invert = data->persistent_y_invert;
        config->scroll_layers = 0;
#if DT_HAS_COMPAT_STATUS_OKAY(pixart_pmw3610)
        const struct device *scroll_device = zmk_input_processor_runtime_get_scroll_device(dev);
        if (scroll_device) {
            uint32_t scroll_layers = 0;
            if (pmw3610_get_scroll_layers(scroll_device, &scroll_layers) == 0) {
                config->scroll_layers = scroll_layers;
            }
        }
#endif
    }

    return 0;
}

const struct device *zmk_input_processor_runtime_get_scroll_device(const struct device *dev) {
    if (!dev) {
        return NULL;
    }

    const struct runtime_processor_config *cfg = dev->config;
    struct runtime_processor_data *data = dev->data;

    if (data->scroll_device) {
        return data->scroll_device;
    }

    if (!cfg->scroll_device_name) {
        return NULL;
    }

    const struct device *scroll_device = device_get_binding(cfg->scroll_device_name);
    if (!scroll_device) {
        LOG_ERR("Failed to bind scroll device '%s'", cfg->scroll_device_name);
        return NULL;
    }

    if (!device_is_ready(scroll_device)) {
        LOG_ERR("Scroll device '%s' is not ready", cfg->scroll_device_name);
        return NULL;
    }

    /* Cached only here, on the success path. A failure above stays uncached so the next
     * caller tries again: this is reached before the trackball is up in the general case. */
    data->scroll_device = scroll_device;

    return scroll_device;
}

#define RUNTIME_PROCESSOR_INST(n)                                                                  \
    static const uint16_t runtime_x_codes_##n[] = DT_INST_PROP(n, x_codes);                        \
    static const uint16_t runtime_y_codes_##n[] = DT_INST_PROP(n, y_codes);                        \
    BUILD_ASSERT(ARRAY_SIZE(runtime_x_codes_##n) == ARRAY_SIZE(runtime_y_codes_##n),               \
                 "X and Y codes need to be the same size");                                        \
    COND_CODE_1(DT_INST_NODE_HAS_PROP(n, temp_layer_keep_keycodes),                                \
                (static const uint16_t runtime_temp_layer_keep_keycodes_##n[] =                    \
                     DT_INST_PROP(n, temp_layer_keep_keycodes);),                                  \
                ())                                                                                \
    BUILD_ASSERT(sizeof(DT_INST_PROP(n, processor_label)) <=                                       \
                     CONFIG_ZMK_RUNTIME_INPUT_PROCESSOR_NAME_MAX_LEN,                              \
                 "processor_label " DT_INST_PROP(                                                  \
                     n, processor_label) " property +1 exceeds maximum "                           \
                                         "length " STRINGIFY(                                      \
                                             CONFIG_ZMK_RUNTIME_INPUT_PROCESSOR_NAME_MAX_LEN));    \
    static const struct runtime_processor_config runtime_config_##n = {                            \
        .name = DT_INST_PROP(n, processor_label),                                                  \
        .type = DT_INST_PROP_OR(n, type, INPUT_EV_REL),                                            \
        .x_codes_len = DT_INST_PROP_LEN(n, x_codes),                                               \
        .y_codes_len = DT_INST_PROP_LEN(n, y_codes),                                               \
        .x_codes = runtime_x_codes_##n,                                                            \
        .y_codes = runtime_y_codes_##n,                                                            \
        .initial_scale_multiplier = DT_INST_PROP_OR(n, scale_multiplier, 1),                       \
        .initial_scale_divisor = DT_INST_PROP_OR(n, scale_divisor, 1),                             \
        .initial_rotation_degrees = DT_INST_PROP_OR(n, rotation_degrees, 0),                       \
        .temp_layer_transparent_behavior = COND_CODE_1(                                            \
            DT_INST_NODE_HAS_PROP(n, temp_layer_transparent_behavior),                             \
            (DEVICE_DT_GET(DT_INST_PHANDLE(n, temp_layer_transparent_behavior))), (NULL)),         \
        .temp_layer_kp_behavior =                                                                  \
            COND_CODE_1(DT_INST_NODE_HAS_PROP(n, temp_layer_kp_behavior),                          \
                        (DEVICE_DT_GET(DT_INST_PHANDLE(n, temp_layer_kp_behavior))), (NULL)),      \
        .temp_layer_keep_keycodes_len =                                                            \
            COND_CODE_1(DT_INST_NODE_HAS_PROP(n, temp_layer_keep_keycodes),                        \
                        (DT_INST_PROP_LEN(n, temp_layer_keep_keycodes)), (0)),                     \
        .temp_layer_keep_keycodes =                                                                \
            COND_CODE_1(DT_INST_NODE_HAS_PROP(n, temp_layer_keep_keycodes),                        \
                        (runtime_temp_layer_keep_keycodes_##n), (NULL)),                           \
        .initial_temp_layer_enabled = DT_INST_PROP(n, temp_layer_enabled),                         \
        .initial_temp_layer_layer = DT_INST_PROP_OR(n, temp_layer, 0),                             \
        .initial_temp_layer_activation_delay_ms =                                                  \
            DT_INST_PROP_OR(n, temp_layer_activation_delay_ms, 100),                               \
        .initial_temp_layer_deactivation_delay_ms =                                                \
            DT_INST_PROP_OR(n, temp_layer_deactivation_delay_ms, 500),                             \
        .initial_active_layers = DT_INST_PROP_OR(n, active_layers, 0),                             \
        .initial_axis_snap_mode = DT_INST_PROP_OR(n, axis_snap_mode, 0),                           \
        .initial_axis_snap_threshold = DT_INST_PROP_OR(n, axis_snap_threshold, 100),               \
        .initial_axis_snap_timeout_ms = DT_INST_PROP_OR(n, axis_snap_timeout_ms, 1000),            \
        .initial_xy_to_scroll_enabled = DT_INST_PROP(n, xy_to_scroll_enabled),                     \
        .initial_xy_swap_enabled = DT_INST_PROP(n, xy_swap_enabled),                               \
        .initial_x_invert = DT_INST_PROP(n, x_invert),                                             \
        .initial_y_invert = DT_INST_PROP(n, y_invert),                                             \
        .scroll_device_name = DT_INST_PROP_OR(n, scroll_device_name, NULL),                        \
    };                                                                                             \
    static struct runtime_processor_data runtime_data_##n;                                         \
    DEVICE_DT_INST_DEFINE(n, &runtime_processor_init, NULL, &runtime_data_##n,                     \
                          &runtime_config_##n, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,   \
                          &runtime_processor_driver_api);

DT_INST_FOREACH_STATUS_OKAY(RUNTIME_PROCESSOR_INST)

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)
#define DEVICE_ADDR(idx) DEVICE_DT_GET(DT_DRV_INST(idx)),

static struct device *runtime_processors[] = {DT_INST_FOREACH_STATUS_OKAY(DEVICE_ADDR)};

static const size_t runtime_processors_count = sizeof(runtime_processors) / sizeof(struct device *);

#else

static struct device *runtime_processors[] = {};
static const size_t runtime_processors_count = 0;

#endif

int zmk_input_processor_runtime_foreach(int (*callback)(const struct device *dev, void *user_data),
                                        void *user_data) {
    for (size_t i = 0; i < runtime_processors_count; i++) {
        int ret = callback(runtime_processors[i], user_data);
        if (ret != 0) {
            return ret;
        }
    }
    return 0;
}

const struct device *zmk_input_processor_runtime_find_by_name(const char *name) {
    for (size_t i = 0; i < runtime_processors_count; i++) {
        const struct device *dev = runtime_processors[i];
        const struct runtime_processor_config *cfg = dev->config;
        if (strcmp(cfg->name, name) == 0) {
            return dev;
        }
    }

    return NULL;
}

const struct device *zmk_input_processor_runtime_find_by_id(uint8_t id) {
    if (id < runtime_processors_count) {
        return runtime_processors[id];
    }
    return NULL;
}

int zmk_input_processor_runtime_get_id(const struct device *dev) {
    for (size_t i = 0; i < runtime_processors_count; i++) {
        if (runtime_processors[i] == dev) {
            return i;
        }
    }
    return -1;
}

#if IS_ENABLED(CONFIG_SETTINGS)

static int runtime_processor_settings_load_cb(const char *name, size_t len,
                                              settings_read_cb read_cb, void *cb_arg) {
    for (size_t i = 0; i < runtime_processors_count; i++) {
        const struct device *dev = runtime_processors[i];
        const struct runtime_processor_config *cfg = dev->config;
        if (strcmp(name, cfg->name) == 0) {
            return load_processor_settings_cb(name, len, read_cb, cb_arg, (void *)dev);
        }
    }
    return -ENOENT;
}

#endif

// Event listener for keycode changes (for timestamp tracking)
static int keycode_state_changed_listener(const zmk_event_t *eh) {
    struct zmk_keycode_state_changed *ev = as_zmk_keycode_state_changed(eh);
    if (ev == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    // Only handle key presses
    if (!ev->state) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    // Update last keypress timestamp for all processors
    int64_t now = k_uptime_get();
    for (size_t i = 0; i < runtime_processors_count; i++) {
        const struct device *dev = runtime_processors[i];
        struct runtime_processor_data *data = dev->data;
        data->last_keypress_timestamp = now;
    }

    return ZMK_EV_EVENT_BUBBLE;
}

// Event listener for position changes (for temp-layer deactivation logic)
static int position_state_changed_listener(const zmk_event_t *eh) {
    const struct zmk_position_state_changed *ev = as_zmk_position_state_changed(eh);
    if (ev == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    // Only handle key presses
    if (!ev->state) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    // Check temp-layer deactivation for all processors
    for (size_t i = 0; i < runtime_processors_count; i++) {
        const struct device *dev = runtime_processors[i];
        const struct runtime_processor_config *cfg = dev->config;
        struct runtime_processor_data *data = dev->data;

        // Check if temp-layer layer should be deactivated
        if (!data->temp_layer_enabled || !data->temp_layer_layer_active ||
            data->temp_layer_keep_active) {
            continue;
        }

        // Check if the temp-layer layer has a non-transparent binding for this
        // position
        zmk_keymap_layer_id_t temp_layer_layer_id = data->temp_layer_layer;
        const struct zmk_behavior_binding *temp_layer_binding =
            zmk_keymap_get_layer_binding_at_idx(temp_layer_layer_id, ev->position);

        // If temp-layer layer has non-transparent binding, don't deactivate
        // Use device pointer comparison if transparent behavior is configured
        bool is_transparent = false;
        if (temp_layer_binding) {
            if (cfg->temp_layer_transparent_behavior) {
                // Efficient device pointer comparison
                const struct device *binding_dev =
                    zmk_behavior_get_binding(temp_layer_binding->behavior_dev);
                is_transparent = (binding_dev == cfg->temp_layer_transparent_behavior);
            } else {
                // Fallback to string comparison if not configured
                is_transparent = (strcmp(temp_layer_binding->behavior_dev, "trans") == 0 ||
                                  strcmp(temp_layer_binding->behavior_dev, "TRANS") == 0);
            }

            if (!is_transparent) {
                LOG_DBG("Temp-layer layer has non-transparent binding at position "
                        "%d, not deactivating",
                        ev->position);
                continue;
            }
        }

        // Temp-layer binding is transparent, check the resolved binding
        // Find the highest active layer's non-transparent binding
        const struct zmk_behavior_binding *resolved_binding = NULL;

        for (int layer_idx = ZMK_KEYMAP_LAYERS_LEN - 1; layer_idx >= 0; layer_idx--) {
            zmk_keymap_layer_id_t layer_id = zmk_keymap_layer_index_to_id(layer_idx);

            if (layer_id == ZMK_KEYMAP_LAYER_ID_INVAL) {
                continue;
            }

            if (!zmk_keymap_layer_active(layer_id)) {
                continue;
            }

            const struct zmk_behavior_binding *binding =
                zmk_keymap_get_layer_binding_at_idx(layer_id, ev->position);

            if (binding) {
                bool binding_is_transparent = false;
                if (cfg->temp_layer_transparent_behavior) {
                    const struct device *binding_dev =
                        zmk_behavior_get_binding(binding->behavior_dev);
                    binding_is_transparent = (binding_dev == cfg->temp_layer_transparent_behavior);
                } else {
                    binding_is_transparent = (strcmp(binding->behavior_dev, "trans") == 0 ||
                                              strcmp(binding->behavior_dev, "TRANS") == 0);
                }

                if (!binding_is_transparent) {
                    resolved_binding = binding;
                    break;
                }
            }
        }

        // If resolved binding is &kp with a modifier keycode, don't deactivate
        if (resolved_binding) {
            bool is_kp = false;
            if (cfg->temp_layer_kp_behavior) {
                const struct device *binding_dev =
                    zmk_behavior_get_binding(resolved_binding->behavior_dev);
                is_kp = (binding_dev == cfg->temp_layer_kp_behavior);
            } else {
                is_kp = (strcmp(resolved_binding->behavior_dev, "kp") == 0 ||
                         strcmp(resolved_binding->behavior_dev, "KEY_PRESS") == 0);
            }

            if (is_kp) {
                // The param1 contains the keycode for &kp behavior
                uint32_t keycode_encoded = resolved_binding->param1;
                uint16_t usage_page = ZMK_HID_USAGE_PAGE(keycode_encoded);
                uint16_t usage_id = ZMK_HID_USAGE_ID(keycode_encoded);

                if (!usage_page) {
                    usage_page = HID_USAGE_KEY;
                }

                // Check if it's in the keep-keycodes list if configured
                bool should_keep = false;
                if (cfg->temp_layer_keep_keycodes_len > 0) {
                    for (size_t j = 0; j < cfg->temp_layer_keep_keycodes_len; j++) {
                        if (cfg->temp_layer_keep_keycodes[j] == usage_id) {
                            should_keep = true;
                            break;
                        }
                    }
                } else {
                    // Fallback to is_mod check if keycodes not configured
                    should_keep = is_mod(usage_page, usage_id);
                }

                if (should_keep) {
                    LOG_DBG("Resolved binding is keep keycode, not deactivating "
                            "temp-layer layer");
                    continue;
                }
            }
        }

        // Deactivate the layer that is up. This is the path a stranded layer looked like
        // it should escape through - the user keeps typing - and it did not, because it
        // released temp_layer_layer, which the setters had already moved on.
        uint8_t layer = data->temp_layer_active_layer;
        LOG_DBG("Deactivating temp-layer layer %d due to key press at position %d", layer,
                ev->position);
        k_work_cancel_delayable(&data->temp_layer_deactivation_work);
        int ret = zmk_keymap_layer_deactivate(layer);
        if (ret == 0) {
            data->temp_layer_layer_active = false;
            LOG_INF("Temp-layer layer %d deactivated by key press", layer);
        }
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(runtime_processor_keycode_listener, keycode_state_changed_listener);
ZMK_SUBSCRIPTION(runtime_processor_keycode_listener, zmk_keycode_state_changed);

ZMK_LISTENER(runtime_processor_position_listener, position_state_changed_listener);
ZMK_SUBSCRIPTION(runtime_processor_position_listener, zmk_position_state_changed);

// Temp-layer layer configuration API
int zmk_input_processor_runtime_set_temp_layer(const struct device *dev, bool enabled,
                                               uint8_t layer, uint32_t activation_delay_ms,
                                               uint32_t deactivation_delay_ms, bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;

    // Release before rewriting: this is the call the customer report lands on (enable the
    // feature, move the pointer, pick a layer) and it used to strand whatever was up.
    temp_layer_release_now(data);

    data->temp_layer_enabled = enabled;
    data->temp_layer_layer = layer;
    data->temp_layer_activation_delay_ms = activation_delay_ms;
    data->temp_layer_deactivation_delay_ms = deactivation_delay_ms;

    if (persistent) {
        data->persistent_temp_layer_enabled = enabled;
        data->persistent_temp_layer_layer = layer;
        data->persistent_temp_layer_activation_delay_ms = activation_delay_ms;
        data->persistent_temp_layer_deactivation_delay_ms = deactivation_delay_ms;
    }

    LOG_INF("Temp-layer layer config: enabled=%d, layer=%d, act_delay=%d, "
            "deact_delay=%d%s",
            enabled, layer, activation_delay_ms, deactivation_delay_ms,
            persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        // Raise event for persistent changes
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_set_temp_layer_enabled(const struct device *dev, bool enabled,
                                                       bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;

    // Both ordinary release paths are gated on temp_layer_enabled, so switching off with
    // the layer up removes every route back down. Let go first.
    temp_layer_release_now(data);

    data->temp_layer_enabled = enabled;

    if (persistent) {
        data->persistent_temp_layer_enabled = enabled;
    }

    LOG_INF("Temp-layer enabled: %d%s", enabled, persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_set_temp_layer_layer(const struct device *dev, uint8_t layer,
                                                     bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;

    // Changing which layer this is means the layer that is up is no longer ours to keep.
    temp_layer_release_now(data);

    data->temp_layer_layer = layer;

    if (persistent) {
        data->persistent_temp_layer_layer = layer;
    }

    LOG_INF("Temp-layer layer: %d%s", layer, persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_set_temp_layer_activation_delay(const struct device *dev,
                                                                uint32_t activation_delay_ms,
                                                                bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;
    data->temp_layer_activation_delay_ms = activation_delay_ms;

    if (persistent) {
        data->persistent_temp_layer_activation_delay_ms = activation_delay_ms;
    }

    LOG_INF("Temp-layer activation delay: %dms%s", activation_delay_ms,
            persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_set_temp_layer_deactivation_delay(const struct device *dev,
                                                                  uint32_t deactivation_delay_ms,
                                                                  bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;
    data->temp_layer_deactivation_delay_ms = deactivation_delay_ms;

    if (persistent) {
        data->persistent_temp_layer_deactivation_delay_ms = deactivation_delay_ms;
    }

    LOG_INF("Temp-layer deactivation delay: %dms%s", deactivation_delay_ms,
            persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_set_active_layers(const struct device *dev, uint32_t layers,
                                                  bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;
    data->active_layers = layers;

    if (persistent) {
        data->persistent_active_layers = layers;
    }

    LOG_INF("Active layers: 0x%08x%s", layers, persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_set_axis_snap_mode(const struct device *dev, uint8_t mode,
                                                   bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    if (mode > ZMK_INPUT_PROCESSOR_AXIS_SNAP_MODE_Y) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;
    data->axis_snap_mode = mode;

    // Reset snap state when mode changes
    data->axis_snap_cross_axis_accum = 0;

    if (persistent) {
        data->persistent_axis_snap_mode = mode;
    }

    LOG_INF("Axis snap mode: %d%s", mode, persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_set_axis_snap_threshold(const struct device *dev,
                                                        uint16_t threshold, bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;
    data->axis_snap_threshold = threshold;

    if (persistent) {
        data->persistent_axis_snap_threshold = threshold;
    }

    LOG_INF("Axis snap threshold: %d%s", threshold, persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_set_axis_snap_timeout(const struct device *dev, uint16_t timeout_ms,
                                                      bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;
    data->axis_snap_timeout_ms = timeout_ms;

    if (persistent) {
        data->persistent_axis_snap_timeout_ms = timeout_ms;
    }

    LOG_INF("Axis snap timeout: %d ms%s", timeout_ms,
            persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_set_axis_snap(const struct device *dev, uint8_t mode,
                                              uint16_t threshold, uint16_t timeout_ms,
                                              bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    if (mode > ZMK_INPUT_PROCESSOR_AXIS_SNAP_MODE_Y) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;
    data->axis_snap_mode = mode;
    data->axis_snap_threshold = threshold;
    data->axis_snap_timeout_ms = timeout_ms;

    // Reset snap state when configuration changes
    data->axis_snap_cross_axis_accum = 0;

    if (persistent) {
        data->persistent_axis_snap_mode = mode;
        data->persistent_axis_snap_threshold = threshold;
        data->persistent_axis_snap_timeout_ms = timeout_ms;
    }

    LOG_INF("Axis snap config: mode=%d, threshold=%d, timeout=%d ms%s", mode, threshold, timeout_ms,
            persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_set_x_invert(const struct device *dev, bool invert,
                                             bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;
    data->x_invert = invert;

    if (persistent) {
        data->persistent_x_invert = invert;
    }

    LOG_INF("X axis invert: %s%s", invert ? "true" : "false",
            persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_set_y_invert(const struct device *dev, bool invert,
                                             bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;
    data->y_invert = invert;

    if (persistent) {
        data->persistent_y_invert = invert;
    }

    LOG_INF("Y axis invert: %s%s", invert ? "true" : "false",
            persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

void zmk_input_processor_runtime_temp_layer_keep_active(const struct device *dev,
                                                        bool keep_active) {
    if (!dev) {
        return;
    }

    struct runtime_processor_data *data = dev->data;
    data->temp_layer_keep_active = keep_active;

    LOG_DBG("Temp-layer keep_active set to %d", keep_active);

    // If releasing keep_active and layer is still active, deactivate
    // immediately
    if (!keep_active && data->temp_layer_enabled && data->temp_layer_layer_active) {
        k_work_reschedule(&data->temp_layer_deactivation_work, K_NO_WAIT);
    }
}

int zmk_input_processor_runtime_set_xy_to_scroll_enabled(const struct device *dev, bool enabled,
                                                         bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;
    data->xy_to_scroll_enabled = enabled;

    if (persistent) {
        data->persistent_xy_to_scroll_enabled = enabled;
    }

    LOG_INF("XY-to-scroll enabled: %d%s", enabled, persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}

int zmk_input_processor_runtime_set_xy_swap_enabled(const struct device *dev, bool enabled,
                                                    bool persistent) {
    if (!dev) {
        return -EINVAL;
    }

    struct runtime_processor_data *data = dev->data;
    data->xy_swap_enabled = enabled;

    if (persistent) {
        data->persistent_xy_swap_enabled = enabled;
    }

    LOG_INF("XY-swap enabled: %d%s", enabled, persistent ? " (persistent)" : " (temporary)");

    int ret = 0;
#if IS_ENABLED(CONFIG_SETTINGS)
    if (persistent) {
        ret = schedule_save_processor_settings(dev);
        raise_state_changed_event(dev);
    }
#endif

    return ret;
}
