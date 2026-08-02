/*
 * Copyright (c) 2025 Mariano Uvalle
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT azoteq_iqs5xx

#include <stdlib.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "iqs5xx.h"

LOG_MODULE_REGISTER(iqs5xx, CONFIG_INPUT_LOG_LEVEL);

static int iqs5xx_read_reg16(const struct device *dev, uint16_t reg, uint16_t *val) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t buf[2];
    uint8_t reg_buf[2] = {reg >> 8, reg & 0xFF};
    int ret;

    ret = i2c_write_read_dt(&config->i2c, reg_buf, sizeof(reg_buf), buf, sizeof(buf));
    if (ret < 0) {
        return ret;
    }

    *val = (buf[0] << 8) | buf[1];
    return 0;
}

static int iqs5xx_write_reg16(const struct device *dev, uint16_t reg, uint16_t val) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t buf[4] = {reg >> 8, reg & 0xFF, val >> 8, val & 0xFF};

    return i2c_write_dt(&config->i2c, buf, sizeof(buf));
}

static int iqs5xx_read_reg8(const struct device *dev, uint16_t reg, uint8_t *val) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t reg_buf[2] = {reg >> 8, reg & 0xFF};

    return i2c_write_read_dt(&config->i2c, reg_buf, sizeof(reg_buf), val, 1);
}

static int iqs5xx_write_reg8(const struct device *dev, uint16_t reg, uint8_t val) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t buf[3] = {reg >> 8, reg & 0xFF, val};

    return i2c_write_dt(&config->i2c, buf, sizeof(buf));
}

static int iqs5xx_end_comm_window(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t buf[3] = {IQS5XX_END_COMM_WINDOW >> 8, IQS5XX_END_COMM_WINDOW & 0xFF, 0x00};

    return i2c_write_dt(&config->i2c, buf, sizeof(buf));
}

static void iqs5xx_button_release_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct iqs5xx_data *data = CONTAINER_OF(dwork, struct iqs5xx_data, button_release_work);

    // TODO: This loop should only deactivate one button.
    // Log a warning when that is not the case.
    for (int i = 0; i < 3; i++) {
        LOG_INF("Releasing synthetic button");
        if (data->buttons_pressed & BIT(i)) {
            input_report_key(data->dev, INPUT_BTN_0 + i, 0, true, K_FOREVER);
            // Turn off the bit.
            // NOTE: This is a potential race.
            data->buttons_pressed &= ~BIT(i);
        }
    }
}

// Option 1 deferred two-finger-tap right-click: scheduled on the first 2-finger tap and fired here
// only if the double-tap window expired with no second tap (a real single two-finger tap). A
// second tap cancels this work and emits "show Activities" (Super) instead, so a double-tap never
// presses a mouse button -- which is what lets GNOME open the overview.
static void iqs5xx_two_finger_tap_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct iqs5xx_data *data = CONTAINER_OF(dwork, struct iqs5xx_data, two_finger_tap_work);
    data->last_two_finger_tap_ms = 0;
    input_report_key(data->dev, INPUT_BTN_1, 1, true, K_FOREVER); // right-click press
    data->buttons_pressed |= BIT(INPUT_BTN_1 - INPUT_BTN_0);
    k_work_schedule(&data->button_release_work, K_MSEC(100));     // auto-release like a normal tap
}

// Dedicated, low-priority work queue for the touchpad's blocking I2C reads. During hard
// finger movement, RDY fires during every read cycle, so the read work re-queues itself
// back-to-back. On the shared system work queue that monopolizes it and starves the BLE
// peripheral's connection-cleanup + advertising work -> the just-dropped connection object
// never frees, advertising can't (re)start, and the split fails to reconnect (intermittent,
// only under heavy touchpad load). A separate preemptible-priority queue keeps the system
// queue free for BLE. (Pairs with the -EINVAL advertising retry in split/bluetooth/
// peripheral.c, which handles the transient advertise-before-cleanup race.)
//
// The scroll-inertia momentum timer (below) also runs on this queue, so it and the RDY
// read work are serialized on one thread -> no locking is needed on the fling_* state.
#define IQS5XX_WORKQ_STACK_SIZE 2048
#define IQS5XX_WORKQ_PRIORITY 10
K_THREAD_STACK_DEFINE(iqs5xx_workq_stack, IQS5XX_WORKQ_STACK_SIZE);
static struct k_work_q iqs5xx_workq;
static bool iqs5xx_workq_started;

// Clamp an emitted wheel/hwheel step to the HID int8 range. The ZMK scroll sink
// truncates to int8 and WRAPS (not saturates), so an un-clamped large step (a
// bunched fast scroll, or the first coast tick after a hard flick) would jump the
// opposite direction. Callers keep the un-emitted remainder in their accumulator,
// so clamping never loses scroll distance.
#define IQS5XX_WHEEL_CLAMP(s) ((s) > 127 ? 127 : ((s) < -127 ? -127 : (s)))

// Effective scroll divisor for a per-cycle speed magnitude (sensor units). Computed
// in int32 so an aggressively tuned scroll-accel-k cannot wrap the subtrahend, and
// so passing INT16_MIN cannot overflow the magnitude; the result saturates to
// [scroll_min_div, scroll_base_div] and is always >= 1.
static inline int16_t iqs5xx_accel_div(const struct iqs5xx_config *config, int32_t mag) {
    if (mag < 0) {
        mag = -mag;
    }
    int32_t sub = ((uint32_t)config->scroll_accel_k * (uint32_t)mag) >> config->scroll_accel_shift;
    int32_t d = (int32_t)config->scroll_base_div - sub;
    if (d < (int32_t)config->scroll_min_div) {
        d = (int32_t)config->scroll_min_div;
    }
    if (d < 1) {
        d = 1;
    }
    return (int16_t)d;
}

// --- Scroll inertia (fling) --------------------------------------------------
// After a fast two-finger scroll lifts off, keep emitting decaying wheel detents
// from a timer so content "coasts" like a precision touchpad. The handler does NO
// I2C and never touches the comm window -- it only reports relative wheel events.

static void iqs5xx_cancel_fling(struct iqs5xx_data *data) {
    if (data->fling_active) {
        k_work_cancel_delayable(&data->momentum_work);
        data->fling_active = false;
        data->fling_vy = 0;
        data->fling_acc_y = 0;
    }
}

static void iqs5xx_momentum_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct iqs5xx_data *data = CONTAINER_OF(dwork, struct iqs5xx_data, momentum_work);
    const struct device *dev = data->dev;
    const struct iqs5xx_config *config = dev->config;

    if (!data->fling_active) {
        return;
    }

    // Decay the coasting velocity (Q8 detents/tick). Integer divide truncates
    // toward zero, which only shortens the tail slightly -- harmless. Guard the
    // denominator: a misconfigured fling-decay-den = 0 would divide-by-zero, which
    // on this Cortex-M4 (DIV_0_TRP on by default) is a fatal UsageFault.
    int32_t decay_den = config->fling_decay_den ? (int32_t)config->fling_decay_den : 1;
    data->fling_vy = (data->fling_vy * (int32_t)config->fling_decay_num) / decay_den;

    int32_t vmag = data->fling_vy < 0 ? -data->fling_vy : data->fling_vy;
    if (vmag < (int32_t)config->fling_stop) {
        // Too slow to matter: stop coasting (no reschedule).
        data->fling_active = false;
        data->fling_vy = 0;
        data->fling_acc_y = 0;
        return;
    }

    // Accumulate Q8 detents and emit whole steps. Division truncates toward zero so
    // the remainder keeps the correct sign for both scroll directions; the step is
    // clamped to the HID int8 range with the leftover kept in fling_acc_y.
    data->fling_acc_y += data->fling_vy;
    int32_t steps = IQS5XX_WHEEL_CLAMP(data->fling_acc_y / 256);
    if (steps != 0) {
        data->fling_acc_y -= steps * 256;
        input_report_rel(dev, INPUT_REL_WHEEL, (int)steps, true, K_FOREVER);
    }

    k_work_schedule_for_queue(&iqs5xx_workq, &data->momentum_work, K_MSEC(config->fling_tick_ms));
}

// Seed a coast from the scroll-lift velocity. Reproduces the *accelerated* detent
// rate the finger had at lift (reusing the same eff_div curve as active scroll), so
// there is no speed discontinuity between the drag and the coast.
static void iqs5xx_maybe_start_fling(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    struct iqs5xx_data *data = dev->data;

    if (!config->inertia) {
        return;
    }

    int16_t v = data->vy_ema; // signed post-flip velocity
    int32_t vmag = v < 0 ? -(int32_t)v : v;
    if (vmag < (int32_t)config->fling_min) {
        return; // lifted too slowly: no coast
    }

    // Reproduce the accelerated detent rate the finger had at lift.
    int16_t eff_div = iqs5xx_accel_div(config, v);

    // Q8 detents per tick = (v / eff_div) << 8, sign preserved.
    data->fling_vy = ((int32_t)v << 8) / eff_div;
    data->fling_acc_y = 0;
    data->fling_active = true;
    k_work_schedule_for_queue(&iqs5xx_workq, &data->momentum_work, K_MSEC(config->fling_tick_ms));
}

// --- Touchpad recovery after a power-cycle (deep-sleep wake) ------------------
// Deep sleep runs zmk_pm_suspend_devices() -> suspends EXT_POWER -> cuts the touchpad's
// switched-VCC rail, then System OFF. Wake is a full chip reset, so the driver re-inits
// while the chip is still doing its power-on ATI settle and NACKs I2C. A fixed post-reset
// delay is unreliable (the settle time is marginal), which left the pad dead until a manual
// reset. So: (a) setup polls until the chip ACKs before configuring, and (b) the work
// handler re-inits the chip if it goes persistently unreachable at runtime.
#define IQS5XX_READY_POLL_MS 20
#define IQS5XX_READY_TRIES 30    // ~600 ms max for the chip to answer after power-on
#define IQS5XX_IO_FAIL_RECOVER 5 // consecutive runtime I2C failures before a re-init

static int iqs5xx_setup_device(const struct device *dev);

// Poll a benign read until the chip ACKs (it NACKs while powering up / running ATI).
static int iqs5xx_wait_for_ready(const struct device *dev) {
    uint8_t v;
    for (int i = 0; i < IQS5XX_READY_TRIES; i++) {
        if (iqs5xx_read_reg8(dev, IQS5XX_SYSTEM_INFO_0, &v) == 0) {
            return 0;
        }
        k_msleep(IQS5XX_READY_POLL_MS);
    }
    return -ETIMEDOUT;
}

// Full recovery: pulse RESET (clean power-on-reset) then reconfigure. Runs on the
// touchpad work queue, so it may block briefly (only when the chip is already dead).
static int iqs5xx_recover(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    if (config->reset_gpio.port) {
        gpio_pin_set_dt(&config->reset_gpio, 1); // assert (active-low)
        k_msleep(1);
        gpio_pin_set_dt(&config->reset_gpio, 0); // release
        k_msleep(10);
    }
    return iqs5xx_setup_device(dev); // setup waits for the chip, then configures
}

static void iqs5xx_work_handler(struct k_work *work) {
    struct iqs5xx_data *data = CONTAINER_OF(work, struct iqs5xx_data, work);
    const struct device *dev = data->dev;
    const struct iqs5xx_config *config = dev->config;
    uint8_t sys_info_0, sys_info_1, gesture_events_0, gesture_events_1, num_fingers;
    int ret;

    // Read system info registers.
    ret = iqs5xx_read_reg8(dev, IQS5XX_SYSTEM_INFO_0, &sys_info_0);
    if (ret < 0) {
        // The chip drops off the bus after a deep-sleep power-cycle (rail cut + cold
        // re-init). If it stays unreachable, re-initialize it (reset + reconfigure)
        // instead of spamming errors forever until a manual reset.
        if (++data->io_fail_count >= IQS5XX_IO_FAIL_RECOVER) {
            data->io_fail_count = 0;
            LOG_WRN("Touchpad unreachable; re-initializing");
            if (iqs5xx_recover(dev) == 0) {
                LOG_INF("Touchpad recovered");
            }
        } else {
            LOG_ERR("Failed to read system info 0: %d", ret);
        }
        goto end_comm;
    }
    data->io_fail_count = 0;

    ret = iqs5xx_read_reg8(dev, IQS5XX_SYSTEM_INFO_1, &sys_info_1);
    if (ret < 0) {
        LOG_ERR("Failed to read system info 1: %d", ret);
        goto end_comm;
    }

    ret = iqs5xx_read_reg8(dev, IQS5XX_GESTURE_EVENTS_0, &gesture_events_0);
    if (ret < 0) {
        LOG_ERR("Failed to read gesture events: %d", ret);
        goto end_comm;
    }

    ret = iqs5xx_read_reg8(dev, IQS5XX_GESTURE_EVENTS_1, &gesture_events_1);
    if (ret < 0) {
        LOG_ERR("Failed to read gesture events 1: %d", ret);
        goto end_comm;
    }

    // Read the finger count up front so the 3-finger swipe logic below can use
    // it before the if/else chain.
    ret = iqs5xx_read_reg8(dev, IQS5XX_NUM_FINGERS, &num_fingers);
    if (ret < 0) {
        LOG_ERR("Failed to read number of fingers: %d", ret);
        goto end_comm;
    }

    // Handle reset indication.
    if (sys_info_0 & IQS5XX_SHOW_RESET) {
        LOG_INF("Device reset detected");
        // The gesture context is meaningless across a device reset: drop any
        // in-flight coast and stale scroll/velocity state so a leftover vy_ema
        // cannot seed a phantom coast on the first post-reset cycle.
        iqs5xx_cancel_fling(data);
        data->scroll_active = false;
        data->scroll_x_acc = 0;
        data->scroll_y_acc = 0;
        data->vx_ema = 0;
        data->vy_ema = 0;
        // Acknowledge reset.
        iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONTROL_0, IQS5XX_ACK_RESET);
        goto end_comm;
    }

    bool tp_movement = (sys_info_1 & IQS5XX_TP_MOVEMENT) != 0;
    bool scroll = (gesture_events_1 & IQS5XX_SCROLL) != 0;
    bool zoom = (gesture_events_1 & IQS5XX_ZOOM) != 0;
    // A coasting fling is interrupted by any genuine finger contact: a new gesture
    // taking over, or a deliberate tap-to-stop. num_fingers can read 0 on a
    // release-time gesture event, so also treat taps/holds/movement as contact.
    bool finger_contact = (num_fingers > 0) || tp_movement || zoom ||
                          (gesture_events_0 & (IQS5XX_SINGLE_TAP | IQS5XX_PRESS_AND_HOLD)) ||
                          (gesture_events_1 & IQS5XX_TWO_FINGER_TAP);
    if (data->fling_active && finger_contact) {
        iqs5xx_cancel_fling(data);
    }

    if (scroll) {
        data->scroll_active = true;
    } else {
        if (data->scroll_active) {
            // Falling edge: a scroll just ended. Seed inertia from the lift-off
            // velocity while vy_ema still holds it (cleared just below).
            data->scroll_active = false;
            iqs5xx_maybe_start_fling(dev);
        }
        // Clear accumulators and velocity estimate when not actively scrolling.
        data->scroll_x_acc = 0;
        data->scroll_y_acc = 0;
        data->vx_ema = 0;
        data->vy_ema = 0;
    }
    // Zoom is "sticky": the chip pulses the ZOOM gesture-event bit only intermittently
    // during a pinch (set one cycle, clear the next), so latch a session for the whole
    // 2-finger gesture instead of treating each clear bit as zoom-end. The old code
    // released the button-5 (Ctrl) proxy and zeroed the delta accumulator on every clear
    // bit, so Ctrl flickered and the accumulator never reached the threshold -> no zoom.
    // Press button 5 once on entry; release when the fingers lift.
    if (zoom && !data->zoom_active) {
        input_report_key(dev, INPUT_BTN_4, 1, false, K_FOREVER);
        data->zoom_active = true;
    } else if (data->zoom_active && num_fingers < 2) {
        // End the session ONLY when the fingers actually lift -- NOT on a momentary
        // scroll classification or a cleared ZOOM bit, which fragmented the session and
        // made the Ctrl proxy (btn5) flicker so the host never held Ctrl with the wheel.
        input_report_key(dev, INPUT_BTN_4, 0, true, K_FOREVER);
        data->zoom_active = false;
        data->zoom_acc = 0;
    }
    if (num_fingers != 3) {
        // Three-finger swipe ended (or never started): reset its accumulator/latch.
        data->swipe3_acc_y = 0;
        data->swipe3_latched = false;
    }

    uint16_t button_code;
    bool button_pressed = false;
    if (gesture_events_0 & IQS5XX_SINGLE_TAP) {
        button_pressed = true;
        button_code = INPUT_BTN_0;
    } else if ((gesture_events_1 & IQS5XX_TWO_FINGER_TAP) && !config->two_finger_double_tap) {
        // Immediate right-click only when the double-tap gesture is OFF. When ON, the two-finger-tap
        // right-click is DEFERRED (see the two_finger_double_tap block below) so a second tap can
        // turn it into "show Activities" (Super) with no mouse button held.
        button_pressed = true;
        button_code = INPUT_BTN_1;
    }

    // Two-finger DOUBLE-TAP -> "show Activities". A single two-finger tap stays a right click
    // (handled by the button_pressed path above); this only ADDS a one-shot pulse of INPUT_BTN_3 on
    // the SECOND tap within the window, which the central maps natively to &kp LGUI (Super). It keys
    // off the chip's TWO_FINGER_TAP bit -- mutually exclusive with SCROLL/ZOOM -- so it can never
    // fire during a two-finger scroll or a pinch. The timestamp is the whole state machine: a tap
    // inside the window fires and disarms (last=0); a tap outside it (or the first tap) re-arms.
    // Two-finger double-tap -> "show Activities" (Option 1: the two-finger-tap right-click is
    // DEFERRED so a double-tap emits ONLY Super). First tap: arm + schedule the deferred right-click.
    // Second tap within the window: cancel that right-click and emit the Super carrier (INPUT_BTN_3
    // -> &kp LGUI on the central) alone -- no mouse button held, so GNOME opens the overview.
    if (config->two_finger_double_tap && (gesture_events_1 & IQS5XX_TWO_FINGER_TAP)) {
        int64_t now = k_uptime_get();
        if (data->last_two_finger_tap_ms != 0 &&
            (now - data->last_two_finger_tap_ms) <= config->two_finger_double_tap_window_ms) {
            // Second tap within the window: cancel the deferred right-click and emit Super only.
            k_work_cancel_delayable(&data->two_finger_tap_work);
            data->last_two_finger_tap_ms = 0;
            input_report_key(dev, INPUT_BTN_3, 1, false, K_FOREVER);
            input_report_key(dev, INPUT_BTN_3, 0, true, K_FOREVER);
            goto end_comm;
        }
        // First tap: arm the window and defer the single-tap right-click.
        data->last_two_finger_tap_ms = now;
        k_work_reschedule(&data->two_finger_tap_work,
                          K_MSEC(config->two_finger_double_tap_window_ms));
    }

    bool hold_became_active = (gesture_events_0 & IQS5XX_PRESS_AND_HOLD) && !data->active_hold;
    bool hold_released = !(gesture_events_0 & IQS5XX_PRESS_AND_HOLD) && data->active_hold;

    int16_t rel_x = 0, rel_y = 0;
    if (tp_movement || scroll || zoom || data->zoom_active) {
        ret = iqs5xx_read_reg16(dev, IQS5XX_REL_X, (uint16_t *)&rel_x);
        if (ret < 0) {
            LOG_ERR("Failed to read relative X: %d", ret);
            goto end_comm;
        }

        ret = iqs5xx_read_reg16(dev, IQS5XX_REL_Y, (uint16_t *)&rel_y);
        if (ret < 0) {
            LOG_ERR("Failed to read relative Y: %d", ret);
            goto end_comm;
        }
    }

    // Handle movement and gestures.
    //
    // Each one of these branches needs to send the last report it makes as
    // sync to ensure that the input subsystem processes things in order.
    if (hold_became_active) {
        LOG_INF("Hold became active");
        input_report_key(dev, LEFT_BUTTON_CODE, 1, true, K_FOREVER);
        data->active_hold = true;
    } else if (hold_released) {
        LOG_INF("Hold became inactive");
        input_report_key(dev, LEFT_BUTTON_CODE, 0, true, K_FOREVER);
        data->active_hold = false;
    } else if (button_pressed) {
        // Cancel any pending release.
        k_work_cancel_delayable(&data->button_release_work);

        // Press the button immediately.
        input_report_key(dev, button_code, 1, true, K_FOREVER);
        data->buttons_pressed |= BIT(button_code - INPUT_BTN_0);

        // Schedule release after 100ms.
        k_work_schedule(&data->button_release_work, K_MSEC(100));
    } else if (data->zoom_active) {
        // Pinch-zoom session (latched above): button 5 (host maps it to Left-Ctrl) is
        // already held; emit wheel steps from the zoom delta -> Ctrl + scroll = zoom.
        // Runs for the whole 2-finger gesture, including the cycles where the chip's
        // ZOOM event bit is momentarily clear (that is why this gates on zoom_active,
        // not the raw `zoom` bit).
        //
        // The IQS5xx reports the zoom delta (change in finger separation) in the
        // RelativeX register while ZOOM is active. The per-cycle delta is small
        // (single digits on this part), so ACCUMULATE it and emit a wheel step every
        // zoom-div units -- a per-cycle magnitude threshold never fired here, so no
        // wheel was emitted and zoom did nothing. Larger zoom-div = slower zoom.
        int16_t zoom_div = config->zoom_div;
        if (zoom_div < 1) {
            zoom_div = 1;
        }
        // Accumulate the zoom delta ONLY on cycles where the chip actually reports ZOOM
        // (RelativeX holds the finger-separation change then). On the intervening
        // no-gesture cycles RelativeX is cursor-like movement of the tracked point, not
        // zoom -- accumulating it diluted and partly cancelled the real signal, so a full
        // pinch barely crossed one wheel step. btn5/Ctrl still stays held for the whole
        // session (latched above); only the delta integration is gated on the raw bit.
        if (zoom) {
            data->zoom_acc += rel_x;
        }
        if (abs(data->zoom_acc) >= zoom_div) {
            int16_t step = IQS5XX_WHEEL_CLAMP(data->zoom_acc / zoom_div);
            // Emit on the HORIZONTAL wheel so the central's zip_scroll_transform (XY_SWAP)
            // delivers it to the host as a VERTICAL wheel -- this pad is rotated 90°, so the
            // working vertical *scroll* also emits REL_HWHEEL (see the scroll branch) and the
            // transform un-rotates it. Zoom is only "Ctrl + *vertical* wheel": emitting REL_WHEEL
            // here reached the host as *horizontal* scroll, which Chrome ignores and Qt mis-signs.
            // Direction: negated so pinch-OUT (spread) zooms the way the user expects; drop the
            // minus here to swap it back if a future pad orientation inverts the feel.
            input_report_rel(dev, INPUT_REL_HWHEEL, -step, true, K_FOREVER);
            data->zoom_acc -= step * zoom_div;
        }
        goto end_comm;
    } else if (scroll) {
        // Two-finger scroll with velocity-based acceleration. The effective divisor
        // shrinks as instantaneous finger speed (|rel|) rises, so a slow drag keeps
        // the old fine feel while a fast flick emits many more detents. At |rel| == 0
        // eff_div == base_div, i.e. identical to the old linear behaviour. All knobs
        // are DT props (see azoteq,iqs5xx-common.yaml).
        const uint8_t ema_shift = config->scroll_ema_shift;

        // Only one scrolling direction is valid at a time.
        // End the communication right after reporting the movement.
        if (rel_x != 0) {
            // By default the x axis is already "natural". Flip first so the EMA and
            // accumulator track the direction content actually moves.
            if (!config->natural_scroll_x) {
                rel_x *= -1;
            }
            // Master scroll-direction toggle (default y = natural). On this hardware the
            // natural-scroll-x/-y DT baseline lands on "classic", so enabling natural
            // applies one more inversion; =n keeps the classic baseline.
            if (IS_ENABLED(CONFIG_INPUT_AZOTEQ_IQS5XX_NATURAL_SCROLL)) {
                rel_x *= -1;
            }
            data->vx_ema += (rel_x - data->vx_ema) >> ema_shift;
            int16_t eff_div = iqs5xx_accel_div(config, rel_x);
            data->scroll_x_acc += rel_x;
            int32_t step = IQS5XX_WHEEL_CLAMP(data->scroll_x_acc / eff_div);
            if (step != 0) {
                input_report_rel(dev, INPUT_REL_HWHEEL, (int)step, true, K_FOREVER);
                data->scroll_x_acc -= step * eff_div;
            }
            goto end_comm;
        }
        if (rel_y != 0) {
            if (config->natural_scroll_y) {
                rel_y *= -1;
            }
            // Master scroll-direction toggle (default y = natural). On this hardware the
            // natural-scroll-x/-y DT baseline lands on "classic", so enabling natural
            // applies one more inversion; =n keeps the classic baseline.
            if (IS_ENABLED(CONFIG_INPUT_AZOTEQ_IQS5XX_NATURAL_SCROLL)) {
                rel_y *= -1;
            }
            data->vy_ema += (rel_y - data->vy_ema) >> ema_shift;
            int16_t eff_div = iqs5xx_accel_div(config, rel_y);
            data->scroll_y_acc += rel_y;
            int32_t step = IQS5XX_WHEEL_CLAMP(data->scroll_y_acc / eff_div);
            if (step != 0) {
                input_report_rel(dev, INPUT_REL_WHEEL, (int)step, true, K_FOREVER);
                data->scroll_y_acc -= step * eff_div;
            }

            goto end_comm;
        }
    } else if (config->three_finger_swipe && num_fingers == 3) {
        // No native 3-finger gesture: accumulate vertical movement ourselves and
        // pulse mouse button 4 once when it crosses the threshold upward. Placed
        // before tp_movement so a 3-finger drag does not also move the cursor.
        // rel_y sign for "up" follows orientation (switch-xy + listener
        // transforms): upward is typically negative. Flip if needed (guide 9.3).
        data->swipe3_acc_y += rel_y;

        if (!data->swipe3_latched &&
            data->swipe3_acc_y <= -(int16_t)config->three_finger_swipe_threshold) {
            // Pulse mouse button 4: press + release in one report cycle.
            input_report_key(dev, INPUT_BTN_3, 1, false, K_FOREVER);
            input_report_key(dev, INPUT_BTN_3, 0, true, K_FOREVER);
            data->swipe3_latched = true;
        }
        goto end_comm;
    } else if (tp_movement) {
        if (rel_x != 0 || rel_y != 0) {
            input_report_rel(dev, INPUT_REL_X, rel_x, false, K_FOREVER);
            input_report_rel(dev, INPUT_REL_Y, rel_y, true, K_FOREVER);
        }
    }

end_comm:
    // End communication window.
    iqs5xx_end_comm_window(dev);
}

static void iqs5xx_rdy_handler(const struct device *port, struct gpio_callback *cb,
                               gpio_port_pins_t pins) {
    struct iqs5xx_data *data = CONTAINER_OF(cb, struct iqs5xx_data, rdy_cb);

    k_work_submit_to_queue(&iqs5xx_workq, &data->work);
}

#if IS_ENABLED(CONFIG_INPUT_AZOTEQ_IQS5XX_DUMP_POWER_REGS)
// Diagnostic (default off). Read and log the chip's power-mode registers once at
// setup so their ACTUAL power-on defaults become known facts before any battery
// tuning. The addresses are datasheet-typical (see iqs5xx.h) and confirming them is
// exactly the point. Needs a log backend to be visible: RTT on the peripheral, or a
// throwaway USB-logging build (e.g. ... -b eyelash_corne_right -l). See
// docs/Brainstorming_Eyelash_Corne_Touchpad_Battery_Usage.md, open questions 1-2.
static void iqs5xx_dump_power_regs(const struct device *dev) {
    uint16_t v;
#define IQS5XX_DUMP16(addr, label)                                                                  \
    if (iqs5xx_read_reg16(dev, (addr), &v) == 0) {                                                  \
        LOG_INF("  0x%04X %-22s = %5u", (addr), (label), v);                                        \
    } else {                                                                                       \
        LOG_WRN("  0x%04X %-22s read FAILED", (addr), (label));                                     \
    }
    LOG_INF("IQS5xx power-mode regs (confirm defaults; addrs datasheet-typical, VERIFY):");
    IQS5XX_DUMP16(IQS5XX_ACTIVE_REPORT_RATE, "ActiveReportRate ms");
    IQS5XX_DUMP16(IQS5XX_IDLE_TOUCH_REPORT_RATE, "IdleTouchReportRate ms");
    IQS5XX_DUMP16(IQS5XX_IDLE_REPORT_RATE, "IdleReportRate ms");
    IQS5XX_DUMP16(IQS5XX_LP1_REPORT_RATE, "LP1ReportRate ms");
    IQS5XX_DUMP16(IQS5XX_LP2_REPORT_RATE, "LP2ReportRate ms");
    IQS5XX_DUMP16(IQS5XX_ACTIVE_MODE_TIMEOUT, "ActiveModeTimeout");
    IQS5XX_DUMP16(IQS5XX_IDLE_TOUCH_MODE_TIMEOUT, "IdleTouchModeTimeout");
    IQS5XX_DUMP16(IQS5XX_IDLE_MODE_TIMEOUT, "IdleModeTimeout");
    IQS5XX_DUMP16(IQS5XX_LP1_MODE_TIMEOUT, "LP1ModeTimeout");
#undef IQS5XX_DUMP16
    uint8_t sc0 = 0, sc1 = 0;
    if (iqs5xx_read_reg8(dev, IQS5XX_SYSTEM_CONFIG_0, &sc0) == 0 &&
        iqs5xx_read_reg8(dev, IQS5XX_SYSTEM_CONFIG_1, &sc1) == 0) {
        LOG_INF("  0x058E SYSTEM_CONFIG_0        = 0x%02X (MANUAL_CTRL=%d REATI=%d ALP_REATI=%d)", sc0,
                !!(sc0 & IQS5XX_MANUAL_CONTROL), !!(sc0 & IQS5XX_REATI), !!(sc0 & IQS5XX_ALP_REATI));
        LOG_INF("  0x058F SYSTEM_CONFIG_1        = 0x%02X", sc1);
    }
}
#endif // CONFIG_INPUT_AZOTEQ_IQS5XX_DUMP_POWER_REGS

static int iqs5xx_setup_device(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    int ret;

    // After a power-cycle (cold boot or deep-sleep wake) the chip NACKs I2C until its
    // power-on ATI completes; poll until it answers before configuring, instead of
    // relying on a single fixed delay that is sometimes too short (-> dead touchpad).
    ret = iqs5xx_wait_for_ready(dev);
    if (ret < 0) {
        LOG_ERR("Touchpad not responding on I2C: %d", ret);
        return ret;
    }

    // Enable event mode and trackpad events.
    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_1,
                            IQS5XX_EVENT_MODE | IQS5XX_TP_EVENT | IQS5XX_GESTURE_EVENT);
    if (ret < 0) {
        LOG_ERR("Failed to configure event mode: %d", ret);
        return ret;
    }

    ret = iqs5xx_write_reg8(dev, IQS5XX_BOTTOM_BETA, config->bottom_beta);
    if (ret < 0) {
        LOG_ERR("Failed to set bottom beta: %d", ret);
        return ret;
    }

    ret = iqs5xx_write_reg8(dev, IQS5XX_STATIONARY_THRESH, config->stationary_threshold);
    if (ret < 0) {
        LOG_ERR("Failed to set bottom stationary threshold: %d", ret);
        return ret;
    }

    // TODO: Expose these through dts bindings.
    // Set filter settings with:
    // - IIR filter enabled
    // - MAV filter enabled
    // - IIR select disabled (dynamic IIR)
    // - ALP count filter enabled
    ret = iqs5xx_write_reg8(dev, IQS5XX_FILTER_SETTINGS,
                            IQS5XX_IIR_FILTER | IQS5XX_MAV_FILTER | IQS5XX_ALP_COUNT_FILTER);
    if (ret < 0) {
        LOG_ERR("Failed to configure filter settings: %d", ret);
        return ret;
    }

    uint8_t single_finger_gestures = 0;
    single_finger_gestures |= config->one_finger_tap ? IQS5XX_SINGLE_TAP : 0;
    single_finger_gestures |= config->press_and_hold ? IQS5XX_PRESS_AND_HOLD : 0;
    // Configure single finger gestures.
    ret = iqs5xx_write_reg8(dev, IQS5XX_SINGLE_FINGER_GESTURES_CONF, single_finger_gestures);
    if (ret < 0) {
        LOG_ERR("Failed to configure single finger gestures: %d", ret);
        return ret;
    }

    // Configure the hold time for the press and hold gesture.
    ret = iqs5xx_write_reg16(dev, IQS5XX_HOLD_TIME, config->press_and_hold_time);
    if (ret < 0) {
        LOG_ERR("Failed to configure the hold time: %d", ret);
        return ret;
    }

    uint8_t two_finger_gestures = 0;
    two_finger_gestures |= config->two_finger_tap ? IQS5XX_TWO_FINGER_TAP : 0;
    two_finger_gestures |= config->scroll ? IQS5XX_SCROLL : 0;
    two_finger_gestures |= config->zoom ? IQS5XX_ZOOM : 0;
    // Configure multi finger gestures.
    ret = iqs5xx_write_reg8(dev, IQS5XX_MULTI_FINGER_GESTURES_CONF, two_finger_gestures);
    if (ret < 0) {
        LOG_ERR("Failed to configure multi finger gestures: %d", ret);
        return ret;
    }

    // Configure axes.
    uint8_t xy_config = 0;
    xy_config |= config->flip_x ? IQS5XX_FLIP_X : 0;
    xy_config |= config->flip_y ? IQS5XX_FLIP_Y : 0;
    xy_config |= config->switch_xy ? IQS5XX_SWITCH_XY_AXIS : 0;
    ret = iqs5xx_write_reg8(dev, IQS5XX_XY_CONFIG_0, xy_config);
    if (ret < 0) {
        LOG_ERR("Failed to configure axes: %d", ret);
        return ret;
    }

    // Configure system settings.
    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_0, IQS5XX_SETUP_COMPLETE | IQS5XX_WDT);
    if (ret < 0) {
        LOG_ERR("Failed to configure system: %d", ret);
        return ret;
    }

#if IS_ENABLED(CONFIG_INPUT_AZOTEQ_IQS5XX_DUMP_POWER_REGS)
    // Log the (unconfigured) power-mode registers so their real defaults are known
    // before tuning them for battery. Still inside the open comm window.
    iqs5xx_dump_power_regs(dev);
#endif

    // End communication window.
    ret = iqs5xx_end_comm_window(dev);
    if (ret < 0) {
        LOG_ERR("Failed to end comm window during initialization: %d", ret);
        return ret;
    }

    return 0;
}

static int iqs5xx_init(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    struct iqs5xx_data *data = dev->data;
    int ret;

    if (!i2c_is_ready_dt(&config->i2c)) {
        LOG_ERR("I2C device not ready");
        return -ENODEV;
    }

    data->dev = dev;
    k_work_init(&data->work, iqs5xx_work_handler);
    k_work_init_delayable(&data->button_release_work, iqs5xx_button_release_work_handler);
    k_work_init_delayable(&data->two_finger_tap_work, iqs5xx_two_finger_tap_work_handler);
    k_work_init_delayable(&data->momentum_work, iqs5xx_momentum_work_handler);

    // Start the dedicated touchpad work queue once (shared across instances) so its blocking
    // I2C reads never monopolize the system queue and starve BLE split reconnection.
    if (!iqs5xx_workq_started) {
        k_work_queue_start(&iqs5xx_workq, iqs5xx_workq_stack,
                           K_THREAD_STACK_SIZEOF(iqs5xx_workq_stack), IQS5XX_WORKQ_PRIORITY, NULL);
        iqs5xx_workq_started = true;
    }

    // Configure reset GPIO if available.
    if (config->reset_gpio.port) {
        if (!gpio_is_ready_dt(&config->reset_gpio)) {
            LOG_ERR("Reset GPIO not ready");
            return -ENODEV;
        }

        ret = gpio_pin_configure_dt(&config->reset_gpio, GPIO_OUTPUT_ACTIVE);
        if (ret < 0) {
            LOG_ERR("Failed to configure reset GPIO: %d", ret);
            return ret;
        }

        // Reset the device.
        gpio_pin_set_dt(&config->reset_gpio, 1);
        k_msleep(1);
        gpio_pin_set_dt(&config->reset_gpio, 0);
        k_msleep(10);
    }

    // Configure RDY GPIO.
    if (!gpio_is_ready_dt(&config->rdy_gpio)) {
        LOG_ERR("RDY GPIO not ready");
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&config->rdy_gpio, GPIO_INPUT);
    if (ret < 0) {
        LOG_ERR("Failed to configure RDY GPIO: %d", ret);
        return ret;
    }

    gpio_init_callback(&data->rdy_cb, iqs5xx_rdy_handler, BIT(config->rdy_gpio.pin));
    ret = gpio_add_callback(config->rdy_gpio.port, &data->rdy_cb);
    if (ret < 0) {
        LOG_ERR("Failed to add RDY callback: %d", ret);
        return ret;
    }

    ret = gpio_pin_interrupt_configure_dt(&config->rdy_gpio, GPIO_INT_EDGE_RISING);
    if (ret < 0) {
        LOG_ERR("Failed to configure RDY interrupt: %d", ret);
        return ret;
    }

    // Wait for device to be ready.
    k_msleep(100);

    // Setup device configuration.
    ret = iqs5xx_setup_device(dev);
    if (ret < 0) {
        LOG_ERR("Failed to setup device: %d", ret);
        return ret;
    }

    data->initialized = true;
    LOG_INF("IQS5xx trackpad initialized");

    return 0;
}

// Replace CONFIG_INPUT_INIT_PRIORITY with the azoteq specific value.
#define IQS5XX_INIT(n)                                                                             \
    static struct iqs5xx_data iqs5xx_data_##n;                                                     \
    static const struct iqs5xx_config iqs5xx_config_##n = {                                        \
        .i2c = I2C_DT_SPEC_INST_GET(n),                                                            \
        .rdy_gpio = GPIO_DT_SPEC_INST_GET(n, rdy_gpios),                                           \
        .reset_gpio = GPIO_DT_SPEC_INST_GET_OR(n, reset_gpios, {0}),                               \
        .one_finger_tap = DT_INST_PROP(n, one_finger_tap),                                         \
        .press_and_hold = DT_INST_PROP(n, press_and_hold),                                         \
        .two_finger_tap = DT_INST_PROP(n, two_finger_tap),                                         \
        .zoom = DT_INST_PROP(n, zoom),                                                             \
        .zoom_div = DT_INST_PROP_OR(n, zoom_div, 16),                                              \
        .three_finger_swipe = DT_INST_PROP(n, three_finger_swipe),                                 \
        .three_finger_swipe_threshold = DT_INST_PROP(n, three_finger_swipe_threshold),             \
        .two_finger_double_tap = DT_INST_PROP(n, two_finger_double_tap),                           \
        .two_finger_double_tap_window_ms = DT_INST_PROP_OR(n, two_finger_double_tap_window_ms, 250),\
        .scroll = DT_INST_PROP(n, scroll),                                                         \
        .natural_scroll_x = DT_INST_PROP(n, natural_scroll_x),                                     \
        .natural_scroll_y = DT_INST_PROP(n, natural_scroll_y),                                     \
        .scroll_base_div = DT_INST_PROP_OR(n, scroll_base_div, 32),                                \
        .scroll_min_div = DT_INST_PROP_OR(n, scroll_min_div, 6),                                   \
        .scroll_accel_k = DT_INST_PROP_OR(n, scroll_accel_k, 72),                                  \
        .scroll_accel_shift = DT_INST_PROP_OR(n, scroll_accel_shift, 8),                           \
        .scroll_ema_shift = DT_INST_PROP_OR(n, scroll_ema_shift, 2),                               \
        .inertia = DT_INST_PROP(n, scroll_inertia),                                                \
        .fling_min = DT_INST_PROP_OR(n, fling_min, 6),                                             \
        .fling_stop = DT_INST_PROP_OR(n, fling_stop, 96),                                          \
        .fling_decay_num = DT_INST_PROP_OR(n, fling_decay_num, 240),                               \
        .fling_decay_den = DT_INST_PROP_OR(n, fling_decay_den, 256),                               \
        .fling_tick_ms = DT_INST_PROP_OR(n, fling_tick_ms, 16),                                    \
        .press_and_hold_time = DT_INST_PROP_OR(n, press_and_hold_time, 250),                       \
        .switch_xy = DT_INST_PROP(n, switch_xy),                                                   \
        .flip_x = DT_INST_PROP(n, flip_x),                                                         \
        .flip_y = DT_INST_PROP(n, flip_y),                                                         \
        .bottom_beta = DT_INST_PROP_OR(n, bottom_beta, 5),                                         \
        .stationary_threshold = DT_INST_PROP_OR(n, stationary_threshold, 5),                       \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, iqs5xx_init, NULL, &iqs5xx_data_##n, &iqs5xx_config_##n, POST_KERNEL, \
                          CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(IQS5XX_INIT)
