#include <zephyr/device.h>

#define IQS5XX_NUM_FINGERS 0x0011
#define IQS5XX_REL_X 0x0012          // 2 bytes.
#define IQS5XX_REL_Y 0x0014          // 2 bytes.
#define IQS5XX_ABS_X 0x0016          // 2 bytes.
#define IQS5XX_ABS_Y 0x0018          // 2 bytes.
#define IQS5XX_TOUCH_STRENGTH 0x001A // 2 bytes.
#define IQS5XX_TOUCH_AREA 0x001C

#define IQS5XX_BOTTOM_BETA 0x0637
#define IQS5XX_STATIONARY_THRESH 0x0672

#define IQS5XX_END_COMM_WINDOW 0xEEEE

#define IQS5XX_SYSTEM_CONTROL_0 0x0431
// System Control 0 bits.
#define IQS5XX_ACK_RESET BIT(7)
#define IQS5XX_AUTO_ATI BIT(5)
#define IQS5XX_ALP_RESEED BIT(4)
#define IQS5XX_RESEED BIT(3)

#define IQS5XX_SYSTEM_CONFIG_0 0x058E
// System Config 0 bits.
#define IQS5XX_MANUAL_CONTROL BIT(7)
#define IQS5XX_SETUP_COMPLETE BIT(6)
#define IQS5XX_WDT BIT(5)
#define IQS5XX_SW_INPUT_EVENT BIT(4)
#define IQS5XX_ALP_REATI BIT(3)
#define IQS5XX_REATI BIT(2)
#define IQS5XX_SW_INPUT_SELECT BIT(1)
#define IQS5XX_SW_INPUT BIT(0)

#define IQS5XX_SYSTEM_CONFIG_1 0x058F
// System Config 1 bits.
#define IQS5XX_EVENT_MODE BIT(0)
#define IQS5XX_GESTURE_EVENT BIT(1)
#define IQS5XX_TP_EVENT BIT(2)
#define IQS5XX_REATI_EVENT BIT(3)
#define IQS5XX_ALP_PROX_EVENT BIT(4)
#define IQS5XX_SNAP_EVENT BIT(5)
#define IQS5XX_TOUCH_EVENT BIT(6)
#define IQS5XX_PROX_EVENT BIT(7)

// Power-mode registers (report rates in ms, mode timeouts). Addresses are the
// IQS5xx-B000 / IQS550 datasheet-typical values and MUST be verified by read-back
// on this exact part before they are used for tuning (enable
// CONFIG_INPUT_AZOTEQ_IQS5XX_DUMP_POWER_REGS to log them at init). The driver
// currently leaves ALL of these at their power-on default; they are the main
// battery lever for the right/peripheral half. See
// docs/Brainstorming_Eyelash_Corne_Touchpad_Battery_Usage.md.
#define IQS5XX_ACTIVE_REPORT_RATE 0x057A      // 2 bytes, ms
#define IQS5XX_IDLE_TOUCH_REPORT_RATE 0x057C  // 2 bytes, ms
#define IQS5XX_IDLE_REPORT_RATE 0x057E        // 2 bytes, ms
#define IQS5XX_LP1_REPORT_RATE 0x0580         // 2 bytes, ms
#define IQS5XX_LP2_REPORT_RATE 0x0582         // 2 bytes, ms
#define IQS5XX_ACTIVE_MODE_TIMEOUT 0x0584     // 2 bytes
#define IQS5XX_IDLE_TOUCH_MODE_TIMEOUT 0x0586 // 2 bytes
#define IQS5XX_IDLE_MODE_TIMEOUT 0x0588       // 2 bytes
#define IQS5XX_LP1_MODE_TIMEOUT 0x058A        // 2 bytes

// Filter settings register.
#define IQS5XX_FILTER_SETTINGS 0x0632
// Filter settings bits.
#define IQS5XX_IIR_FILTER BIT(0)
#define IQS5XX_MAV_FILTER BIT(1)
#define IQS5XX_IIR_SELECT BIT(2)
#define IQS5XX_ALP_COUNT_FILTER BIT(3)

#define IQS5XX_SYSTEM_INFO_0 0x000F
// System Info 0 bits.
#define IQS5XX_SHOW_RESET BIT(7)
#define IQS5XX_ALP_REATI_OCCURRED BIT(6)
#define IQS5XX_ALP_ATI_ERROR BIT(5)
#define IQS5XX_REATI_OCCURRED BIT(4)
#define IQS5XX_ATI_ERROR BIT(3)

#define IQS5XX_SYSTEM_INFO_1 0x0010
// System Info 1 bits.
#define IQS5XX_SWITCH_STATE BIT(5)
#define IQS5XX_SNAP_TOGGLE BIT(4)
#define IQS5XX_RR_MISSED BIT(3)
#define IQS5XX_TOO_MANY_FINGERS BIT(2)
#define IQS5XX_PALM_DETECT BIT(1)
#define IQS5XX_TP_MOVEMENT BIT(0)

// These 2 registers have the same bit map.
// The first one configures the gestures,
// the second one reports gesture events at runtime.
#define IQS5XX_SINGLE_FINGER_GESTURES_CONF 0x06B7
#define IQS5XX_GESTURE_EVENTS_0 0x000D
// Single finger gesture identifiers.
#define IQS5XX_SINGLE_TAP BIT(0)
#define IQS5XX_PRESS_AND_HOLD BIT(1)
#define IQS5XX_SWIPE_LEFT BIT(2)
#define IQS5XX_SWIPE_RIGHT BIT(3)
#define IQS5XX_SWIPE_UP BIT(4)
#define IQS5XX_SWIPE_DOWN BIT(5)

// Time in ms, 2 registers wide.
// Hold time + tap time is used as
// a threshold for the press and
// hold gesture.
#define IQS5XX_HOLD_TIME 0x06BD
// TODO: Make hold time configurable with KConfig.

// Mouse button helpers.
#define LEFT_BUTTON_BIT BIT(0)
#define RIGHT_BUTTON_BIT BIT(1)
#define MIDDLE_BUTTON_BIT BIT(2)
#define LEFT_BUTTON_CODE INPUT_BTN_0
#define RIGHT_BUTTON_CODE INPUT_BTN_0 + 1
#define MIDDLE_BUTTON_CODE INPUT_BTN_0 + 2

// These 2 registers have the same bit map.
// The first one configures the gestures,
// the second one reports gesture events at runtime.
#define IQS5XX_MULTI_FINGER_GESTURES_CONF 0x06B8
#define IQS5XX_GESTURE_EVENTS_1 0x000E
// Multi finger gesture identifiers.
#define IQS5XX_TWO_FINGER_TAP BIT(0)
#define IQS5XX_SCROLL BIT(1)
#define IQS5XX_ZOOM BIT(2)

// Axes configuration.
#define IQS5XX_XY_CONFIG_0 0x0669
#define IQS5XX_FLIP_X BIT(0)
#define IQS5XX_FLIP_Y BIT(1)
#define IQS5XX_SWITCH_XY_AXIS BIT(2)

struct iqs5xx_config {
    struct i2c_dt_spec i2c;
    struct gpio_dt_spec rdy_gpio;
    struct gpio_dt_spec reset_gpio;

    // Gesture configuration.
    bool one_finger_tap;
    bool press_and_hold;
    bool two_finger_tap;
    bool zoom;            // enable on-chip two-finger zoom (pinch) gesture
    uint16_t zoom_div;    // accumulated zoom-delta units per emitted wheel step (larger = slower)
    bool three_finger_swipe;              // enable driver-side 3-finger swipe-up
    uint16_t three_finger_swipe_threshold; // accumulated units to trigger
    bool two_finger_double_tap;               // enable 2-finger double-tap -> Activities (Super)
    uint16_t two_finger_double_tap_window_ms; // max ms between the two taps
    uint16_t press_and_hold_time;

    // Scrolling configuration.
    bool scroll;
    bool natural_scroll_x;
    bool natural_scroll_y;

    // Scroll acceleration (velocity-lowered divisor). Defaults reproduce the old
    // linear feel at rest: eff_div == scroll_base_div when |rel| is 0.
    uint16_t scroll_base_div;
    uint16_t scroll_min_div;
    uint16_t scroll_accel_k;
    uint8_t scroll_accel_shift;
    uint8_t scroll_ema_shift;

    // Scroll inertia (fling): coast decaying wheel detents after a fast lift-off.
    bool inertia;
    uint16_t fling_min;       // min |vy_ema| at lift to start a coast
    uint16_t fling_stop;      // stop when |fling_vy| (Q8 detents/tick) drops below this
    uint16_t fling_decay_num; // per-tick velocity decay = num/den (e.g. 240/256)
    uint16_t fling_decay_den;
    uint16_t fling_tick_ms;   // coast timer period (ms)

    // Axes configuration.
    bool switch_xy;
    bool flip_x;
    bool flip_y;

    // Sensitivity. configuration.
    uint8_t bottom_beta;
    uint8_t stationary_threshold;
};

struct iqs5xx_data {
    const struct device *dev;
    struct gpio_callback rdy_cb;
    struct k_work work;
    struct k_work_delayable button_release_work;
    // TODO: Pack flags into a bitfield to save space.
    bool initialized;
    // Consecutive runtime I2C read failures; drives the deep-sleep-wake auto-recovery.
    uint8_t io_fail_count;
    // Flag to indicate if the button was pressed in a previous cycle.
    uint8_t buttons_pressed;
    bool active_hold;
    // Scroll accumulators.
    int16_t scroll_x_acc;
    int16_t scroll_y_acc;
    // Signed post-flip scroll-velocity EMA (sensor units / cycle). Feeds inertia
    // seeding; magnitude is not used for the accel divisor (that uses instantaneous
    // |rel| for immediate response).
    int16_t vx_ema;
    int16_t vy_ema;
    // Scroll inertia (fling) state. Touched only on the iqs5xx_workq thread, so the
    // RDY read work and the momentum timer never race on it (same single-thread queue).
    struct k_work_delayable momentum_work;
    bool scroll_active;  // edge latch: was a scroll active on the previous cycle
    bool fling_active;   // a coast is currently scheduled
    int32_t fling_vy;    // coast velocity, Q8 detents/tick, signed (coast direction)
    int32_t fling_acc_y; // Q8 detent accumulator toward the next whole wheel step
    // Zoom: button-5 modifier currently held while pinch-zoom is active.
    bool zoom_active;
    // Pinch-zoom delta accumulator (rel_x while ZOOM active) -> wheel steps.
    int16_t zoom_acc;
    // Three-finger swipe: accumulated vertical movement and one-shot latch.
    int16_t swipe3_acc_y;
    bool swipe3_latched;
    // Two-finger double-tap -> Activities: k_uptime (ms) of the last 2-finger tap; 0 = disarmed.
    int64_t last_two_finger_tap_ms;
    // Deferred single two-finger-tap right-click (Option 1): armed on the first 2-finger tap and
    // fired after the double-tap window if no second tap arrives, so a double-tap emits ONLY Super
    // (no mouse button held -- a held button makes GNOME ignore Super, so Activities won't open).
    struct k_work_delayable two_finger_tap_work;
};
