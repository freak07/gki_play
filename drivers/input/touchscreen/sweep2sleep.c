#define pr_fmt(fmt) "dt2s: " fmt

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/ktime.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <linux/math64.h>
#include <linux/sched/topapp.h>

#define DRIVER_AUTHOR "gemini/freak07(Adapted for DT2S)"
#define DRIVER_DESCRIPTION "Bottom-Center DoubleTap2Sleep & SwipeBoost"
#define DRIVER_VERSION "1.4-debug"

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESCRIPTION);
MODULE_VERSION(DRIVER_VERSION);
MODULE_LICENSE("GPL");

// Power button simulated press duration
#define PWRKEY_DUR         60

// Double tap time window in milliseconds
#define DT2S_TIMEOUT_MS    400

// Screen resolution in pixels
#define DT2S_SCREEN_W      1272
#define DT2S_SCREEN_H      2772

// Target touch zone in SCREEN PIXELS for a 1272 x 2772 display
// Center is 636. We accept ~472 pixels wide in the middle (400 to 872)
#define DT2S_X_MIN         400
#define DT2S_X_MAX         872
// Bottom ~178 pixels of the screen (2772 - 178 = 2594)
#define DT2S_Y_MIN         2594

/*
 * The touchscreen may report at a higher resolution than the display
 * (this Goodix panel uses resolution_boost = 16, so X max = 20351).
 * These hold the zone in touch units and are computed in connect()
 * from the device's reported range. Defaults assume 1:1.
 */
static int zone_x_min = DT2S_X_MIN;
static int zone_x_max = DT2S_X_MAX;
static int zone_y_min = DT2S_Y_MIN;

/*
 * Touch range (max + 1) of the matched device, used to convert touch units
 * to screen pixels for the swipe thresholds. Defaults assume 1:1.
 */
static int touch_w = DT2S_SCREEN_W;
static int touch_h = DT2S_SCREEN_H;

/* Swipe boost thresholds, in screen pixels and ms */
#define SWIPE_TAP_MAX_DIST_SQ   900             /* < ~30 px drift */
#define SWIPE_TAP_MAX_MS        200
#define SWIPE_STRONG_V_SQ       6250000ULL      /* >= 2500 px/s */
#define SWIPE_MIDDLE_V_SQ       1000000ULL      /* >= 1000 px/s */

/* Boost durations in ms */
#define SWIPE_TAP_BOOST_MS      250
#define SWIPE_LIGHT_BOOST_MS    1750
#define SWIPE_MIDDLE_BOOST_MS   2000
#define SWIPE_STRONG_BOOST_MS   2800

// 1 = report swipes/taps to the scheduler, 0 = disabled (independent of dt2s)
static int swipe_boost_switch = 1;

// Name (or part of the name) of the touchscreen input device
#define DT2S_TS_NAME       "gdix_input_agent"

// 1 = enabled, 0 = disabled
static int dt2s_switch = 1;

/*
 * Debug level:
 *   0 = off
 *   1 = device matching, tap evaluation, power key (default)
 *   2 = also every raw input event from the touchscreen (very noisy)
 * Change at runtime: echo 2 > /sys/dt2s/dt2s_debug
 */
static int dt2s_debug = 1;

#define dt2s_dbg(lvl, fmt, ...)                         \
    do {                                                \
        if (dt2s_debug >= (lvl))                        \
            pr_info(fmt, ##__VA_ARGS__);                \
    } while (0)

static int touch_x = 0, touch_y = 0;
static bool touch_x_called = false, touch_y_called = false;
static bool is_new_touch = true;
static u64 last_tap_time = 0;

/* Swipe tracking */
static int start_x = 0, start_y = 0;
static u64 start_time = 0;

static struct input_dev *dt2s_pwrdev;
static DEFINE_MUTEX(pwrkeyworklock);

/* PowerKey work func to safely sleep outside interrupt context */
static void dt2s_presspwr(struct work_struct *work) {
    if (!mutex_trylock(&pwrkeyworklock)) {
        dt2s_dbg(1, "presspwr: already running, skipped\n");
        return;
    }

    dt2s_dbg(1, "presspwr: sending KEY_POWER down/up\n");

    input_event(dt2s_pwrdev, EV_KEY, KEY_POWER, 1);
    input_event(dt2s_pwrdev, EV_SYN, 0, 0);
    msleep(PWRKEY_DUR);

    input_event(dt2s_pwrdev, EV_KEY, KEY_POWER, 0);
    input_event(dt2s_pwrdev, EV_SYN, 0, 0);
    msleep(PWRKEY_DUR);

    mutex_unlock(&pwrkeyworklock);
}
static DECLARE_WORK(dt2s_presspwr_work, dt2s_presspwr);

/* PowerKey trigger */
static void dt2s_pwrtrigger(void) {
    if (!schedule_work(&dt2s_presspwr_work))
        dt2s_dbg(1, "pwrtrigger: work already queued\n");
}

/*
 * Finger lifted: classify the touch as tap or light/medium/strong swipe
 * from distance and speed, and tell the scheduler.
 */
static void dt2s_report_swipe(void) {
    u64 dt = ktime_to_ms(ktime_get()) - start_time;
    s64 dx, dy;
    u64 dist_sq, v_sq;

    if (!dt)
        return;

    // Touch units -> screen pixels (the panel may report e.g. 16x)
    dx = div_s64((s64)(touch_x - start_x) * DT2S_SCREEN_W, touch_w);
    dy = div_s64((s64)(touch_y - start_y) * DT2S_SCREEN_H, touch_h);
    dist_sq = (u64)(dx * dx) + (u64)(dy * dy);

    if (dist_sq < SWIPE_TAP_MAX_DIST_SQ) {
        if (dt < SWIPE_TAP_MAX_MS) {
            dt2s_dbg(1, "swipe: TAP (dt=%llu ms, dist_sq=%llu)\n", dt, dist_sq);
            sched_set_swipe_state(SWIPE_TAP, SWIPE_TAP_BOOST_MS);
        }
        return; // long press: no boost
    }

    // Velocity squared, (px/s)^2
    v_sq = div64_u64(1000000ULL * dist_sq, dt * dt);

    if (v_sq >= SWIPE_STRONG_V_SQ) {
        dt2s_dbg(1, "swipe: STRONG (dt=%llu ms, dist_sq=%llu, v_sq=%llu)\n", dt, dist_sq, v_sq);
        sched_set_swipe_state(SWIPE_STRONG, SWIPE_STRONG_BOOST_MS);
    } else if (v_sq >= SWIPE_MIDDLE_V_SQ) {
        dt2s_dbg(1, "swipe: MEDIUM (dt=%llu ms, dist_sq=%llu, v_sq=%llu)\n", dt, dist_sq, v_sq);
        sched_set_swipe_state(SWIPE_MIDDLE, SWIPE_MIDDLE_BOOST_MS);
    } else {
        dt2s_dbg(1, "swipe: LIGHT (dt=%llu ms, dist_sq=%llu, v_sq=%llu)\n", dt, dist_sq, v_sq);
        sched_set_swipe_state(SWIPE_LIGHT, SWIPE_LIGHT_BOOST_MS);
    }
}

/* Input Event Handler */
static void dt2s_input_event(struct input_handle *handle, unsigned int type,
                             unsigned int code, int value) {
    if (dt2s_debug >= 2)
        pr_info("ev: type=%u code=%u value=%d\n", type, code, value);

    if (!dt2s_switch && !swipe_boost_switch)
        return;

    // Only absolute (touch position) events matter here
    if (type != EV_ABS)
        return;

    // A tracking ID of -1 means the finger was lifted. Reset for the next tap.
    if (code == ABS_MT_TRACKING_ID) {
        if (value == -1) {
            dt2s_dbg(2, "finger up\n");
            if (swipe_boost_switch && !is_new_touch && start_time)
                dt2s_report_swipe();
            is_new_touch = true;
            touch_x_called = false;
            touch_y_called = false;
        } else {
            dt2s_dbg(2, "finger down, tracking id=%d\n", value);
        }
        return;
    }

    if (code == ABS_MT_POSITION_X) {
        touch_x = value;
        touch_x_called = true;
    }

    if (code == ABS_MT_POSITION_Y) {
        touch_y = value;
        touch_y_called = true;
    }

    // Evaluate the tap only once when a new touch begins and we have both coordinates
    if (is_new_touch && touch_x_called && touch_y_called) {
        bool in_zone = touch_x >= zone_x_min && touch_x <= zone_x_max &&
                       touch_y >= zone_y_min;

        is_new_touch = false; // Lock out further evaluations while finger is dragging

        /* Record starting point for the swipe calculation */
        start_x = touch_x;
        start_y = touch_y;
        start_time = ktime_to_ms(ktime_get());

        if (!dt2s_switch)
            return;

        dt2s_dbg(1, "touch start x=%d y=%d (zone x=%d..%d, y>=%d) -> %s\n",
                 touch_x, touch_y, zone_x_min, zone_x_max, zone_y_min,
                 in_zone ? "IN ZONE" : "outside");

        if (in_zone) {
            u64 current_time = ktime_to_ms(ktime_get());
            u64 delta = current_time - last_tap_time;

            if (last_tap_time && delta <= DT2S_TIMEOUT_MS) {
                dt2s_dbg(1, "second tap after %llu ms -> DOUBLE TAP, triggering power key\n",
                         delta);
                dt2s_pwrtrigger();
                last_tap_time = 0; // Reset to prevent triple-taps from triggering again
            } else {
                if (last_tap_time)
                    dt2s_dbg(1, "tap too slow (%llu ms > %d ms), counting as first tap\n",
                             delta, DT2S_TIMEOUT_MS);
                else
                    dt2s_dbg(1, "first tap recorded\n");
                last_tap_time = current_time; // Record first tap time
            }
        } else {
            // If they tapped outside the zone, invalidate any pending double tap
            last_tap_time = 0;
        }
    }
}

/* Filter for your specific device */
static int input_dev_filter(struct input_dev *dev) {
    if (dev->name && strstr(dev->name, DT2S_TS_NAME))
        return 0; // Connect to this device
    return 1;     // Ignore all other devices
}

static int dt2s_input_connect(struct input_handler *handler,
                              struct input_dev *dev, const struct input_device_id *id) {
    struct input_handle *handle;
    int error;

    dt2s_dbg(1, "connect: checking device '%s' (phys=%s)\n",
             dev->name ? dev->name : "(null)",
             dev->phys ? dev->phys : "(null)");

    if (input_dev_filter(dev))
        return -ENODEV;

    pr_info("connect: MATCHED '%s', ABS_MT_POSITION_X max=%d, ABS_MT_POSITION_Y max=%d\n",
            dev->name,
            input_abs_get_max(dev, ABS_MT_POSITION_X),
            input_abs_get_max(dev, ABS_MT_POSITION_Y));

    {
        int xmax = input_abs_get_max(dev, ABS_MT_POSITION_X);
        int ymax = input_abs_get_max(dev, ABS_MT_POSITION_Y);

        // Scale the pixel zone to the touch range (e.g. 20352 / 1272 = 16x)
        if (xmax > 0 && ymax > 0) {
            zone_x_min = (int)((s64)DT2S_X_MIN * (xmax + 1) / DT2S_SCREEN_W);
            zone_x_max = (int)((s64)DT2S_X_MAX * (xmax + 1) / DT2S_SCREEN_W);
            zone_y_min = (int)((s64)DT2S_Y_MIN * (ymax + 1) / DT2S_SCREEN_H);
            touch_w = xmax + 1;
            touch_h = ymax + 1;
        }
        pr_info("connect: zone in touch units x=%d..%d, y>=%d\n",
                zone_x_min, zone_x_max, zone_y_min);
    }

    if (!test_bit(EV_ABS, dev->evbit) ||
        !test_bit(ABS_MT_POSITION_X, dev->absbit) ||
        !test_bit(ABS_MT_TRACKING_ID, dev->absbit))
        pr_warn("connect: '%s' does not report ABS_MT_POSITION_X / ABS_MT_TRACKING_ID\n",
                dev->name);

    handle = kzalloc(sizeof(struct input_handle), GFP_KERNEL);
    if (!handle)
        return -ENOMEM;

    handle->dev = dev;
    handle->handler = handler;
    handle->name = "dt2s_handle";

    error = input_register_handle(handle);
    if (error) {
        pr_err("connect: input_register_handle failed: %d\n", error);
        goto err_free;
    }

    error = input_open_device(handle);
    if (error) {
        pr_err("connect: input_open_device failed: %d\n", error);
        goto err_unregister;
    }

    pr_info("connect: now listening to '%s'\n", dev->name);
    return 0;

err_unregister:
    input_unregister_handle(handle);
err_free:
    kfree(handle);
    return error;
}

static void dt2s_input_disconnect(struct input_handle *handle) {
    pr_info("disconnect: '%s'\n", handle->dev->name);
    input_close_device(handle);
    input_unregister_handle(handle);
    kfree(handle);
}

/*
 * Newer kernels stop scanning this table at the first entry with
 * .flags == 0, so an entry with only .driver_info set matches nothing.
 * Match any device that reports multitouch X/Y positions instead.
 */
static const struct input_device_id dt2s_ids[] = {
    {
        .flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_ABSBIT,
        .evbit = { BIT_MASK(EV_ABS) },
        .absbit = { [BIT_WORD(ABS_MT_POSITION_X)] =
                    BIT_MASK(ABS_MT_POSITION_X) | BIT_MASK(ABS_MT_POSITION_Y) },
    },
    { },
};

static struct input_handler dt2s_input_handler = {
    .event      = dt2s_input_event,
    .connect    = dt2s_input_connect,
    .disconnect = dt2s_input_disconnect,
    .name       = "dt2s_inputreq",
    .id_table   = dt2s_ids,
};

/* SysFS nodes to allow toggling it on/off via kernel managers (e.g. EXKM) */
static ssize_t dt2s_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf) {
    return snprintf(buf, PAGE_SIZE, "%d\n", dt2s_switch);
}

static ssize_t dt2s_dump(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count) {
    int ret;
    unsigned long input;

    ret = kstrtoul(buf, 0, &input);
    if (ret < 0) return ret;

    dt2s_switch = (input > 0) ? 1 : 0;
    pr_info("dt2s switch set to %d\n", dt2s_switch);
    return count;
}

static ssize_t dt2s_debug_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf) {
    return snprintf(buf, PAGE_SIZE, "%d\n", dt2s_debug);
}

static ssize_t dt2s_debug_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count) {
    int ret, input;

    ret = kstrtoint(buf, 0, &input);
    if (ret < 0) return ret;

    dt2s_debug = input;
    pr_info("debug level set to %d\n", dt2s_debug);
    return count;
}

static ssize_t swipe_boost_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf) {
    return snprintf(buf, PAGE_SIZE, "%d\n", swipe_boost_switch);
}

static ssize_t swipe_boost_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count) {
    int ret;
    unsigned long input;

    ret = kstrtoul(buf, 0, &input);
    if (ret < 0) return ret;

    swipe_boost_switch = (input > 0) ? 1 : 0;
    pr_info("swipe boost switch set to %d\n", swipe_boost_switch);
    return count;
}

static struct kobj_attribute dt2s_attribute =
    __ATTR(dt2s, (S_IWUSR|S_IRUGO), dt2s_show, dt2s_dump);

static struct kobj_attribute dt2s_debug_attribute =
    __ATTR(dt2s_debug, (S_IWUSR|S_IRUGO), dt2s_debug_show, dt2s_debug_store);

static struct kobj_attribute swipe_boost_attribute =
    __ATTR(swipe_boost, (S_IWUSR|S_IRUGO), swipe_boost_show, swipe_boost_store);

static struct attribute *attrs[] = {
    &dt2s_attribute.attr,
    &dt2s_debug_attribute.attr,
    &swipe_boost_attribute.attr,
    NULL,
};

static struct attribute_group attr_group = {
    .attrs = attrs,
};

static struct kobject *dt2s_kobj;

static int __init dt2s_init(void) {
    int rc = 0;

    pr_info("init: version %s, looking for touchscreen '%s'\n",
            DRIVER_VERSION, DT2S_TS_NAME);

    dt2s_pwrdev = input_allocate_device();
    if (!dt2s_pwrdev) {
        pr_err("Failed to allocate dt2s_pwrdev\n");
        return -ENOMEM;
    }

    input_set_capability(dt2s_pwrdev, EV_KEY, KEY_POWER);
    dt2s_pwrdev->name = "dt2s_pwrkey";
    dt2s_pwrdev->phys = "dt2s_pwrkey/input0";

    rc = input_register_device(dt2s_pwrdev);
    if (rc) {
        pr_err("%s: input_register_device err=%d\n", __func__, rc);
        goto err_input_dev;
    }

    rc = input_register_handler(&dt2s_input_handler);
    if (rc)
        pr_err("%s: Failed to register dt2s_input_handler: %d\n", __func__, rc);
    else
        pr_info("init: input handler registered, waiting for devices\n");

    dt2s_kobj = kobject_create_and_add("dt2s", NULL);
    if (dt2s_kobj == NULL) {
        pr_warn("%s: dt2s_kobj failed\n", __func__);
    } else {
        rc = sysfs_create_group(dt2s_kobj, &attr_group);
        if (rc)
            pr_warn("%s: sysfs_create_group failed: %d\n", __func__, rc);
        else
            pr_info("init: sysfs nodes at /sys/dt2s/\n");
    }

    return 0;

err_input_dev:
    input_free_device(dt2s_pwrdev);
    return rc;
}

static void __exit dt2s_exit(void) {
    input_unregister_handler(&dt2s_input_handler);
    cancel_work_sync(&dt2s_presspwr_work);
    input_unregister_device(dt2s_pwrdev); // also frees the device
    if (dt2s_kobj)
        kobject_put(dt2s_kobj);
}

module_init(dt2s_init);
module_exit(dt2s_exit);
