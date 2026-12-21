#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/ktime.h>

#define DRIVER_AUTHOR "gemini/freak07(Adapted for DT2S)"
#define DRIVER_DESCRIPTION "Bottom-Center DoubleTap2Sleep"
#define DRIVER_VERSION "1.0"

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESCRIPTION);
MODULE_VERSION(DRIVER_VERSION);
MODULE_LICENSE("GPL");

// Power button simulated press duration
#define PWRKEY_DUR         60

// Double tap time window in milliseconds
#define DT2S_TIMEOUT_MS    400

// Target touch zone for a 1272 x 2772 display
// Center is 636. We accept ~472 pixels wide in the middle (400 to 872)
#define DT2S_X_MIN         400
#define DT2S_X_MAX         872
// Bottom ~178 pixels of the screen (2772 - 178 = 2594)
#define DT2S_Y_MIN         2594

// 1 = enabled, 0 = disabled
static int dt2s_switch = 1; 

static int touch_x = 0, touch_y = 0;
static bool touch_x_called = false, touch_y_called = false;
static bool is_new_touch = true;
static u64 last_tap_time = 0;

static struct input_dev * dt2s_pwrdev;
static DEFINE_MUTEX(pwrkeyworklock);

/* PowerKey work func to safely sleep outside interrupt context */
static void dt2s_presspwr(struct work_struct *work) {
    if (!mutex_trylock(&pwrkeyworklock))
        return;
    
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
    schedule_work(&dt2s_presspwr_work);
}

/* Input Event Handler */
static void dt2s_input_event(struct input_handle *handle, unsigned int type,
                             unsigned int code, int value) {
    if (!dt2s_switch)
        return;

    // A tracking ID of -1 means the finger was lifted. Reset for the next tap.
    if (code == ABS_MT_TRACKING_ID) {
        if (value == -1) {
            is_new_touch = true;
            touch_x_called = false;
            touch_y_called = false;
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
        is_new_touch = false; // Lock out further evaluations while finger is dragging

        // Check if the tap is inside our bottom-center target zone
        if (touch_x >= DT2S_X_MIN && touch_x <= DT2S_X_MAX && touch_y >= DT2S_Y_MIN) {
            u64 current_time = ktime_to_ms(ktime_get());

            // Check if the time since the last valid tap is within the timeout
            if ((current_time - last_tap_time) <= DT2S_TIMEOUT_MS) {
                dt2s_pwrtrigger();
                last_tap_time = 0; // Reset to prevent triple-taps from triggering again
            } else {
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
    if (strstr(dev->name, "gdix_input_agent")) {
        return 0; // Connect to this device
    } else {
        return 1; // Ignore all other devices
    }
}

static int dt2s_input_connect(struct input_handler *handler,
                              struct input_dev *dev, const struct input_device_id *id) {
    struct input_handle *handle;
    int error;

    if (input_dev_filter(dev))
        return -ENODEV;

    handle = kzalloc(sizeof(struct input_handle), GFP_KERNEL);
    if (!handle)
        return -ENOMEM;

    handle->dev = dev;
    handle->handler = handler;
    handle->name = "dt2s_handle";

    error = input_register_handle(handle);
    error = input_open_device(handle);

    return 0;
}

static void dt2s_input_disconnect(struct input_handle *handle) {
    input_close_device(handle);
    input_unregister_handle(handle);
    kfree(handle);
}

static const struct input_device_id dt2s_ids[] = {
    { .driver_info = 1 },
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
    return count;
}
    
static struct kobj_attribute dt2s_attribute =
    __ATTR(dt2s, (S_IWUSR|S_IRUGO), dt2s_show, dt2s_dump);
    
static struct attribute *attrs[] = {
    &dt2s_attribute.attr,
    NULL,
};

static struct attribute_group attr_group = {
    .attrs = attrs,
};

static struct kobject *dt2s_kobj;

static int __init dt2s_init(void) {
    int rc = 0;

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
        pr_err("%s: Failed to register dt2s_input_handler\n", __func__);

    dt2s_kobj = kobject_create_and_add("dt2s", NULL);
    if (dt2s_kobj == NULL) {
        pr_warn("%s: dt2s_kobj failed\n", __func__);
    }

    rc = sysfs_create_group(dt2s_kobj, &attr_group);
    if (rc)
        pr_warn("%s: sysfs_create_group failed\n", __func__);

    return 0;

err_input_dev:
    input_free_device(dt2s_pwrdev);
    return rc;
}

static void __exit dt2s_exit(void) {
    kobject_del(dt2s_kobj);
    input_unregister_handler(&dt2s_input_handler);
    input_unregister_device(dt2s_pwrdev);
    input_free_device(dt2s_pwrdev);
}

module_init(dt2s_init);
module_exit(dt2s_exit);
