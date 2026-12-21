// SPDX-License-Identifier: GPL-2.0
/*
 * Metalio E-Ink4-Plus dual-channel (cool/warm) frontlight driver
 *
 * Two PWM channels drive the YX6016N EN/PWM inputs on GPIO6 (cool) and
 * GPIO7 (warm).  The mixing and brightness formulas match the ESP-IDF
 * implementation, including the 10% full-scale duty cap.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/kstrtox.h>
#include <linux/leds.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#define FL_DUTY_MAX			1023
#define FL_DUTY_SCALE			1024
#define FL_RAMP_STEP_MS			5
#define FL_RAMP_STEP			1

enum frontlight_cct {
	FL_CCT_WARM = 0,
	FL_CCT_COOL,
	FL_CCT_BOTH,
	FL_CCT_OFF,
};

struct metalio_frontlight {
	struct led_classdev cdev;
	struct pwm_device *cool_pwm;
	struct pwm_device *warm_pwm;
	struct pwm_state cool_state;
	struct pwm_state warm_state;
	struct mutex lock;
	struct delayed_work ramp_work;
	unsigned int max_duty_percent;
	unsigned int brightness;
	unsigned int target_brightness;
	unsigned int warmth;
	enum frontlight_cct cct;
	bool deferred;
	bool removing;
	int step;
	unsigned int cool_duty_units;
	unsigned int warm_duty_units;
};

static const char *const cct_names[] = {
	[FL_CCT_WARM] = "warm",
	[FL_CCT_COOL] = "cool",
	[FL_CCT_BOTH] = "both",
	[FL_CCT_OFF] = "off",
};

static int fl_apply_locked(struct metalio_frontlight *fl)
{
	unsigned int base = 0, cool_mix = 0, warm_mix = 0;
	unsigned int cool_duty = 0, warm_duty = 0;
	bool cool_on = false, warm_on = false;
	int ret, err = 0;

	if (!fl->deferred) {
		base = (FL_DUTY_MAX * fl->brightness * fl->max_duty_percent) /
		       10000;
		cool_mix = min(100U, 2U * (100U - fl->warmth));
		warm_mix = min(100U, 2U * fl->warmth);
		cool_on = fl->cct == FL_CCT_COOL || fl->cct == FL_CCT_BOTH;
		warm_on = fl->cct == FL_CCT_WARM || fl->cct == FL_CCT_BOTH;
		if (cool_on)
			cool_duty = base * cool_mix / 100;
		if (warm_on)
			warm_duty = base * warm_mix / 100;
	}

	fl->cool_duty_units = cool_duty;
	fl->warm_duty_units = warm_duty;

	fl->cool_state.duty_cycle = cool_duty ?
		mul_u64_u64_div_u64(fl->cool_state.period, cool_duty,
				    FL_DUTY_SCALE) : 0;
	fl->cool_state.enabled = cool_duty > 0;
	ret = pwm_apply_might_sleep(fl->cool_pwm, &fl->cool_state);
	if (ret)
		err = ret;

	fl->warm_state.duty_cycle = warm_duty ?
		mul_u64_u64_div_u64(fl->warm_state.period, warm_duty,
				    FL_DUTY_SCALE) : 0;
	fl->warm_state.enabled = warm_duty > 0;
	ret = pwm_apply_might_sleep(fl->warm_pwm, &fl->warm_state);
	if (ret && !err)
		err = ret;

	return err;
}

static void fl_ramp_work(struct work_struct *work)
{
	struct metalio_frontlight *fl =
		container_of(work, struct metalio_frontlight, ramp_work.work);
	bool more = false;

	mutex_lock(&fl->lock);
	if (!fl->removing && fl->brightness != fl->target_brightness) {
		int next = (int)fl->brightness + fl->step;

		if (next < 0)
			next = 0;
		else if (next > 100)
			next = 100;
		fl->brightness = next;
		fl_apply_locked(fl);
		more = fl->brightness != fl->target_brightness;
	}
	mutex_unlock(&fl->lock);

	if (more)
		schedule_delayed_work(&fl->ramp_work,
				      msecs_to_jiffies(FL_RAMP_STEP_MS));
}

static int fl_set_brightness(struct led_classdev *cdev,
			     enum led_brightness value)
{
	struct metalio_frontlight *fl =
		container_of(cdev, struct metalio_frontlight, cdev);
	unsigned int target = min_t(unsigned int, value, 100);
	bool schedule = false;
	bool cancel = false;

	mutex_lock(&fl->lock);
	if (fl->removing) {
		mutex_unlock(&fl->lock);
		return 0;
	}
	if (target != fl->target_brightness) {
		fl->target_brightness = target;
		fl->step = target > fl->brightness ? FL_RAMP_STEP : -FL_RAMP_STEP;
		if (target == fl->brightness)
			cancel = true;
		else
			schedule = true;
	} else if (target == fl->brightness) {
		cancel = true;
	}
	mutex_unlock(&fl->lock);

	if (schedule)
		mod_delayed_work(system_wq, &fl->ramp_work, 0);
	else if (cancel)
		cancel_delayed_work(&fl->ramp_work);

	return 0;
}

static ssize_t warmth_show(struct device *dev,
			   struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct metalio_frontlight *fl =
		container_of(cdev, struct metalio_frontlight, cdev);
	unsigned int warmth;

	mutex_lock(&fl->lock);
	warmth = fl->warmth;
	mutex_unlock(&fl->lock);

	return sysfs_emit(buf, "%u\n", warmth);
}

static ssize_t warmth_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct metalio_frontlight *fl =
		container_of(cdev, struct metalio_frontlight, cdev);
	unsigned int warmth;
	int ret;

	ret = kstrtouint(buf, 0, &warmth);
	if (ret)
		return ret;
	if (warmth > 100)
		return -EINVAL;

	mutex_lock(&fl->lock);
	fl->warmth = warmth;
	fl->cct = warmth == 0 ? FL_CCT_COOL :
		  warmth == 100 ? FL_CCT_WARM : FL_CCT_BOTH;
	ret = fl_apply_locked(fl);
	mutex_unlock(&fl->lock);

	return ret ?: count;
}
static DEVICE_ATTR_RW(warmth);

static ssize_t cct_show(struct device *dev,
			struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct metalio_frontlight *fl =
		container_of(cdev, struct metalio_frontlight, cdev);
	enum frontlight_cct cct;

	mutex_lock(&fl->lock);
	cct = fl->cct;
	mutex_unlock(&fl->lock);

	return sysfs_emit(buf, "%s\n", cct_names[cct]);
}

static ssize_t cct_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct metalio_frontlight *fl =
		container_of(cdev, struct metalio_frontlight, cdev);
	enum frontlight_cct cct;
	int ret;

	if (sysfs_streq(buf, "warm"))
		cct = FL_CCT_WARM;
	else if (sysfs_streq(buf, "cool"))
		cct = FL_CCT_COOL;
	else if (sysfs_streq(buf, "both"))
		cct = FL_CCT_BOTH;
	else if (sysfs_streq(buf, "off"))
		cct = FL_CCT_OFF;
	else
		return -EINVAL;

	mutex_lock(&fl->lock);
	fl->cct = cct;
	if (cct == FL_CCT_COOL)
		fl->warmth = 0;
	else if (cct == FL_CCT_WARM)
		fl->warmth = 100;
	else if (cct == FL_CCT_BOTH)
		fl->warmth = 50;
	ret = fl_apply_locked(fl);
	mutex_unlock(&fl->lock);

	return ret ?: count;
}
static DEVICE_ATTR_RW(cct);

static ssize_t deferred_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct metalio_frontlight *fl =
		container_of(cdev, struct metalio_frontlight, cdev);
	bool deferred;

	mutex_lock(&fl->lock);
	deferred = fl->deferred;
	mutex_unlock(&fl->lock);

	return sysfs_emit(buf, "%d\n", deferred);
}

static ssize_t deferred_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct metalio_frontlight *fl =
		container_of(cdev, struct metalio_frontlight, cdev);
	bool deferred;
	int ret;

	ret = kstrtobool(buf, &deferred);
	if (ret)
		return ret;

	mutex_lock(&fl->lock);
	fl->deferred = deferred;
	ret = fl_apply_locked(fl);
	mutex_unlock(&fl->lock);

	return ret ?: count;
}
static DEVICE_ATTR_RW(deferred);

static ssize_t actual_cool_duty_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct metalio_frontlight *fl =
		container_of(cdev, struct metalio_frontlight, cdev);
	unsigned int duty;

	mutex_lock(&fl->lock);
	duty = fl->cool_duty_units;
	mutex_unlock(&fl->lock);

	return sysfs_emit(buf, "%u\n", duty);
}
static DEVICE_ATTR_RO(actual_cool_duty);

static ssize_t actual_warm_duty_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct metalio_frontlight *fl =
		container_of(cdev, struct metalio_frontlight, cdev);
	unsigned int duty;

	mutex_lock(&fl->lock);
	duty = fl->warm_duty_units;
	mutex_unlock(&fl->lock);

	return sysfs_emit(buf, "%u\n", duty);
}
static DEVICE_ATTR_RO(actual_warm_duty);

static struct attribute *frontlight_attrs[] = {
	&dev_attr_warmth.attr,
	&dev_attr_cct.attr,
	&dev_attr_deferred.attr,
	&dev_attr_actual_cool_duty.attr,
	&dev_attr_actual_warm_duty.attr,
	NULL,
};

static const struct attribute_group frontlight_group = {
	.attrs = frontlight_attrs,
};

static const struct attribute_group *frontlight_groups[] = {
	&frontlight_group,
	NULL,
};

static int metalio_frontlight_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct metalio_frontlight *fl;
	u32 val;
	int ret;

	fl = devm_kzalloc(dev, sizeof(*fl), GFP_KERNEL);
	if (!fl)
		return -ENOMEM;

	fl->cool_pwm = devm_pwm_get(dev, "cool");
	if (IS_ERR(fl->cool_pwm))
		return dev_err_probe(dev, PTR_ERR(fl->cool_pwm),
				     "failed to get cool PWM\n");

	fl->warm_pwm = devm_pwm_get(dev, "warm");
	if (IS_ERR(fl->warm_pwm))
		return dev_err_probe(dev, PTR_ERR(fl->warm_pwm),
				     "failed to get warm PWM\n");

	pwm_init_state(fl->cool_pwm, &fl->cool_state);
	pwm_init_state(fl->warm_pwm, &fl->warm_state);
	fl->cool_state.enabled = false;
	fl->cool_state.duty_cycle = 0;
	fl->warm_state.enabled = false;
	fl->warm_state.duty_cycle = 0;

	mutex_init(&fl->lock);
	INIT_DELAYED_WORK(&fl->ramp_work, fl_ramp_work);

	fl->max_duty_percent = 10;
	if (!device_property_read_u32(dev, "max-duty-percent", &val))
		fl->max_duty_percent = clamp(val, 1U, 100U);

	fl->warmth = 50;
	if (!device_property_read_u32(dev, "default-warmth", &val))
		fl->warmth = min_t(u32, val, 100);

	fl->target_brightness = 40;
	if (!device_property_read_u32(dev, "default-brightness", &val))
		fl->target_brightness = min_t(u32, val, 100);
	fl->brightness = fl->target_brightness;
	fl->cct = FL_CCT_OFF;

	fl->cdev.name = "frontlight";
	fl->cdev.max_brightness = 100;
	fl->cdev.brightness = fl->target_brightness;
	fl->cdev.brightness_set_blocking = fl_set_brightness;
	fl->cdev.groups = frontlight_groups;

	mutex_lock(&fl->lock);
	ret = fl_apply_locked(fl);
	mutex_unlock(&fl->lock);
	if (ret)
		return dev_err_probe(dev, ret, "failed to apply initial state\n");

	ret = devm_led_classdev_register(dev, &fl->cdev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register frontlight LED\n");

	platform_set_drvdata(pdev, fl);
	dev_info(dev, "frontlight registered (brightness=%u warmth=%u)\n",
		 fl->target_brightness, fl->warmth);

	return 0;
}

static void metalio_frontlight_remove(struct platform_device *pdev)
{
	struct metalio_frontlight *fl = platform_get_drvdata(pdev);

	mutex_lock(&fl->lock);
	fl->removing = true;
	fl->deferred = true;
	mutex_unlock(&fl->lock);
	cancel_delayed_work_sync(&fl->ramp_work);

	mutex_lock(&fl->lock);
	fl_apply_locked(fl);
	mutex_unlock(&fl->lock);
}

static const struct of_device_id metalio_frontlight_of_match[] = {
	{ .compatible = "metalio,frontlight" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, metalio_frontlight_of_match);

static struct platform_driver metalio_frontlight_driver = {
	.probe = metalio_frontlight_probe,
	.remove = metalio_frontlight_remove,
	.driver = {
		.name = "metalio-frontlight",
		.of_match_table = metalio_frontlight_of_match,
	},
};
module_platform_driver(metalio_frontlight_driver);

MODULE_DESCRIPTION("Metalio E-Ink4-Plus cool/warm frontlight driver");
MODULE_LICENSE("GPL");
