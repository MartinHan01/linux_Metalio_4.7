// SPDX-License-Identifier: GPL-2.0
/*
 * Simple character device sample for Metalio 4.7.
 *
 * Demonstrates:
 *   - dynamic major/minor allocation with alloc_chrdev_region()
 *   - registering file_operations with cdev_init()/cdev_add()
 *   - creating /dev/chardev with class_create()/device_create()
 *   - moving data between user and kernel space
 *
 * The device stores the last write in a 128-byte buffer, and a read
 * returns that same buffer.  Before the first write the buffer holds the
 * default string "chardev driver", so the sample works with plain shell
 * commands:
 *
 *     cat /dev/chardev
 *     echo hello > /dev/chardev
 *     cat /dev/chardev        # prints "hello"
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#define DEV_NAME	"chardev"
#define DEV_CNT		1
#define BUFF_SIZE	128

/* Buffer shared by all opens of the device (single instance sample). */
static char vbuf[BUFF_SIZE];
static const char demo_data[] = "chardev driver";

static dev_t devno;
static struct cdev chr_dev;
static struct class *chr_class;
static struct device *chr_device;

static int chr_dev_open(struct inode *inode, struct file *filp)
{
	filp->private_data = vbuf;
	pr_info("chardev: open (minor=%u)\n", iminor(inode));
	return 0;
}

static int chr_dev_release(struct inode *inode, struct file *filp)
{
	pr_info("chardev: release\n");
	return 0;
}

static ssize_t chr_dev_write(struct file *filp, const char __user *buf,
			     size_t count, loff_t *ppos)
{
	char *kbuf = filp->private_data;
	size_t n = min_t(size_t, count, BUFF_SIZE - 1);

	if (n && copy_from_user(kbuf, buf, n))
		return -EFAULT;

	/* Keep the buffer NUL terminated so it is safe to print. */
	kbuf[n] = '\0';
	pr_info("chardev: write %zu byte(s): %s\n", n, kbuf);

	return n;
}

static ssize_t chr_dev_read(struct file *filp, char __user *buf,
			    size_t count, loff_t *ppos)
{
	char *kbuf = filp->private_data;

	/* Return whatever the last write stored (default before any write). */
	return simple_read_from_buffer(buf, count, ppos, kbuf,
				       strnlen(kbuf, BUFF_SIZE));
}

static const struct file_operations chr_dev_fops = {
	.owner		= THIS_MODULE,
	.open		= chr_dev_open,
	.release	= chr_dev_release,
	.read		= chr_dev_read,
	.write		= chr_dev_write,
	.llseek		= default_llseek,
};

static int __init chrdev_init(void)
{
	int ret;

	pr_info("chardev: init\n");

	/* Initial contents returned before the first write. */
	strscpy(vbuf, demo_data, BUFF_SIZE);

	/* Let the kernel pick a major number for us. */
	ret = alloc_chrdev_region(&devno, 0, DEV_CNT, DEV_NAME);
	if (ret) {
		pr_err("chardev: alloc_chrdev_region() failed: %d\n", ret);
		return ret;
	}

	/* cdev_init() memsets the structure, so set owner afterwards. */
	cdev_init(&chr_dev, &chr_dev_fops);
	chr_dev.owner = THIS_MODULE;

	ret = cdev_add(&chr_dev, devno, DEV_CNT);
	if (ret) {
		pr_err("chardev: cdev_add() failed: %d\n", ret);
		goto err_region;
	}

	chr_class = class_create(DEV_NAME);
	if (IS_ERR(chr_class)) {
		ret = PTR_ERR(chr_class);
		pr_err("chardev: class_create() failed: %d\n", ret);
		goto err_cdev;
	}

	chr_device = device_create(chr_class, NULL, devno, NULL, DEV_NAME);
	if (IS_ERR(chr_device)) {
		ret = PTR_ERR(chr_device);
		pr_err("chardev: device_create() failed: %d\n", ret);
		goto err_class;
	}

	pr_info("chardev: major=%d minor=%d, /dev/%s ready\n",
		MAJOR(devno), MINOR(devno), DEV_NAME);

	return 0;

err_class:
	class_destroy(chr_class);
err_cdev:
	cdev_del(&chr_dev);
err_region:
	unregister_chrdev_region(devno, DEV_CNT);
	return ret;
}

static void __exit chrdev_exit(void)
{
	pr_info("chardev: exit\n");

	device_destroy(chr_class, devno);
	class_destroy(chr_class);
	cdev_del(&chr_dev);
	unregister_chrdev_region(devno, DEV_CNT);
}

module_init(chrdev_init);
module_exit(chrdev_exit);

MODULE_AUTHOR("Metalio");
MODULE_DESCRIPTION("Simple character device sample");
MODULE_LICENSE("GPL");
