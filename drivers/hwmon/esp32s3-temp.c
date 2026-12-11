// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-S3 chip temperature, read for us by the firmware on the other core:
 * the WiFi calibration uses the same sensor and only ESP-IDF knows when it
 * is free.
 */

#include <linux/delay.h>
#include <linux/esp32-ipc-api.h>
#include <linux/hwmon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

enum {
	ESP32_IPC_TEMP_IDLE,
	ESP32_IPC_TEMP_DONE,
	ESP32_IPC_TEMP_ERROR,
};

struct esp32_ipc_temp_cmd {
	u32 state;
	s32 millicelsius;
};

struct esp32s3_temp {
	void *ipc;
	u32 ipc_addr;
	struct mutex lock;	/* one request at a time */
	struct esp32_ipc_temp_cmd *cmd;
};

static int esp32s3_temp_read(struct device *dev, enum hwmon_sensor_types type,
			     u32 attr, int channel, long *val)
{
	struct esp32s3_temp *hw = dev_get_drvdata(dev);
	int i, ret = -ETIMEDOUT;

	if (type != hwmon_temp || attr != hwmon_temp_input)
		return -EOPNOTSUPP;

	mutex_lock(&hw->lock);
	WRITE_ONCE(hw->cmd->state, ESP32_IPC_TEMP_IDLE);
	if (esp32_ipc_tx(hw->ipc, hw->ipc_addr, hw->cmd, NULL)) {
		ret = -EBUSY;
		goto out;
	}
	/* the firmware answers in well under a millisecond, 200 ms at worst */
	for (i = 0; i < 200; i++) {
		u32 state = READ_ONCE(hw->cmd->state);

		if (state == ESP32_IPC_TEMP_DONE) {
			*val = READ_ONCE(hw->cmd->millicelsius);
			ret = 0;
			break;
		}
		if (state == ESP32_IPC_TEMP_ERROR) {
			ret = -EIO;
			break;
		}
		usleep_range(500, 1000);
	}
out:
	mutex_unlock(&hw->lock);
	return ret;
}

static umode_t esp32s3_temp_is_visible(const void *data, enum hwmon_sensor_types type,
				       u32 attr, int channel)
{
	return type == hwmon_temp && attr == hwmon_temp_input ? 0444 : 0;
}

static const struct hwmon_channel_info * const esp32s3_temp_info[] = {
	HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT),
	NULL
};

static const struct hwmon_ops esp32s3_temp_ops = {
	.is_visible = esp32s3_temp_is_visible,
	.read = esp32s3_temp_read,
};

static const struct hwmon_chip_info esp32s3_temp_chip = {
	.ops = &esp32s3_temp_ops,
	.info = esp32s3_temp_info,
};

static int esp32s3_temp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct esp32s3_temp *hw;
	struct device *hwmon;
	int ret;

	hw = devm_kzalloc(dev, sizeof(*hw), GFP_KERNEL);
	if (!hw)
		return -ENOMEM;
	hw->cmd = devm_kzalloc(dev, sizeof(*hw->cmd), GFP_KERNEL);
	if (!hw->cmd)
		return -ENOMEM;
	mutex_init(&hw->lock);
	hw->ipc = platform_get_drvdata(to_platform_device(dev->parent));
	if (!hw->ipc)
		return -EPROBE_DEFER;
	ret = of_property_read_u32(dev->of_node, "reg", &hw->ipc_addr);
	if (ret < 0)
		return ret;

	hwmon = devm_hwmon_device_register_with_info(dev, "esp32s3", hw,
						     &esp32s3_temp_chip, NULL);
	return PTR_ERR_OR_ZERO(hwmon);
}

static const struct of_device_id esp32s3_temp_match[] = {
	{ .compatible = "esp,esp32-ipc-temp" },
	{}
};
MODULE_DEVICE_TABLE(of, esp32s3_temp_match);

static struct platform_driver esp32s3_temp_driver = {
	.probe = esp32s3_temp_probe,
	.driver = {
		.name = "esp32s3-temp",
		.of_match_table = esp32s3_temp_match,
	},
};
module_platform_driver(esp32s3_temp_driver);

MODULE_DESCRIPTION("ESP32-S3 chip temperature through the firmware IPC");
MODULE_LICENSE("GPL v2");
