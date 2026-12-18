// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-S3 SAR ADC1, read for us by the firmware on the other core: the SAR
 * power and calibration bus are shared with the WiFi PHY and only ESP-IDF
 * holds their locks. Channel N is GPIO N + 1, 11 dB, calibrated from eFuse.
 */

#include <linux/delay.h>
#include <linux/esp32-ipc-api.h>
#include <linux/iio/iio.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#define ESP32S3_ADC_CHANNELS	10
#define ESP32S3_ADC_ATTEN_11DB	3
#define ESP32S3_ADC_BITS	12
#define ESP32S3_ADC_SPAN_MV	3100

/* shared with the firmware, which writes done last */
struct esp32_ipc_adc_cmd {
	u32 seq;
	u32 channel;
	u32 atten;
	s32 raw;
	s32 millivolts;		/* -1 without calibration */
	s32 error;
	u32 done;		/* seq of the answer, a late one does not match */
};

struct esp32s3_adc {
	void *ipc;
	u32 ipc_addr;
	struct mutex lock;	/* one request at a time */
	u32 seq;
	struct esp32_ipc_adc_cmd *cmd;
};

static int esp32s3_adc_convert(struct esp32s3_adc *adc, unsigned int ch,
			       int *raw, int *mv)
{
	struct esp32_ipc_adc_cmd *cmd = adc->cmd;
	int i, ret = -ETIMEDOUT;
	u32 seq;

	mutex_lock(&adc->lock);
	seq = ++adc->seq;
	if (!seq)
		seq = ++adc->seq;
	WRITE_ONCE(cmd->channel, ch);
	WRITE_ONCE(cmd->atten, ESP32S3_ADC_ATTEN_11DB);
	/* the firmware reads seq first, then the request */
	wmb();
	WRITE_ONCE(cmd->seq, seq);
	if (esp32_ipc_tx(adc->ipc, adc->ipc_addr, cmd, NULL)) {
		ret = -EBUSY;
		goto out;
	}
	for (i = 0; i < 200; i++) {
		if (READ_ONCE(cmd->done) == seq) {
			/* done is written after the answer */
			rmb();
			if (READ_ONCE(cmd->error)) {
				ret = -EIO;
				break;
			}
			*raw = READ_ONCE(cmd->raw);
			*mv = READ_ONCE(cmd->millivolts);
			ret = 0;
			break;
		}
		usleep_range(500, 1000);
	}
out:
	mutex_unlock(&adc->lock);
	return ret;
}

static bool esp32s3_adc_channel_on(struct device_node *np, unsigned int ch)
{
	u32 reg;

	for_each_available_child_of_node_scoped(np, child)
		if (!of_property_read_u32(child, "reg", &reg) && reg == ch)
			return true;
	return false;
}

static int esp32s3_adc_read_raw(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan,
				int *val, int *val2, long mask)
{
	struct esp32s3_adc *adc = iio_priv(indio_dev);
	int raw, mv, ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
	case IIO_CHAN_INFO_PROCESSED:
		/* a read makes the pad analog: only channels the DT lists */
		if (!esp32s3_adc_channel_on(indio_dev->dev.parent->of_node,
					    chan->channel))
			return -EACCES;
		ret = esp32s3_adc_convert(adc, chan->channel, &raw, &mv);
		if (ret)
			return ret;
		if (mask == IIO_CHAN_INFO_RAW) {
			*val = raw;
		} else if (mv >= 0) {
			*val = mv;
		} else {
			dev_warn_once(indio_dev->dev.parent,
				      "no adc calibration in efuse, millivolts are nominal\n");
			*val = raw * ESP32S3_ADC_SPAN_MV >> ESP32S3_ADC_BITS;
		}
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = ESP32S3_ADC_SPAN_MV;
		*val2 = ESP32S3_ADC_BITS;
		return IIO_VAL_FRACTIONAL_LOG2;
	default:
		return -EINVAL;
	}
}

static const struct iio_info esp32s3_adc_info = {
	.read_raw = esp32s3_adc_read_raw,
};

#define ESP32S3_ADC_CHAN(ch, gpio) {					\
	.type = IIO_VOLTAGE,						\
	.indexed = 1,							\
	.channel = (ch),						\
	.datasheet_name = "GPIO" #gpio,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |			\
			      BIT(IIO_CHAN_INFO_PROCESSED),		\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
}

static const struct iio_chan_spec esp32s3_adc_channels[ESP32S3_ADC_CHANNELS] = {
	ESP32S3_ADC_CHAN(0, 1),
	ESP32S3_ADC_CHAN(1, 2),
	ESP32S3_ADC_CHAN(2, 3),
	ESP32S3_ADC_CHAN(3, 4),
	ESP32S3_ADC_CHAN(4, 5),
	ESP32S3_ADC_CHAN(5, 6),
	ESP32S3_ADC_CHAN(6, 7),
	ESP32S3_ADC_CHAN(7, 8),
	ESP32S3_ADC_CHAN(8, 9),
	ESP32S3_ADC_CHAN(9, 10),
};

static int esp32s3_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_dev *indio_dev;
	struct esp32s3_adc *adc;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;
	adc = iio_priv(indio_dev);

	/* the firmware may answer after a timeout, keep it for the device's life */
	adc->cmd = devm_kzalloc(dev, sizeof(*adc->cmd), GFP_KERNEL);
	if (!adc->cmd)
		return -ENOMEM;
	ret = devm_mutex_init(dev, &adc->lock);
	if (ret)
		return ret;
	adc->ipc = platform_get_drvdata(to_platform_device(dev->parent));
	if (!adc->ipc)
		return -EPROBE_DEFER;
	ret = of_property_read_u32(dev->of_node, "reg", &adc->ipc_addr);
	if (ret)
		return ret;

	indio_dev->name = "esp32s3-adc1";
	indio_dev->info = &esp32s3_adc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = esp32s3_adc_channels;
	indio_dev->num_channels = ARRAY_SIZE(esp32s3_adc_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id esp32s3_adc_match[] = {
	{ .compatible = "esp,esp32-ipc-adc" },
	{}
};
MODULE_DEVICE_TABLE(of, esp32s3_adc_match);

static struct platform_driver esp32s3_adc_driver = {
	.probe = esp32s3_adc_probe,
	.driver = {
		.name = "esp32s3-adc",
		.of_match_table = esp32s3_adc_match,
	},
};
module_platform_driver(esp32s3_adc_driver);

MODULE_DESCRIPTION("ESP32-S3 ADC1 through the firmware IPC");
MODULE_LICENSE("GPL v2");
