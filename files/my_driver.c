/*
 * my_driver.c — Device Tree Platform Driver + Virtual Camera BSP I2C Bus
 *
 * Demonstrates standard Yocto BSP driver patterns on QEMU ARM64:
 *   1. Matches Device Tree node injected via U-Boot overlay (my-camera-overlay.dtbo)
 *      with compatible = "custom,qcx-camera-bsp", "custom,my-driver".
 *   2. Parses hardware configuration directly from Device Tree properties.
 *   3. Registers a numbered Linux I2C adapter (/dev/i2c-N) simulating:
 *        - MAX96724R Quad GMSL2 Deserializer (16-bit/8-bit reg map at 0x4E)
 *        - MAX20087 Camera Power Protector PMIC (reg map at 0x28)
 *   4. Exposes /dev/my_driver char device & sysfs attributes for diagnostics
 *      and fault injection testing (e.g. "lock_loss", "lock_ok").
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/i2c.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#define DRIVER_NAME      "qcx_camera_bsp"
#define DEVICE_NAME      "my_driver"
#define REG_BANK_SIZE    0x0400  /* 1024 registers: covers 0x0000..0x03FF */
#define SCRATCH_BUF_SIZE 256

struct qcx_bsp_dev {
	struct device *dev;
	struct i2c_adapter adap;
	struct miscdevice miscdev;
	struct mutex lock;

	/* Hardware parameters parsed from Device Tree */
	const char *des_model;
	const char *pmic_model;
	u32 des_addr;
	u32 pmic_addr;
	u32 i2c_bus_id;
	u32 gmsl_channels;
	u32 sensor_res[2];
	u32 fps;

	/* Simulated I2C slave register banks & bus state */
	u8 des_regs[REG_BANK_SIZE];
	u8 pmic_regs[256];
	u16 des_reg_ptr;
	u16 pmic_reg_ptr;
	u64 i2c_tx_count;
	u64 i2c_rx_count;

	char scratch_msg[SCRATCH_BUF_SIZE];
	size_t scratch_len;
};

static u8 *qcx_get_reg_slot(struct qcx_bsp_dev *priv, u16 addr, u16 reg)
{
	if (addr == priv->des_addr && reg < REG_BANK_SIZE)
		return &priv->des_regs[reg];
	if (addr == priv->pmic_addr && reg < sizeof(priv->pmic_regs))
		return &priv->pmic_regs[reg];
	return NULL;
}

static bool qcx_is_known_slave(struct qcx_bsp_dev *priv, u16 addr)
{
	return (addr == priv->des_addr || addr == priv->pmic_addr);
}

/*
 * Raw I2C transfer handler (supports 16-bit CCI register addressing
 * used by automotive SerDes such as MAX96724R / MAX20087).
 */
static int qcx_i2c_master_xfer(struct i2c_adapter *adap,
			       struct i2c_msg *msgs, int num)
{
	struct qcx_bsp_dev *priv = i2c_get_adapdata(adap);
	int i;

	if (!priv)
		return -ENODEV;

	mutex_lock(&priv->lock);

	for (i = 0; i < num; i++) {
		struct i2c_msg *m = &msgs[i];
		u16 *ptr;

		if (!qcx_is_known_slave(priv, m->addr)) {
			mutex_unlock(&priv->lock);
			return -ENXIO;
		}

		ptr = (m->addr == priv->des_addr) ?
			&priv->des_reg_ptr : &priv->pmic_reg_ptr;

		if (m->flags & I2C_M_RD) {
			u16 j;

			for (j = 0; j < m->len; j++) {
				u8 *slot = qcx_get_reg_slot(priv, m->addr, *ptr + j);

				m->buf[j] = slot ? *slot : 0x00;
			}
			priv->i2c_rx_count++;
		} else {
			if (m->len == 0) {
				/* Address probe / zero-length ACK */
				priv->i2c_tx_count++;
			} else if (m->len == 1) {
				/* 8-bit register pointer setup */
				*ptr = m->buf[0];
				priv->i2c_tx_count++;
			} else if (m->len == 2) {
				/* 16-bit big-endian register pointer setup */
				*ptr = ((u16)m->buf[0] << 8) | m->buf[1];
				priv->i2c_tx_count++;
			} else {
				/* 16-bit register write: [reg_hi, reg_lo, data...] */
				u16 base_reg = ((u16)m->buf[0] << 8) | m->buf[1];
				u16 j;

				*ptr = base_reg;
				for (j = 2; j < m->len; j++) {
					u8 *slot = qcx_get_reg_slot(priv, m->addr,
								    base_reg + (j - 2));
					if (slot)
						*slot = m->buf[j];
				}
				priv->i2c_tx_count++;
			}
		}
	}

	mutex_unlock(&priv->lock);
	return num;
}

/*
 * SMBus handler (used by i2cdetect / i2cget / i2cset in userspace).
 */
static int qcx_i2c_smbus_xfer(struct i2c_adapter *adap, u16 addr,
			      unsigned short flags, char read_write,
			      u8 command, int size, union i2c_smbus_data *data)
{
	struct qcx_bsp_dev *priv = i2c_get_adapdata(adap);
	u8 *slot;
	int ret = 0;

	if (!priv)
		return -ENODEV;

	mutex_lock(&priv->lock);

	if (!qcx_is_known_slave(priv, addr)) {
		mutex_unlock(&priv->lock);
		return -ENXIO;
	}

	switch (size) {
	case I2C_SMBUS_QUICK:
		priv->i2c_tx_count++;
		break;
	case I2C_SMBUS_BYTE:
		slot = qcx_get_reg_slot(priv, addr,
					(addr == priv->des_addr) ?
					priv->des_reg_ptr : priv->pmic_reg_ptr);
		if (read_write == I2C_SMBUS_READ) {
			data->byte = slot ? *slot : 0x00;
			priv->i2c_rx_count++;
		} else {
			if (addr == priv->des_addr)
				priv->des_reg_ptr = command;
			else
				priv->pmic_reg_ptr = command;
			priv->i2c_tx_count++;
		}
		break;
	case I2C_SMBUS_BYTE_DATA:
		slot = qcx_get_reg_slot(priv, addr, command);
		if (read_write == I2C_SMBUS_READ) {
			data->byte = slot ? *slot : 0x00;
			priv->i2c_rx_count++;
		} else {
			if (slot)
				*slot = data->byte;
			priv->i2c_tx_count++;
		}
		break;
	case I2C_SMBUS_WORD_DATA:
		slot = qcx_get_reg_slot(priv, addr, command);
		if (read_write == I2C_SMBUS_READ) {
			u8 *slot_hi = qcx_get_reg_slot(priv, addr, command + 1);
			u16 lo = slot ? *slot : 0x00;
			u16 hi = slot_hi ? *slot_hi : 0x00;

			data->word = lo | (hi << 8);
			priv->i2c_rx_count++;
		} else {
			u8 *slot_hi = qcx_get_reg_slot(priv, addr, command + 1);

			if (slot)
				*slot = data->word & 0xff;
			if (slot_hi)
				*slot_hi = (data->word >> 8) & 0xff;
			priv->i2c_tx_count++;
		}
		break;
	default:
		ret = -EOPNOTSUPP;
		break;
	}

	mutex_unlock(&priv->lock);
	return ret;
}

static u32 qcx_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_QUICK |
	       I2C_FUNC_SMBUS_BYTE | I2C_FUNC_SMBUS_BYTE_DATA |
	       I2C_FUNC_SMBUS_WORD_DATA;
}

static const struct i2c_algorithm qcx_i2c_algo = {
	.master_xfer   = qcx_i2c_master_xfer,
	.smbus_xfer    = qcx_i2c_smbus_xfer,
	.functionality = qcx_i2c_func,
};

/*
 * Character device operations (/dev/my_driver)
 */
static int my_driver_open(struct inode *inode, struct file *file)
{
	return 0;
}

static int my_driver_release(struct inode *inode, struct file *file)
{
	return 0;
}

static ssize_t my_driver_read(struct file *file, char __user *buf,
			      size_t count, loff_t *ppos)
{
	struct qcx_bsp_dev *priv = container_of(file->private_data,
						struct qcx_bsp_dev, miscdev);
	char out[512];
	int len;

	mutex_lock(&priv->lock);
	len = scnprintf(out, sizeof(out),
			"=== QCX Camera BSP Platform Driver (DT Bound) ===\n"
			"DT Node      : %pOF\n"
			"Deserializer : %s @ I2C 0x%02x (lock_sts reg 0x001B = 0x%02x)\n"
			"PMIC         : %s @ I2C 0x%02x (pwr_mask reg 0x0000 = 0x%02x)\n"
			"I2C Bus      : /dev/i2c-%d\n"
			"GMSL2 Config : %u channels, %ux%u @ %u fps\n"
			"I2C Stats    : tx=%llu rx=%llu\n"
			"Scratch Msg  : %s\n",
			priv->dev->of_node,
			priv->des_model, priv->des_addr, priv->des_regs[0x001B],
			priv->pmic_model, priv->pmic_addr, priv->pmic_regs[0x0000],
			priv->adap.nr,
			priv->gmsl_channels, priv->sensor_res[0], priv->sensor_res[1],
			priv->fps,
			priv->i2c_tx_count, priv->i2c_rx_count,
			priv->scratch_msg);
	mutex_unlock(&priv->lock);

	return simple_read_from_buffer(buf, count, ppos, out, len);
}

static ssize_t my_driver_write(struct file *file, const char __user *buf,
			       size_t count, loff_t *ppos)
{
	struct qcx_bsp_dev *priv = container_of(file->private_data,
						struct qcx_bsp_dev, miscdev);
	size_t n = min_t(size_t, count, SCRATCH_BUF_SIZE - 1);

	mutex_lock(&priv->lock);
	if (copy_from_user(priv->scratch_msg, buf, n)) {
		mutex_unlock(&priv->lock);
		return -EFAULT;
	}
	priv->scratch_msg[n] = '\0';
	priv->scratch_len = n;

	/* Optional fault simulation commands via /dev/my_driver */
	if (strncmp(priv->scratch_msg, "lock_loss", 9) == 0) {
		priv->des_regs[0x001B] = 0x00;
		dev_warn(priv->dev, "Simulated GMSL2 lock loss (reg 0x001B = 0x00)\n");
	} else if (strncmp(priv->scratch_msg, "lock_ok", 7) == 0) {
		priv->des_regs[0x001B] = 0x0F;
		dev_info(priv->dev, "Restored GMSL2 lock state (reg 0x001B = 0x0F)\n");
	}
	mutex_unlock(&priv->lock);

	return count;
}

static const struct file_operations my_driver_fops = {
	.owner   = THIS_MODULE,
	.open    = my_driver_open,
	.release = my_driver_release,
	.read    = my_driver_read,
	.write   = my_driver_write,
};

/*
 * Sysfs attributes under /sys/bus/platform/devices/qcx-camera-hw/
 */
static ssize_t hw_info_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct qcx_bsp_dev *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "deserializer=%s(0x%02x) pmic=%s(0x%02x) i2c_bus=%d channels=%u res=%ux%u@%ufps\n",
			  priv->des_model, priv->des_addr,
			  priv->pmic_model, priv->pmic_addr,
			  priv->adap.nr, priv->gmsl_channels,
			  priv->sensor_res[0], priv->sensor_res[1], priv->fps);
}
static DEVICE_ATTR_RO(hw_info);

static ssize_t i2c_stats_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct qcx_bsp_dev *priv = dev_get_drvdata(dev);
	u64 tx, rx;
	u8 lock_reg, pwr_reg;

	mutex_lock(&priv->lock);
	tx = priv->i2c_tx_count;
	rx = priv->i2c_rx_count;
	lock_reg = priv->des_regs[0x001B];
	pwr_reg = priv->pmic_regs[0x0000];
	mutex_unlock(&priv->lock);

	return sysfs_emit(buf, "tx=%llu rx=%llu max96724r_lock=0x%02x max20087_pwr=0x%02x\n",
			  tx, rx, lock_reg, pwr_reg);
}
static DEVICE_ATTR_RO(i2c_stats);

static struct attribute *qcx_bsp_attrs[] = {
	&dev_attr_hw_info.attr,
	&dev_attr_i2c_stats.attr,
	NULL,
};
ATTRIBUTE_GROUPS(qcx_bsp);

static void qcx_init_sim_registers(struct qcx_bsp_dev *priv)
{
	/* MAX96724R Deserializer defaults */
	priv->des_regs[0x0000] = 0x96; /* Chip ID high */
	priv->des_regs[0x0004] = 0x0F; /* Video TX Enable */
	priv->des_regs[0x0006] = 0xEE; /* Quad GMSL2 6Gbps mode */
	priv->des_regs[0x000D] = 0xA2; /* Device Revision ID */
	priv->des_regs[0x001B] = 0x0F; /* All 4 GMSL2 links locked */
	priv->des_regs[0x0313] = 0x03; /* CSI-2 output enabled */

	/* MAX20087 PMIC defaults */
	priv->pmic_regs[0x00] = 0x0F;  /* All 4 PoC channels enabled */
	priv->pmic_regs[0x01] = 0x00;  /* Fault status clear */
	priv->pmic_regs[0x04] = 0x2A;  /* Link 0 ADC current */
	priv->pmic_regs[0x05] = 0x2B;  /* Link 1 ADC current */
	priv->pmic_regs[0x06] = 0x2C;  /* Link 2 ADC current */
	priv->pmic_regs[0x07] = 0x2D;  /* Link 3 ADC current */
}

static int my_driver_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qcx_bsp_dev *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	mutex_init(&priv->lock);
	platform_set_drvdata(pdev, priv);

	/* Parse hardware configuration from Device Tree */
	if (device_property_read_string(dev, "deserializer-model", &priv->des_model))
		priv->des_model = "MAX96724R";
	if (device_property_read_string(dev, "pmic-model", &priv->pmic_model))
		priv->pmic_model = "MAX20087";
	if (device_property_read_u32(dev, "deserializer-i2c-addr", &priv->des_addr))
		priv->des_addr = 0x4e;
	if (device_property_read_u32(dev, "pmic-i2c-addr", &priv->pmic_addr))
		priv->pmic_addr = 0x28;
	if (device_property_read_u32(dev, "linux,i2c-bus-id", &priv->i2c_bus_id))
		priv->i2c_bus_id = 5;
	if (device_property_read_u32(dev, "gmsl-channels", &priv->gmsl_channels))
		priv->gmsl_channels = 4;
	if (device_property_read_u32_array(dev, "sensor-resolution", priv->sensor_res, 2)) {
		priv->sensor_res[0] = 1340;
		priv->sensor_res[1] = 1024;
	}
	if (device_property_read_u32(dev, "frame-rate-fps", &priv->fps))
		priv->fps = 30;

	strscpy(priv->scratch_msg, "ready", sizeof(priv->scratch_msg));
	priv->scratch_len = strlen(priv->scratch_msg);
	qcx_init_sim_registers(priv);

	/* Register virtual I2C adapter representing the camera CCI bus */
	priv->adap.owner = THIS_MODULE;
	priv->adap.algo = &qcx_i2c_algo;
	priv->adap.algo_data = priv;
	priv->adap.dev.parent = dev;
	priv->adap.dev.of_node = dev->of_node;
	priv->adap.nr = (int)priv->i2c_bus_id;
	snprintf(priv->adap.name, sizeof(priv->adap.name),
		 "QCX Virtual I2C (%s)", priv->des_model);
	i2c_set_adapdata(&priv->adap, priv);

	ret = i2c_add_numbered_adapter(&priv->adap);
	if (ret) {
		dev_err(dev, "Failed to register I2C bus %d (err=%d)\n",
			priv->adap.nr, ret);
		return ret;
	}

	/* Register /dev/my_driver char device */
	priv->miscdev.minor = MISC_DYNAMIC_MINOR;
	priv->miscdev.name  = DEVICE_NAME;
	priv->miscdev.fops  = &my_driver_fops;
	priv->miscdev.mode  = 0666;

	ret = misc_register(&priv->miscdev);
	if (ret) {
		dev_err(dev, "Failed to register misc device /dev/%s (err=%d)\n",
			DEVICE_NAME, ret);
		i2c_del_adapter(&priv->adap);
		return ret;
	}

	dev_info(dev,
		 "Probed DT node '%pOF': Des=%s(0x%02x) PMIC=%s(0x%02x) -> /dev/i2c-%d & /dev/%s\n",
		 dev->of_node, priv->des_model, priv->des_addr,
		 priv->pmic_model, priv->pmic_addr,
		 priv->adap.nr, DEVICE_NAME);

	return 0;
}

static void my_driver_remove(struct platform_device *pdev)
{
	struct qcx_bsp_dev *priv = platform_get_drvdata(pdev);

	misc_deregister(&priv->miscdev);
	i2c_del_adapter(&priv->adap);
	dev_info(&pdev->dev, "Unbound DT node and removed /dev/i2c-%d & /dev/%s\n",
		 priv->adap.nr, DEVICE_NAME);
}

static const struct of_device_id my_driver_of_match[] = {
	{ .compatible = "custom,qcx-camera-bsp" },
	{ .compatible = "custom,my-driver" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, my_driver_of_match);

static struct platform_driver my_platform_driver = {
	.probe      = my_driver_probe,
	.remove_new = my_driver_remove,
	.driver = {
		.name           = DRIVER_NAME,
		.of_match_table = my_driver_of_match,
		.dev_groups     = qcx_bsp_groups,
	},
};

module_platform_driver(my_platform_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Toan <toan@example.com>");
MODULE_DESCRIPTION("Device Tree Platform Driver + Simulated MAX96724R/MAX20087 I2C BSP for QEMU ARM64");
MODULE_VERSION("2.0");
