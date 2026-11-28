// SPDX-License-Identifier: GPL-2.0-only

/*
 * Ubiquiti EtherLighting per-port RGBW LED controller.
 *
 * An I2C MCU drives the LEDs and optionally gates output using the switch
 * ASIC's serial LED scan.
 *
 * Like the stock firmware, ports breathe in hardware-scan mode at 25%
 * brightness and are colored by link speed. Each LED is tied to its switch
 * port through "trigger-sources"; a netdev notifier picks the color on link
 * changes. Writing 0 to the auto_color attribute of the I2C device stops
 * this, so colors can be set by hand through the LED class device.
 */

#include <linux/crc8.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/ethtool.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/led-class-multicolor.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/workqueue.h>

#define ETHERLIGHT_CMD_SET_COLOR	0x20
#define ETHERLIGHT_CMD_MODE_BITMASK	0x00

#define ETHERLIGHT_FLAGS_BREATHING	0x00
#define ETHERLIGHT_FLAGS_PULSE_1S	0x01
#define ETHERLIGHT_FLAGS_PULSE_2S	0x02
#define ETHERLIGHT_FLAGS_PULSE_3S	0x03
#define ETHERLIGHT_FLAGS_STATIC		0x08

/* Commit only the addressed port, leaving other ports' pending state alone. */
#define ETHERLIGHT_FLAGS2_AUTOCOMMIT	BIT(0)

#define ETHERLIGHT_MODE_STATIC		0x00	/* output independent of serial scan */
#define ETHERLIGHT_MODE_HW_SCAN		0x01	/* serial scan gates output */

#define ETHERLIGHT_SUBCMD_MODE_STATIC	0x02
#define ETHERLIGHT_SUBCMD_MODE_HW_SCAN	0x03
#define ETHERLIGHT_MODE_AUTOCOMMIT	BIT(4)

#define ETHERLIGHT_MAX_PORTS		56	/* 7-byte port mask */
#define ETHERLIGHT_NUM_COLORS		4	/* R, G, B, W */
/* CRC-8/MSB, initial zero, over payload bytes excluding the command byte. */
#define ETHERLIGHT_CRC8_POLY		0x07

/*
 * Stock defaults, from the system.cfg written by UniFi fw 7.5.15 on a USW Pro
 * Max 16 PoE: mode=speed, behavior=breath, brightness=25 (percent).
 */
#define ETHERLIGHT_DEFAULT_BRIGHTNESS	64	/* 25% of 255 */

/* Stock speed colors as R G B W; stock white (ffffff) uses the W channel. */
static const struct {
	int speed;
	u8 rgbw[ETHERLIGHT_NUM_COLORS];
} etherlight_speed_colors[] = {
	{ SPEED_10,	{ 0xff, 0xc1, 0x05, 0x00 } },
	{ SPEED_100,	{ 0xff, 0xc1, 0x05, 0x00 } },
	{ SPEED_1000,	{ 0x00, 0x00, 0x00, 0xff } },
	{ SPEED_2500,	{ 0x05, 0x15, 0xff, 0x00 } },
	{ SPEED_5000,	{ 0xff, 0x63, 0x05, 0x00 } },
	{ SPEED_10000,	{ 0x00, 0x00, 0x00, 0xff } },
	{ SPEED_25000,	{ 0x05, 0x72, 0xff, 0x00 } },
	{ SPEED_40000,	{ 0x53, 0x05, 0xff, 0x00 } },
	{ SPEED_100000,	{ 0x32, 0xff, 0xd9, 0x00 } },
};

enum etherlight_effect {
	ETHERLIGHT_EFFECT_STATIC,
	ETHERLIGHT_EFFECT_BREATHING,
	ETHERLIGHT_EFFECT_PULSE,
};

struct etherlight_port {
	struct etherlight *priv;
	struct led_classdev_mc mc_cdev;
	struct mc_subled subled[ETHERLIGHT_NUM_COLORS];
	u8 port;
	enum etherlight_effect effect;
	u8 mode;	/* cached output mode */
	u16 r, g, b, w;	/* last RGBW requested through the LED class */
	struct device_node *src;	/* switch port from trigger-sources */
	struct work_struct color_work;
	int speed;	/* link speed seen by the notifier, SPEED_UNKNOWN if down */
};

struct etherlight {
	struct i2c_client *client;
	struct mutex lock;		/* protects state and serializes MCU writes */
	unsigned int num_ports;
	u8 pulse_flags;			/* shared ETHERLIGHT_FLAGS_PULSE_* period */
	bool auto_color;		/* color ports by link speed */
	struct notifier_block nb;
	struct etherlight_port ports[];
};

DECLARE_CRC8_TABLE(etherlight_crc8_table);

/* Caller must hold priv->lock. */
static u8 etherlight_effect_flags(struct etherlight_port *port)
{
	if (port->effect == ETHERLIGHT_EFFECT_PULSE)
		return port->priv->pulse_flags;
	if (port->effect == ETHERLIGHT_EFFECT_BREATHING)
		return ETHERLIGHT_FLAGS_BREATHING;
	return ETHERLIGHT_FLAGS_STATIC;
}

/* Payload: port, effect, big-endian RGBW, per-port auto-commit, CRC8. */
static int etherlight_write_color(struct etherlight *priv, u8 port, u8 flags,
				  u16 r, u16 g, u16 b, u16 w)
{
	u8 buf[12];

	buf[0] = port;
	buf[1] = flags;
	buf[2] = r >> 8;
	buf[3] = r & 0xff;
	buf[4] = g >> 8;
	buf[5] = g & 0xff;
	buf[6] = b >> 8;
	buf[7] = b & 0xff;
	buf[8] = w >> 8;
	buf[9] = w & 0xff;
	buf[10] = ETHERLIGHT_FLAGS2_AUTOCOMMIT;
	buf[11] = crc8(etherlight_crc8_table, buf, 11, 0);

	return i2c_smbus_write_i2c_block_data(priv->client, ETHERLIGHT_CMD_SET_COLOR,
					      sizeof(buf), buf);
}

/*
 * Payload: subcommand, effect/auto-commit, five zero bytes, MSB-first 56-bit
 * port mask, CRC8. The mode change also reapplies pending colors with this effect.
 */
static int etherlight_set_mode_bitmask(struct etherlight *priv, u8 subcmd,
				       u8 flags, u64 mask)
{
	u8 buf[15];

	buf[0] = subcmd;
	buf[1] = flags;
	memset(buf + 2, 0, 5);
	buf[7]  = (mask >> 48) & 0xff;
	buf[8]  = (mask >> 40) & 0xff;
	buf[9]  = (mask >> 32) & 0xff;
	buf[10] = (mask >> 24) & 0xff;
	buf[11] = (mask >> 16) & 0xff;
	buf[12] = (mask >> 8) & 0xff;
	buf[13] = mask & 0xff;
	buf[14] = crc8(etherlight_crc8_table, buf, 14, 0);

	return i2c_smbus_write_i2c_block_data(priv->client, ETHERLIGHT_CMD_MODE_BITMASK,
					      sizeof(buf), buf);
}

/* Caller must hold priv->lock. */
static int etherlight_set_mode_port(struct etherlight_port *port, u8 mode)
{
	struct etherlight *priv = port->priv;
	u8 subcmd, flags;
	int ret;

	subcmd = mode == ETHERLIGHT_MODE_STATIC ? ETHERLIGHT_SUBCMD_MODE_STATIC :
						ETHERLIGHT_SUBCMD_MODE_HW_SCAN;
	flags = etherlight_effect_flags(port) | ETHERLIGHT_MODE_AUTOCOMMIT;

	ret = etherlight_set_mode_bitmask(priv, subcmd, flags, BIT_ULL(port->port));
	if (!ret)
		port->mode = mode;
	return ret;
}

static inline u16 etherlight_scale16(u8 val)
{
	return val | ((u16)val << 8);
}

static int etherlight_brightness_set(struct led_classdev *cdev,
				     enum led_brightness brightness)
{
	struct led_classdev_mc *mc_cdev = lcdev_to_mccdev(cdev);
	struct etherlight_port *port = container_of(mc_cdev, struct etherlight_port, mc_cdev);
	struct etherlight *priv = port->priv;
	int ret;

	led_mc_calc_color_components(mc_cdev, brightness);
	mutex_lock(&priv->lock);

	port->r = etherlight_scale16(mc_cdev->subled_info[0].brightness);
	port->g = etherlight_scale16(mc_cdev->subled_info[1].brightness);
	port->b = etherlight_scale16(mc_cdev->subled_info[2].brightness);
	port->w = etherlight_scale16(mc_cdev->subled_info[3].brightness);

	ret = etherlight_write_color(priv, port->port, etherlight_effect_flags(port),
				     port->r, port->g, port->b, port->w);

	mutex_unlock(&priv->lock);
	return ret;
}

static void etherlight_color_work(struct work_struct *work)
{
	struct etherlight_port *port = container_of(work, struct etherlight_port,
						    color_work);
	struct led_classdev *cdev = &port->mc_cdev.led_cdev;
	int speed = READ_ONCE(port->speed);
	const u8 *rgbw = NULL;
	int i, ret;

	if (!READ_ONCE(port->priv->auto_color))
		return;

	for (i = 0; i < ARRAY_SIZE(etherlight_speed_colors); i++)
		if (etherlight_speed_colors[i].speed == speed)
			rgbw = etherlight_speed_colors[i].rgbw;

	/* led_access serializes against multi_intensity and brightness writes */
	mutex_lock(&cdev->led_access);
	for (i = 0; i < ETHERLIGHT_NUM_COLORS; i++)
		port->subled[i].intensity = rgbw ? rgbw[i] : 0;
	ret = etherlight_brightness_set(cdev, cdev->brightness);
	mutex_unlock(&cdev->led_access);

	if (ret)
		dev_warn(&port->priv->client->dev, "port %d: color update failed: %d\n",
			 port->port, ret);
}

static int etherlight_netdev_event(struct notifier_block *nb,
				   unsigned long event, void *ptr)
{
	struct net_device *dev = netdev_notifier_info_to_dev(ptr);
	struct etherlight *priv = container_of(nb, struct etherlight, nb);
	struct ethtool_link_ksettings ks;
	unsigned int i;
	int speed;

	switch (event) {
	case NETDEV_REGISTER:
	case NETDEV_UP:
	case NETDEV_DOWN:
	case NETDEV_CHANGE:
	case NETDEV_UNREGISTER:
		break;
	default:
		return NOTIFY_DONE;
	}

	if (!dev->dev.of_node)
		return NOTIFY_DONE;

	for (i = 0; i < priv->num_ports; i++) {
		struct etherlight_port *port = &priv->ports[i];

		if (port->src != dev->dev.of_node)
			continue;

		/* Called under RTNL, as __ethtool_get_link_ksettings() requires */
		speed = SPEED_UNKNOWN;
		if (event != NETDEV_UNREGISTER && netif_running(dev) &&
		    netif_carrier_ok(dev) && !__ethtool_get_link_ksettings(dev, &ks))
			speed = ks.base.speed;

		WRITE_ONCE(port->speed, speed);
		schedule_work(&port->color_work);
	}

	return NOTIFY_DONE;
}

static void etherlight_netdev_unregister(void *data)
{
	struct etherlight *priv = data;
	unsigned int i;

	unregister_netdevice_notifier(&priv->nb);
	for (i = 0; i < priv->num_ports; i++)
		cancel_work_sync(&priv->ports[i].color_work);
}

static void etherlight_put_sources(void *data)
{
	struct etherlight *priv = data;
	unsigned int i;

	for (i = 0; i < priv->num_ports; i++)
		of_node_put(priv->ports[i].src);
}

static ssize_t auto_color_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct etherlight *priv = i2c_get_clientdata(to_i2c_client(dev));

	return sysfs_emit(buf, "%d\n", READ_ONCE(priv->auto_color));
}

static ssize_t auto_color_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t size)
{
	struct etherlight *priv = i2c_get_clientdata(to_i2c_client(dev));
	unsigned int i;
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	WRITE_ONCE(priv->auto_color, val);
	if (val)
		for (i = 0; i < priv->num_ports; i++)
			schedule_work(&priv->ports[i].color_work);

	return size;
}
static DEVICE_ATTR_RW(auto_color);

static struct attribute *etherlight_attrs[] = {
	&dev_attr_auto_color.attr,
	NULL
};
ATTRIBUTE_GROUPS(etherlight);

/* Caller must hold priv->lock. */
static int etherlight_set_port_effect(struct etherlight_port *port,
				      enum etherlight_effect effect, u8 flags)
{
	struct etherlight *priv = port->priv;
	int ret;

	ret = etherlight_write_color(priv, port->port, flags,
				     port->r, port->g, port->b, port->w);
	if (!ret) {
		port->effect = effect;
		if (effect == ETHERLIGHT_EFFECT_PULSE)
			priv->pulse_flags = flags;
	}
	return ret;
}

/*
 * pulse-Xs selects/reports the shared period for all pulsing ports.
 * scan-breathing is steady in STATIC mode.
 */
static const struct {
	const char *name;
	enum etherlight_effect effect;
	u8 flags;
} etherlight_effects[] = {
	{ "static",	ETHERLIGHT_EFFECT_STATIC,	ETHERLIGHT_FLAGS_STATIC },
	{ "scan-breathing", ETHERLIGHT_EFFECT_BREATHING,	ETHERLIGHT_FLAGS_BREATHING },
	{ "pulse-1s",	ETHERLIGHT_EFFECT_PULSE,		ETHERLIGHT_FLAGS_PULSE_1S },
	{ "pulse-2s",	ETHERLIGHT_EFFECT_PULSE,		ETHERLIGHT_FLAGS_PULSE_2S },
	{ "pulse-3s",	ETHERLIGHT_EFFECT_PULSE,		ETHERLIGHT_FLAGS_PULSE_3S },
};

static struct etherlight_port *etherlight_dev_to_port(struct device *dev)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);

	return container_of(lcdev_to_mccdev(cdev), struct etherlight_port, mc_cdev);
}

static ssize_t effect_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct etherlight_port *port = etherlight_dev_to_port(dev);
	int len = 0;
	u8 flags;
	int i;

	mutex_lock(&port->priv->lock);
	flags = etherlight_effect_flags(port);
	mutex_unlock(&port->priv->lock);

	for (i = 0; i < ARRAY_SIZE(etherlight_effects); i++)
		len += sysfs_emit_at(buf, len,
				     etherlight_effects[i].flags == flags ?
				     "[%s] " : "%s ", etherlight_effects[i].name);
	buf[len - 1] = '\n';

	return len;
}

static ssize_t effect_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t size)
{
	struct etherlight_port *port = etherlight_dev_to_port(dev);
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(etherlight_effects); i++)
		if (sysfs_streq(buf, etherlight_effects[i].name))
			break;
	if (i == ARRAY_SIZE(etherlight_effects))
		return -EINVAL;

	mutex_lock(&port->priv->lock);
	ret = etherlight_set_port_effect(port, etherlight_effects[i].effect,
					 etherlight_effects[i].flags);
	mutex_unlock(&port->priv->lock);

	return ret ? ret : size;
}
static DEVICE_ATTR_RW(effect);

static const char * const etherlight_modes[] = {
	[ETHERLIGHT_MODE_STATIC] = "static",
	[ETHERLIGHT_MODE_HW_SCAN] = "hw_scan",
};

static ssize_t mode_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct etherlight_port *port = etherlight_dev_to_port(dev);
	int len = 0;
	u8 mode;
	int i;

	mutex_lock(&port->priv->lock);
	mode = port->mode;
	mutex_unlock(&port->priv->lock);

	for (i = 0; i < ARRAY_SIZE(etherlight_modes); i++)
		len += sysfs_emit_at(buf, len, i == mode ? "[%s] " : "%s ",
				     etherlight_modes[i]);
	buf[len - 1] = '\n';

	return len;
}

static ssize_t mode_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t size)
{
	struct etherlight_port *port = etherlight_dev_to_port(dev);
	int mode, ret;

	mode = sysfs_match_string(etherlight_modes, buf);
	if (mode < 0)
		return mode;

	mutex_lock(&port->priv->lock);
	ret = etherlight_set_mode_port(port, mode);
	mutex_unlock(&port->priv->lock);

	return ret ? ret : size;
}
static DEVICE_ATTR_RW(mode);

static struct attribute *etherlight_port_attrs[] = {
	&dev_attr_effect.attr,
	&dev_attr_mode.attr,
	NULL
};

/* Added after registration: the multicolor core overwrites led_cdev->groups. */
static const struct attribute_group etherlight_port_group = {
	.attrs = etherlight_port_attrs,
};

/*
 * Accept command and payload as hex bytes, including any required CRC.
 * Raw writes bypass cached LED state. "1f 00" commits pending settings on all ports.
 */
static ssize_t etherlight_dbg_raw_write(struct file *file, const char __user *ubuf,
					size_t count, loff_t *ppos)
{
	struct etherlight *priv = file->private_data;
	u8 cmd, data[I2C_SMBUS_BLOCK_MAX];
	char buf[128];
	unsigned int val;
	char *p, *tok;
	int n = 0, ret;

	if (count >= sizeof(buf))
		return -E2BIG;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	if (memchr(buf, '\0', count))
		return -EINVAL;
	buf[count] = '\0';

	p = buf;
	tok = strsep(&p, " \t\n");
	if (!tok || !*tok || kstrtouint(tok, 16, &val) || val > 0xff)
		return -EINVAL;
	cmd = val;

	while ((tok = strsep(&p, " \t\n")) != NULL) {
		if (!*tok)
			continue;
		if (n == I2C_SMBUS_BLOCK_MAX)
			return -E2BIG;
		if (kstrtouint(tok, 16, &val) || val > 0xff)
			return -EINVAL;
		data[n++] = val;
	}

	mutex_lock(&priv->lock);
	ret = i2c_smbus_write_i2c_block_data(priv->client, cmd, n, data);
	mutex_unlock(&priv->lock);

	return ret ? ret : count;
}

static const struct file_operations etherlight_dbg_raw_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = etherlight_dbg_raw_write,
	.llseek = noop_llseek,
};

static void etherlight_debugfs_remove(void *root)
{
	debugfs_remove_recursive(root);
}

static void etherlight_debugfs_init(struct etherlight *priv)
{
	struct dentry *root;

	root = debugfs_create_dir(dev_name(&priv->client->dev), NULL);
	if (IS_ERR(root))
		return;

	if (devm_add_action_or_reset(&priv->client->dev, etherlight_debugfs_remove, root))
		return;

	debugfs_create_file("raw_cmd", 0200, root, priv, &etherlight_dbg_raw_fops);
}

static int etherlight_stop_welcome(struct etherlight *priv)
{
	static const u8 buf[1] = { 0x01 };

	return i2c_smbus_write_i2c_block_data(priv->client, 0x02, sizeof(buf), buf);
}

static int etherlight_read_fw_version(struct etherlight *priv, u8 ver[3])
{
	return i2c_smbus_read_i2c_block_data(priv->client, 0x70, 3, ver);
}

static int etherlight_wait_ready(struct etherlight *priv)
{
	int ret, tries = 15;
	u8 val;

	/* Wait for welcome-exit status (register 0x03) to become zero. */
	do {
		msleep(500);
		ret = i2c_smbus_read_i2c_block_data(priv->client, 0x03, 1, &val);
		if (ret == 1 && val == 0x00)
			return 0;
	} while (--tries);

	return -ETIMEDOUT;
}

static int etherlight_reset_mcu(struct etherlight *priv)
{
	struct gpio_desc *reset_gpio, *boot_mode_gpio;
	int ret = 0;

	reset_gpio = gpiod_get_optional(&priv->client->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(reset_gpio))
		return dev_err_probe(&priv->client->dev, PTR_ERR(reset_gpio),
				     "failed to get reset GPIO\n");
	if (!reset_gpio)
		return 0;

	boot_mode_gpio = gpiod_get_optional(&priv->client->dev, "boot-mode", GPIOD_OUT_HIGH);
	if (IS_ERR(boot_mode_gpio)) {
		ret = dev_err_probe(&priv->client->dev, PTR_ERR(boot_mode_gpio),
				    "failed to get boot-mode GPIO\n");
		goto put_reset;
	}

	gpiod_set_value_cansleep(reset_gpio, 1);
	msleep(10);
	gpiod_set_value_cansleep(reset_gpio, 0);
	msleep(1000);

	gpiod_put(boot_mode_gpio);
put_reset:
	gpiod_put(reset_gpio);
	return ret;
}

static int etherlight_probe_port(struct etherlight *priv, struct device_node *np,
				 struct etherlight_port *port)
{
	struct led_init_data init_data = { .fwnode = of_fwnode_handle(np) };
	int ret, tries = 5;

	port->priv = priv;
	port->effect = ETHERLIGHT_EFFECT_BREATHING;
	port->mode = ETHERLIGHT_MODE_HW_SCAN;
	port->src = of_parse_phandle(np, "trigger-sources", 0);
	port->speed = SPEED_UNKNOWN;
	INIT_WORK(&port->color_work, etherlight_color_work);

	/* Establish an off baseline before registering this LED. */
	do {
		ret = etherlight_write_color(priv, port->port, ETHERLIGHT_FLAGS_BREATHING,
					     0, 0, 0, 0);
		if (!ret)
			break;
		msleep(50);
	} while (--tries);

	if (ret) {
		dev_err_probe(&priv->client->dev, ret, "port %d: init write failed\n", port->port);
		return ret;
	}

	port->subled[0].color_index = LED_COLOR_ID_RED;
	port->subled[1].color_index = LED_COLOR_ID_GREEN;
	port->subled[2].color_index = LED_COLOR_ID_BLUE;
	port->subled[3].color_index = LED_COLOR_ID_WHITE;

	port->mc_cdev.led_cdev.brightness_set_blocking = etherlight_brightness_set;
	port->mc_cdev.led_cdev.max_brightness = 255;
	port->mc_cdev.led_cdev.brightness = ETHERLIGHT_DEFAULT_BRIGHTNESS;
	port->mc_cdev.num_colors = ETHERLIGHT_NUM_COLORS;
	port->mc_cdev.subled_info = port->subled;

	ret = devm_led_classdev_multicolor_register_ext(&priv->client->dev,
						      &port->mc_cdev, &init_data);
	if (ret)
		return ret;

	return device_add_group(port->mc_cdev.led_cdev.dev, &etherlight_port_group);
}

static int etherlight_probe(struct i2c_client *client)
{
	struct device_node *np = client->dev.of_node;
	unsigned int i = 0, num_ports = 0;
	struct etherlight *priv;
	u64 port_mask = 0;
	u8 ver[3];
	u32 reg;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_I2C_BLOCK))
		return dev_err_probe(&client->dev, -EOPNOTSUPP,
				     "SMBus I2C block transfers not supported\n");

	num_ports = of_get_child_count(np);
	if (!num_ports || num_ports > ETHERLIGHT_MAX_PORTS)
		return -EINVAL;

	priv = devm_kzalloc(&client->dev, struct_size(priv, ports, num_ports),
			    GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	/* Validate and record all port indices before resetting or writing the MCU. */
	for_each_child_of_node_scoped(np, child) {
		ret = of_property_read_u32(child, "reg", &reg);
		if (ret)
			return dev_err_probe(&client->dev, ret,
					     "%pOF: failed to read port index\n", child);
		if (reg >= num_ports)
			return dev_err_probe(&client->dev, -EINVAL,
					     "%pOF: invalid port index %u\n", child, reg);
		if (port_mask & BIT_ULL(reg))
			return dev_err_probe(&client->dev, -EINVAL,
					     "%pOF: duplicate port index %u\n", child, reg);

		port_mask |= BIT_ULL(reg);
		priv->ports[i++].port = reg;
	}

	priv->client = client;
	priv->num_ports = num_ports;
	priv->pulse_flags = ETHERLIGHT_FLAGS_PULSE_1S;
	priv->auto_color = true;
	mutex_init(&priv->lock);
	crc8_populate_msb(etherlight_crc8_table, ETHERLIGHT_CRC8_POLY);

	ret = devm_add_action_or_reset(&client->dev, etherlight_put_sources, priv);
	if (ret)
		return ret;

	ret = etherlight_reset_mcu(priv);
	if (ret)
		return ret;

	ret = etherlight_read_fw_version(priv, ver);
	if (ret == 3)
		dev_info(&client->dev, "MCU firmware v%u.%u.%u\n", ver[0], ver[1], ver[2]);
	else
		dev_warn(&client->dev, "could not read MCU firmware version: %d\n", ret);

	ret = etherlight_stop_welcome(priv);
	if (ret)
		dev_warn(&client->dev, "failed to send welcome-exit command: %d\n", ret);

	ret = etherlight_wait_ready(priv);
	if (ret)
		return ret;

	/* Establish the mode reported by each LED before registering it. */
	ret = etherlight_set_mode_bitmask(priv, ETHERLIGHT_SUBCMD_MODE_HW_SCAN,
					 ETHERLIGHT_FLAGS_BREATHING | ETHERLIGHT_MODE_AUTOCOMMIT,
					 port_mask);
	if (ret)
		return dev_err_probe(&client->dev, ret, "failed to initialize port modes\n");

	i = 0;
	for_each_child_of_node_scoped(np, child) {
		ret = etherlight_probe_port(priv, child, &priv->ports[i++]);
		if (ret) {
			dev_err(&client->dev, "port probe failed\n");
			return ret;
		}
	}

	i2c_set_clientdata(client, priv);
	etherlight_debugfs_init(priv);

	/* Replays REGISTER and UP for netdevs that already exist */
	priv->nb.notifier_call = etherlight_netdev_event;
	ret = register_netdevice_notifier(&priv->nb);
	if (ret)
		return dev_err_probe(&client->dev, ret, "failed to register netdev notifier\n");

	return devm_add_action_or_reset(&client->dev, etherlight_netdev_unregister, priv);
}

static const struct of_device_id etherlight_of_match[] = {
	{ .compatible = "ubnt,etherlighting" },
	{ }
};
MODULE_DEVICE_TABLE(of, etherlight_of_match);

static struct i2c_driver etherlight_driver = {
	.driver = {
		.name = "leds-ubnt-etherlighting",
		.of_match_table = etherlight_of_match,
		.dev_groups = etherlight_groups,
	},
	.probe = etherlight_probe,
};
module_i2c_driver(etherlight_driver);

MODULE_DESCRIPTION("UBNT EtherLighting per-port RGBW LED driver");
MODULE_LICENSE("GPL");
