/*
 * Thingy:52 NUS talker with sensors
 * - Keeps LED debug behavior
 * - Streams: ax,ay,az (m/s^2), gx,gy,gz (NaN on Thingy:52), tempC, rh%
 */

#include <zephyr/types.h>
#include <zephyr/kernel.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>

#include <bluetooth/services/nus.h>

#include <dk_buttons_and_leds.h>
#include <zephyr/settings/settings.h>

#include <zephyr/drivers/sensor.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(peripheral_uart, LOG_LEVEL_INF);

/* ====== same macros from your sample (LEDs stay as debug) ====== */
#define STACKSIZE CONFIG_BT_NUS_THREAD_STACK_SIZE
#define PRIORITY 7

#define DEVICE_NAME     CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1)

#define RUN_STATUS_LED        DK_LED1
#define RUN_LED_BLINK_INTERVAL 1000

#define CON_STATUS_LED        DK_LED2

#ifdef CONFIG_BT_NUS_SECURITY_ENABLED
#define KEY_PASSKEY_ACCEPT    DK_BTN1_MSK
#define KEY_PASSKEY_REJECT    DK_BTN2_MSK
#endif

static K_SEM_DEFINE(ble_init_ok, 0, 1);

static struct bt_conn *current_conn;
static struct bt_conn *auth_conn;

/* Advertising payloads */
static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};
static const struct bt_data sd[] = {
	BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_NUS_VAL),
};

/* ====== Sensors ====== */
/* lis2dh12 node is aliased as accel0 in thingy52 DTS, so we can use DT_ALIAS(accel0) */
static const struct device *accel;
static const struct device *hts;

/* convert sensor_value to centi-units (2 decimals), no float */
static inline int32_t sensor_value_to_centi(const struct sensor_value *v)
{
	/* v->val1 = integer, v->val2 = micro (1e-6) */
	/* centi = val1*100 + val2/10000 */
	int64_t centi = (int64_t)v->val1 * 100 + v->val2 / 10000;
	return (int32_t)centi;
}

// Small helper to convert sensor_value to double (for debug/printf)
static inline double sv_to_double(const struct sensor_value *v)
{
    return (double)v->val1 + (double)v->val2 / 1000000.0;
}

/* ====== Connection callbacks ====== */
static void connected(struct bt_conn *conn, uint8_t err)
{
	char addr[BT_ADDR_LE_STR_LEN];

	if (err) {
		LOG_ERR("Connection failed (err %u)", err);
		return;
	}

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	LOG_INF("Connected %s", addr);

	current_conn = bt_conn_ref(conn);
	dk_set_led_on(CON_STATUS_LED);  /* LED2 ON when connected */
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	char addr[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	LOG_INF("Disconnected: %s (reason %u)", addr, reason);

	if (auth_conn) {
		bt_conn_unref(auth_conn);
		auth_conn = NULL;
	}
	if (current_conn) {
		bt_conn_unref(current_conn);
		current_conn = NULL;
		dk_set_led_off(CON_STATUS_LED); /* LED2 OFF when not connected */
	}
}

#ifdef CONFIG_BT_NUS_SECURITY_ENABLED
static void security_changed(struct bt_conn *conn, bt_security_t level,
			     enum bt_security_err err)
{
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));

	if (!err) {
		LOG_INF("Security changed: %s level %u", addr, level);
	} else {
		LOG_WRN("Security failed: %s level %u err %d", addr, level, err);
	}
}
#endif

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected    = connected,
	.disconnected = disconnected,
#ifdef CONFIG_BT_NUS_SECURITY_ENABLED
	.security_changed = security_changed,
#endif
};

/* ====== Auth callbacks (optional) ====== */
#if defined(CONFIG_BT_NUS_SECURITY_ENABLED)
static void auth_passkey_display(struct bt_conn *conn, unsigned int passkey)
{
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	LOG_INF("Passkey for %s: %06u", addr, passkey);
}

static void auth_passkey_confirm(struct bt_conn *conn, unsigned int passkey)
{
	char addr[BT_ADDR_LE_STR_LEN];
	auth_conn = bt_conn_ref(conn);
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	LOG_INF("Passkey for %s: %06u", addr, passkey);
	LOG_INF("Press Button 1 to confirm, Button 2 to reject.");
}

static void auth_cancel(struct bt_conn *conn)
{
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	LOG_INF("Pairing cancelled: %s", addr);
}

static void pairing_complete(struct bt_conn *conn, bool bonded)
{
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	LOG_INF("Pairing completed: %s, bonded: %d", addr, bonded);
}

static void pairing_failed(struct bt_conn *conn, enum bt_security_err reason)
{
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	LOG_INF("Pairing failed conn: %s, reason %d", addr, reason);
}

static struct bt_conn_auth_cb conn_auth_callbacks = {
	.passkey_display = auth_passkey_display,
	.passkey_confirm = auth_passkey_confirm,
	.cancel = auth_cancel,
};

static struct bt_conn_auth_info_cb conn_auth_info_callbacks = {
	.pairing_complete = pairing_complete,
	.pairing_failed = pairing_failed
};
#else
static struct bt_conn_auth_cb conn_auth_callbacks;
#endif

/* ====== NUS callbacks ====== */
static void bt_receive_cb(struct bt_conn *conn, const uint8_t *const data,
			  uint16_t len)
{
	char addr[BT_ADDR_LE_STR_LEN] = {0};
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, ARRAY_SIZE(addr));
	LOG_INF("RX from %s: %.*s", addr, len, (const char *)data);
}

static struct bt_nus_cb nus_cb = {
	.received = bt_receive_cb,
};

/* ====== LED panic helper ====== */
static void error(void)
{
	dk_set_leds_state(DK_ALL_LEDS_MSK, DK_NO_LEDS_MSK);
	while (true) {
		k_sleep(K_MSEC(1000));
	}
}

/* ====== Buttons/LEDs ====== */
#ifdef CONFIG_BT_NUS_SECURITY_ENABLED
static void button_changed(uint32_t button_state, uint32_t has_changed)
{
	uint32_t buttons = button_state & has_changed;

	if (auth_conn) {
		if (buttons & KEY_PASSKEY_ACCEPT) {
			bt_conn_auth_passkey_confirm(auth_conn);
			LOG_INF("Numeric Match, conn %p", (void *)auth_conn);
			bt_conn_unref(auth_conn);
			auth_conn = NULL;
		}
		if (buttons & KEY_PASSKEY_REJECT) {
			bt_conn_auth_cancel(auth_conn);
			LOG_INF("Numeric Reject, conn %p", (void *)auth_conn);
			bt_conn_unref(auth_conn);
			auth_conn = NULL;
		}
	}
}
#endif

static void configure_gpio(void)
{
	int err;
#ifdef CONFIG_BT_NUS_SECURITY_ENABLED
	err = dk_buttons_init(button_changed);
	if (err) {
		LOG_ERR("Cannot init buttons (err: %d)", err);
	}
#endif
	err = dk_leds_init();
	if (err) {
		LOG_ERR("Cannot init LEDs (err: %d)", err);
	}
}

/* ====== Talker thread: stream sensors ====== */
static void talker_thread(void)
{
    /* Wait until BLE is initialized (same as before) */
    k_sem_take(&ble_init_ok, K_FOREVER);

    /* Make sure sensors are ready */
    if (!device_is_ready(accel)) {
        LOG_ERR("Accelerometer not ready");
    }
    if (!device_is_ready(hts)) {
        LOG_ERR("HTS221 not ready");
    }

    /* Cache of latest HTS values; refresh ~1 Hz */
    struct sensor_value temp = {0}, hum = {0};
    uint32_t hts_counter = 0;

    while (1) {
        /* 1) Accelerometer @ ~10 Hz */
        struct sensor_value ax, ay, az;

        int err = sensor_sample_fetch_chan(accel, SENSOR_CHAN_ACCEL_XYZ);
        if (!err) {
            err |= sensor_channel_get(accel, SENSOR_CHAN_ACCEL_X, &ax);
            err |= sensor_channel_get(accel, SENSOR_CHAN_ACCEL_Y, &ay);
            err |= sensor_channel_get(accel, SENSOR_CHAN_ACCEL_Z, &az);
        }
        if (err) {
            LOG_WRN("ACC read err=%d", err);
        }

        /* 2) Humidity/Temperature ~1 Hz (every 10th loop) */
        if ((hts_counter++ % 10U) == 0U) {
            err  = sensor_sample_fetch(hts);
            err |= sensor_channel_get(hts, SENSOR_CHAN_AMBIENT_TEMP, &temp);
            err |= sensor_channel_get(hts, SENSOR_CHAN_HUMIDITY, &hum);
            if (err) {
                LOG_WRN("HTS read err=%d", err);
            }
        }

        /* 3) Compose a compact JSON line and send via NUS */
        char line[128];
        /* LIS2DH12 reports m/s^2; HTS221: degC and %RH */
        int n = snprintk(
            line, sizeof(line),
            "{\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"t\":%.2f,\"rh\":%.1f}\n\r",
            sv_to_double(&ax), sv_to_double(&ay), sv_to_double(&az),
            sv_to_double(&temp), sv_to_double(&hum)
        );

        if (n > 0) {
            err = bt_nus_send(NULL, line, (uint16_t)n);
            if (err && err != -ENOTCONN && err != -EAGAIN) {
                LOG_WRN("bt_nus_send err=%d", err);
            }
        }

        k_sleep(K_MSEC(100)); /* ~10 Hz */
    }
}
K_THREAD_DEFINE(talker_thread_id, STACKSIZE, talker_thread,
                NULL, NULL, NULL, PRIORITY, 0, 0);


/* ====== Main ====== */
void main(void)
{
	int blink = 0;
	int err;

	configure_gpio();

#ifdef CONFIG_BT_NUS_SECURITY_ENABLED
	err = bt_conn_auth_cb_register(&conn_auth_callbacks);
	if (err) {
		LOG_ERR("Auth cb register failed (%d)", err);
		return;
	}
	err = bt_conn_auth_info_cb_register(&conn_auth_info_callbacks);
	if (err) {
		LOG_ERR("Auth info cb register failed (%d)", err);
		return;
	}
#endif

	err = bt_enable(NULL);
	if (err) {
		error();
	}
	LOG_INF("Bluetooth initialized");

	if (IS_ENABLED(CONFIG_SETTINGS)) {
		settings_load();
	}

	/* Get sensors */
	accel = DEVICE_DT_GET(DT_ALIAS(accel0));      /* lis2dh12 on Thingy:52 */
	if (!device_is_ready(accel)) {
		LOG_WRN("Accelerometer not ready");
	}
	hts = DEVICE_DT_GET_ANY(st_hts221);
	if (!hts || !device_is_ready(hts)) {
		LOG_WRN("HTS221 not ready");
	}

	err = bt_nus_init(&nus_cb);
	if (err) {
		LOG_ERR("NUS init failed (%d)", err);
		return;
	}

	err = bt_le_adv_start(BT_LE_ADV_CONN, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
	if (err) {
		LOG_ERR("Advertising failed (%d)", err);
		return;
	}

	/* Let the talker run */
	k_sem_give(&ble_init_ok);

	/* LED1 heartbeat */
	for (;;) {
		dk_set_led(RUN_STATUS_LED, (++blink) % 2);
		k_sleep(K_MSEC(RUN_LED_BLINK_INTERVAL));
	}
}
