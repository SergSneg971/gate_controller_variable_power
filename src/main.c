#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/settings/settings.h>
#include <zephyr/logging/log.h>
#include <string.h>
LOG_MODULE_REGISTER(app, LOG_LEVEL_INF);

#include <nrf_802154.h>
#include <zboss_api.h>
#include <zboss_api_addons.h>
#include <zigbee/zigbee_app_utils.h>
#include <zigbee/zigbee_error_handler.h>
#include <zb_nrf_platform.h>

/* Идентификаторы эндпоинтов */
#define EP_FULL_OPEN    1
#define EP_WICKET       2
#define EP_REED_SWITCH  3

/* Параметры устройства для Zigbee2MQTT */
#define INIT_BASIC_APP_VERSION       02
#define INIT_BASIC_STACK_VERSION     10
#define INIT_BASIC_HW_VERSION        01
#define INIT_BASIC_MANUF_NAME        "DIY"
#define INIT_BASIC_MODEL_ID          "SuperMini_Gate_v2"
#define INIT_BASIC_DATE_CODE         "20261128"
#define INIT_BASIC_POWER_SOURCE      ZB_ZCL_BASIC_POWER_SOURCE_DC_SOURCE

/* Оборудование из Devicetree */
static const struct gpio_dt_spec led_spec = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct gpio_dt_spec btn_spec = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static const struct gpio_dt_spec relay1_spec = GPIO_DT_SPEC_GET(DT_ALIAS(relay_full), gpios);
static const struct gpio_dt_spec relay2_spec = GPIO_DT_SPEC_GET(DT_ALIAS(relay_wicket), gpios);
static const struct gpio_dt_spec reed_spec = GPIO_DT_SPEC_GET(DT_ALIAS(reed_switch), gpios);

static struct gpio_callback btn_cb_data;
static struct gpio_callback reed_cb_data;
static bool is_joined = false;
static int8_t current_tx_power = 8; /* По умолчанию максимум: +8 dBm */

/* --- Хранение мощности передатчика в NVS (Settings) --- */
static int tx_power_settings_set(const char *name, size_t len, settings_read_cb read_cb, void *cb_arg)
{
    if (strcmp(name, "val") == 0 && len == sizeof(current_tx_power)) {
        read_cb(cb_arg, &current_tx_power, sizeof(current_tx_power));
        return 0;
    }
    return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(tx_pwr, "tx_pwr", NULL, tx_power_settings_set, NULL, NULL);

static void apply_tx_power(int8_t pwr)
{
    if (pwr > 8) {
        pwr = 8;
    } else if (pwr < -20) {
        pwr = -20;
    }
    current_tx_power = pwr;
    nrf_802154_tx_power_set(current_tx_power);
    settings_save_one("tx_pwr/val", &current_tx_power, sizeof(current_tx_power));
}

/* Контексты атрибутов ZCL */
typedef struct {
    zb_uint8_t zcl_version;
    zb_uint8_t app_version;
    zb_uint8_t stack_version;
    zb_uint8_t hw_version;
    zb_char_t mf_name;
    zb_char_t model_id;
    zb_char_t date_code;
    zb_uint8_t power_source;
    zb_uint8_t location_id;
    zb_uint8_t ph_env;
    zb_char_t sw_build_id;
} basic_attr_t;

typedef struct {
    zb_uint16_t identify_time;
} identify_attr_t;

typedef struct {
    zb_bool_t on_off;
} on_off_attr_t;

typedef struct {
    zb_bool_t out_of_service;
    zb_bool_t present_value;
    zb_uint8_t status_flags;
} binary_input_attr_t;

typedef struct {
    zb_bool_t out_of_service;
    zb_float_t present_value;
    zb_uint8_t status_flags;
} analog_output_attr_t;

static basic_attr_t dev_basic_attr;
static identify_attr_t dev_identify_attr;
static on_off_attr_t relay1_on_off_attr;
static on_off_attr_t relay2_on_off_attr;
static binary_input_attr_t reed_bi_attr;
static analog_output_attr_t tx_power_ao_attr;

/* Декларация кластеров ZCL */
ZB_ZCL_DECLARE_BASIC_ATTRIB_LIST_EXT(basic_attr_list,
    &dev_basic_attr.zcl_version,
    &dev_basic_attr.app_version,
    &dev_basic_attr.stack_version,
    &dev_basic_attr.hw_version,
    dev_basic_attr.mf_name,
    dev_basic_attr.model_id,
    dev_basic_attr.date_code,
    &dev_basic_attr.power_source,
    dev_basic_attr.location_id,
    &dev_basic_attr.ph_env,
    dev_basic_attr.sw_build_id);

ZB_ZCL_DECLARE_IDENTIFY_ATTRIB_LIST(identify_attr_list, &dev_identify_attr.identify_time);
ZB_ZCL_DECLARE_ON_OFF_ATTRIB_LIST(on_off_attr_list_1, &relay1_on_off_attr.on_off);
ZB_ZCL_DECLARE_ON_OFF_ATTRIB_LIST(on_off_attr_list_2, &relay2_on_off_attr.on_off);

ZB_ZCL_DECLARE_BINARY_INPUT_ATTRIB_LIST(bi_attr_list,
    &reed_bi_attr.out_of_service,
    &reed_bi_attr.present_value,
    &reed_bi_attr.status_flags);

ZB_ZCL_DECLARE_ANALOG_OUTPUT_ATTRIB_LIST(ao_attr_list,
    &tx_power_ao_attr.out_of_service,
    &tx_power_ao_attr.present_value,
    &tx_power_ao_attr.status_flags);

/* Списки кластеров по эндпоинтам (EP1 дополнен Analog Output для TX Power) */
zb_zcl_cluster_desc_t ep1_clusters[] = {
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_BASIC, ZB_ZCL_ARRAY_SIZE(basic_attr_list, zb_zcl_attr_t), basic_attr_list, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_IDENTIFY, ZB_ZCL_ARRAY_SIZE(identify_attr_list, zb_zcl_attr_t), identify_attr_list, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_ON_OFF, ZB_ZCL_ARRAY_SIZE(on_off_attr_list_1, zb_zcl_attr_t), on_off_attr_list_1, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, ZB_ZCL_ARRAY_SIZE(ao_attr_list, zb_zcl_attr_t), ao_attr_list, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
};

zb_zcl_cluster_desc_t ep2_clusters[] = {
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_IDENTIFY, ZB_ZCL_ARRAY_SIZE(identify_attr_list, zb_zcl_attr_t), identify_attr_list, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_ON_OFF, ZB_ZCL_ARRAY_SIZE(on_off_attr_list_2, zb_zcl_attr_t), on_off_attr_list_2, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
};

zb_zcl_cluster_desc_t ep3_clusters[] = {
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_IDENTIFY, ZB_ZCL_ARRAY_SIZE(identify_attr_list, zb_zcl_attr_t), identify_attr_list, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_BINARY_INPUT, ZB_ZCL_ARRAY_SIZE(bi_attr_list, zb_zcl_attr_t), bi_attr_list, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
};

/* Официальные дескрипторы эндпоинтов ZBOSS */
ZB_ZCL_DECLARE_SIMPLE_DESC(simple_desc_ep1, EP_FULL_OPEN, ZB_AF_HA_PROFILE_ID,
                           ZB_HA_ON_OFF_OUTPUT_DEVICE_ID, 1, 4, 0,
                           ZB_ZCL_CLUSTER_ID_BASIC,
                           ZB_ZCL_CLUSTER_ID_IDENTIFY,
                           ZB_ZCL_CLUSTER_ID_ON_OFF,
                           ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT);

ZB_ZCL_DECLARE_SIMPLE_DESC(simple_desc_ep2, EP_WICKET, ZB_AF_HA_PROFILE_ID,
                           ZB_HA_ON_OFF_OUTPUT_DEVICE_ID, 1, 2, 0,
                           ZB_ZCL_CLUSTER_ID_IDENTIFY,
                           ZB_ZCL_CLUSTER_ID_ON_OFF);

ZB_ZCL_DECLARE_SIMPLE_DESC(simple_desc_ep3, EP_REED_SWITCH, ZB_AF_HA_PROFILE_ID,
                           ZB_HA_SIMPLE_SENSOR_DEVICE_ID, 1, 2, 0,
                           ZB_ZCL_CLUSTER_ID_IDENTIFY,
                           ZB_ZCL_CLUSTER_ID_BINARY_INPUT);

ZB_AF_DECLARE_ENDPOINT_DESC(ep1_desc, EP_FULL_OPEN, ZB_AF_HA_PROFILE_ID, 0, NULL,
    ZB_ZCL_ARRAY_SIZE(ep1_clusters, zb_zcl_cluster_desc_t), ep1_clusters,
    (zb_af_simple_desc_1_1_t *)&simple_desc_ep1, 0, NULL, 0, NULL);

ZB_AF_DECLARE_ENDPOINT_DESC(ep2_desc, EP_WICKET, ZB_AF_HA_PROFILE_ID, 0, NULL,
    ZB_ZCL_ARRAY_SIZE(ep2_clusters, zb_zcl_cluster_desc_t), ep2_clusters,
    (zb_af_simple_desc_1_1_t *)&simple_desc_ep2, 0, NULL, 0, NULL);

ZB_AF_DECLARE_ENDPOINT_DESC(ep3_desc, EP_REED_SWITCH, ZB_AF_HA_PROFILE_ID, 0, NULL,
    ZB_ZCL_ARRAY_SIZE(ep3_clusters, zb_zcl_cluster_desc_t), ep3_clusters,
    (zb_af_simple_desc_1_1_t *)&simple_desc_ep3, 0, NULL, 0, NULL);

zb_af_endpoint_desc_t *gate_ep_list[] = { &ep1_desc, &ep2_desc, &ep3_desc };
zb_af_device_ctx_t gate_ctx = {
    3,
    gate_ep_list
};

/* --- Отложенные задачи (Workqueues) --- */

static void led_blink_handler(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(led_blink_work, led_blink_handler);

static void led_blink_handler(struct k_work *work)
{
    if (!is_joined) {
        gpio_pin_toggle_dt(&led_spec);
        k_work_reschedule(&led_blink_work, K_MSEC(300));
    } else {
        gpio_pin_set_dt(&led_spec, 1);
    }
}

static void relay1_off_handler(struct k_work *work)
{
    gpio_pin_set_dt(&relay1_spec, 0);
    zb_uint8_t val = ZB_FALSE;
    zb_zcl_set_attr_val(EP_FULL_OPEN, ZB_ZCL_CLUSTER_ID_ON_OFF,
                        ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID,
                        &val, ZB_FALSE);
}
K_WORK_DELAYABLE_DEFINE(relay1_off_work, relay1_off_handler);

static void relay2_off_handler(struct k_work *work)
{
    gpio_pin_set_dt(&relay2_spec, 0);
    zb_uint8_t val = ZB_FALSE;
    zb_zcl_set_attr_val(EP_WICKET, ZB_ZCL_CLUSTER_ID_ON_OFF,
                        ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID,
                        &val, ZB_FALSE);
}
K_WORK_DELAYABLE_DEFINE(relay2_off_work, relay2_off_handler);

static void reed_work_handler(struct k_work *work)
{
    int closed = gpio_pin_get_dt(&reed_spec);
    zb_bool_t is_open = (closed == 1) ? ZB_FALSE : ZB_TRUE;

    zb_zcl_set_attr_val(EP_REED_SWITCH, ZB_ZCL_CLUSTER_ID_BINARY_INPUT,
                        ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_ATTR_BINARY_INPUT_PRESENT_VALUE_ID,
                        (zb_uint8_t *)&is_open, ZB_FALSE);
}
K_WORK_DELAYABLE_DEFINE(reed_work, reed_work_handler);

static void reset_work_handler(struct k_work *work)
{
    if (gpio_pin_get_dt(&btn_spec) == 1) {
        is_joined = false;
        k_work_reschedule(&led_blink_work, K_NO_WAIT);
        zb_bdb_reset_via_local_action(0);
    }
}
K_WORK_DELAYABLE_DEFINE(reset_work, reset_work_handler);

static void reed_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_work_reschedule(&reed_work, K_MSEC(200));
}

static void btn_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    if (gpio_pin_get_dt(&btn_spec) == 1) {
        k_work_reschedule(&reset_work, K_SECONDS(5));
    } else {
