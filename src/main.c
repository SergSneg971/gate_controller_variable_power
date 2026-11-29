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
#define EP_TX_POWER     4

/* Параметры устройства для Zigbee2MQTT */
#define INIT_BASIC_APP_VERSION       02
#define INIT_BASIC_STACK_VERSION     10
#define INIT_BASIC_HW_VERSION        01
#define INIT_BASIC_MANUF_NAME        "DIY"
#define INIT_BASIC_MODEL_ID          "SuperMini_Gate_v2"
#define INIT_BASIC_DATE_CODE         "20261129"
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
    } else if (pwr < -8) {
        pwr = -8;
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
    zb_char_t mf_name[32];
    zb_char_t model_id[32];
    zb_char_t date_code[32];
    zb_uint8_t power_source;
    zb_uint8_t location_id[17];
    zb_uint8_t ph_env;
    zb_char_t sw_build_id[17];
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
    zb_uint8_t current_level;
    zb_uint16_t remaining_time;
} level_control_attr_t;

static basic_attr_t dev_basic_attr;
static identify_attr_t dev_identify_attr;
static on_off_attr_t relay1_on_off_attr;
static on_off_attr_t relay2_on_off_attr;
static binary_input_attr_t reed_bi_attr;
static level_control_attr_t tx_power_lvl_attr;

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

ZB_ZCL_DECLARE_LEVEL_CONTROL_ATTRIB_LIST(lvl_attr_list,
    &tx_power_lvl_attr.current_level,
    &tx_power_lvl_attr.remaining_time);

/* Списки кластеров по эндпоинтам */
zb_zcl_cluster_desc_t ep1_clusters[] = {
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_BASIC, ZB_ZCL_ARRAY_SIZE(basic_attr_list, zb_zcl_attr_t), basic_attr_list, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_IDENTIFY, ZB_ZCL_ARRAY_SIZE(identify_attr_list, zb_zcl_attr_t), identify_attr_list, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_ON_OFF, ZB_ZCL_ARRAY_SIZE(on_off_attr_list_1, zb_zcl_attr_t), on_off_attr_list_1, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
};

zb_zcl_cluster_desc_t ep2_clusters[] = {
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_IDENTIFY, ZB_ZCL_ARRAY_SIZE(identify_attr_list, zb_zcl_attr_t), identify_attr_list, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_ON_OFF, ZB_ZCL_ARRAY_SIZE(on_off_attr_list_2, zb_zcl_attr_t), on_off_attr_list_2, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
};

zb_zcl_cluster_desc_t ep3_clusters[] = {
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_IDENTIFY, ZB_ZCL_ARRAY_SIZE(identify_attr_list, zb_zcl_attr_t), identify_attr_list, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_BINARY_INPUT, ZB_ZCL_ARRAY_SIZE(bi_attr_list, zb_zcl_attr_t), bi_attr_list, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
};

zb_zcl_cluster_desc_t ep4_clusters[] = {
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_IDENTIFY, ZB_ZCL_ARRAY_SIZE(identify_attr_list, zb_zcl_attr_t), identify_attr_list, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
    ZB_ZCL_CLUSTER_DESC(ZB_ZCL_CLUSTER_ID_LEVEL_CONTROL, ZB_ZCL_ARRAY_SIZE(lvl_attr_list, zb_zcl_attr_t), lvl_attr_list, ZB_ZCL_CLUSTER_SERVER_ROLE, ZB_ZCL_MANUF_CODE_INVALID),
};

/* Дескрипторы эндпоинтов */
typedef ZB_PACKED_PRE struct {
    zb_uint8_t endpoint;
    zb_uint16_t app_profile_id;
    zb_uint16_t app_device_id;
    zb_bitfield_t app_device_version:4;
    zb_bitfield_t reserved:4;
    zb_uint8_t app_input_cluster_count;
    zb_uint8_t app_output_cluster_count;
    zb_uint16_t app_cluster_list[3];
} ZB_PACKED_STRUCT gate_simple_desc_3_t;

typedef ZB_PACKED_PRE struct {
    zb_uint8_t endpoint;
    zb_uint16_t app_profile_id;
    zb_uint16_t app_device_id;
    zb_bitfield_t app_device_version:4;
    zb_bitfield_t reserved:4;
    zb_uint8_t app_input_cluster_count;
    zb_uint8_t app_output_cluster_count;
    zb_uint16_t app_cluster_list[2];
} ZB_PACKED_STRUCT gate_simple_desc_2_t;

static gate_simple_desc_3_t simple_desc_ep1 = {
    EP_FULL_OPEN, ZB_AF_HA_PROFILE_ID, ZB_HA_ON_OFF_OUTPUT_DEVICE_ID, 1, 0, 3, 0,
    { ZB_ZCL_CLUSTER_ID_BASIC, ZB_ZCL_CLUSTER_ID_IDENTIFY, ZB_ZCL_CLUSTER_ID_ON_OFF }
};

static gate_simple_desc_2_t simple_desc_ep2 = {
    EP_WICKET, ZB_AF_HA_PROFILE_ID, ZB_HA_ON_OFF_OUTPUT_DEVICE_ID, 1, 0, 2, 0,
    { ZB_ZCL_CLUSTER_ID_IDENTIFY, ZB_ZCL_CLUSTER_ID_ON_OFF }
};

static gate_simple_desc_2_t simple_desc_ep3 = {
    EP_REED_SWITCH, ZB_AF_HA_PROFILE_ID, ZB_HA_SIMPLE_SENSOR_DEVICE_ID, 1, 0, 2, 0,
    { ZB_ZCL_CLUSTER_ID_IDENTIFY, ZB_ZCL_CLUSTER_ID_BINARY_INPUT }
};

static gate_simple_desc_2_t simple_desc_ep4 = {
    EP_TX_POWER, ZB_AF_HA_PROFILE_ID, ZB_HA_LEVEL_CONTROLLABLE_OUTPUT_DEVICE_ID, 1, 0, 2, 0,
    { ZB_ZCL_CLUSTER_ID_IDENTIFY, ZB_ZCL_CLUSTER_ID_LEVEL_CONTROL }
};

ZB_AF_DECLARE_ENDPOINT_DESC(ep1_desc, EP_FULL_OPEN, ZB_AF_HA_PROFILE_ID, 0, NULL,
    ZB_ZCL_ARRAY_SIZE(ep1_clusters, zb_zcl_cluster_desc_t), ep1_clusters,
    (zb_af_simple_desc_1_1_t *)&simple_desc_ep1, 0, NULL, 0, NULL);

ZB_AF_DECLARE_ENDPOINT_DESC(ep2_desc, EP_WICKET, ZB_AF_HA_PROFILE_ID, 0, NULL,
    ZB_ZCL_ARRAY_SIZE(ep2_clusters, zb_zcl_cluster_desc_t), ep2_clusters,
    (zb_af_simple_desc_1_1_t *)&simple_desc_ep2, 0, NULL, 0, NULL);

ZB_AF_DECLARE_ENDPOINT_DESC(ep3_desc, EP_REED_SWITCH, ZB_AF_HA_PROFILE_ID, 0, NULL,
    ZB_ZCL_ARRAY_SIZE(ep3_clusters, zb_zcl_cluster_desc_t), ep3_clusters,
    (zb_af_simple_desc_1_1_t *)&simple_desc_ep3, 0, NULL, 0, NULL);

ZB_AF_DECLARE_ENDPOINT_DESC(ep4_desc, EP_TX_POWER, ZB_AF_HA_PROFILE_ID, 0, NULL,
    ZB_ZCL_ARRAY_SIZE(ep4_clusters, zb_zcl_cluster_desc_t), ep4_clusters,
    (zb_af_simple_desc_1_1_t *)&simple_desc_ep4, 0, NULL, 0, NULL);

zb_af_endpoint_desc_t *gate_ep_list[] = { &ep1_desc, &ep2_desc, &ep3_desc, &ep4_desc };
zb_af_device_ctx_t gate_ctx = {
    4,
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
        k_work_cancel_delayable(&reset_work);
    }
}

/* Обработчик входящих ZCL-команд */
static void zcl_device_cb(zb_bufid_t bufid)
{
    zb_zcl_device_callback_param_t *p_device_cb_param = ZB_BUF_GET_PARAM(bufid, zb_zcl_device_callback_param_t);

    if (p_device_cb_param->device_cb_id == ZB_ZCL_SET_ATTR_VALUE_CB_ID) {
        zb_uint16_t cluster_id = p_device_cb_param->cb_param.set_attr_value_param.cluster_id;
        zb_uint8_t ep = p_device_cb_param->endpoint;

        if (cluster_id == ZB_ZCL_CLUSTER_ID_ON_OFF) {
            zb_uint8_t value = p_device_cb_param->cb_param.set_attr_value_param.values.data8;
            if (value == ZB_TRUE) {
                if (ep == EP_FULL_OPEN) {
                    gpio_pin_set_dt(&relay1_spec, 1);
                    k_work_reschedule(&relay1_off_work, K_MSEC(500));
                } else if (ep == EP_WICKET) {
                    gpio_pin_set_dt(&relay2_spec, 1);
                    k_work_reschedule(&relay2_off_work, K_MSEC(500));
                }
            }
        } else if (cluster_id == ZB_ZCL_CLUSTER_ID_LEVEL_CONTROL && ep == EP_TX_POWER) {
            zb_uint8_t lvl = p_device_cb_param->cb_param.set_attr_value_param.values.data8;
            /* Переводим уровень 0..254 в мощность -8..+8 dBm с округлением */
            int8_t new_pwr = (int8_t)(((lvl * 16) + 127) / 254) - 8;
            apply_tx_power(new_pwr);
        }
    }
    p_device_cb_param->status = RET_OK;
}

/* Обработчик событий стека Zigbee */
void zboss_signal_handler(zb_bufid_t bufid)
{
    zb_zdo_app_signal_hdr_t *p_sg_p = NULL;
    zb_zdo_app_signal_type_t sig = zb_get_app_signal(bufid, &p_sg_p);
    zb_ret_t status = ZB_GET_APP_SIGNAL_STATUS(bufid);

    switch (sig) {
    case ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (status == RET_OK) {
            nrf_802154_tx_power_set(current_tx_power);
            is_joined = false;
            k_work_reschedule(&led_blink_work, K_NO_WAIT);
            bdb_start_top_level_commissioning(ZB_BDB_NETWORK_STEERING);
        }
        break;

    case ZB_BDB_SIGNAL_STEERING:
        if (status == RET_OK) {
            nrf_802154_tx_power_set(current_tx_power);
            is_joined = true;
            k_work_cancel_delayable(&led_blink_work);
            gpio_pin_set_dt(&led_spec, 1);
            k_work_reschedule(&reed_work, K_SECONDS(3));
        } else {
            is_joined = false;
            k_work_reschedule(&led_blink_work, K_NO_WAIT);
            ZB_SCHEDULE_APP_ALARM((zb_callback_t)bdb_start_top_level_commissioning,
                                  ZB_BDB_NETWORK_STEERING,
                                  ZB_TIME_ONE_SECOND);
        }
        break;

    case ZB_ZDO_SIGNAL_LEAVE:
        if (status == RET_OK) {
            is_joined = false;
            k_work_reschedule(&led_blink_work, K_NO_WAIT);
            bdb_start_top_level_commissioning(ZB_BDB_NETWORK_STEERING);
        }
        break;

    default:
        ZB_ERROR_CHECK(zigbee_default_signal_handler(bufid));
        break;
    }

    if (bufid) {
        zb_buf_free(bufid);
    }
}

static void init_clusters_attr(void)
{
    memset(&dev_basic_attr, 0, sizeof(dev_basic_attr));
    memset(&dev_identify_attr, 0, sizeof(dev_identify_attr));
    memset(&relay1_on_off_attr, 0, sizeof(relay1_on_off_attr));
    memset(&relay2_on_off_attr, 0, sizeof(relay2_on_off_attr));
    memset(&reed_bi_attr, 0, sizeof(reed_bi_attr));
    memset(&tx_power_lvl_attr, 0, sizeof(tx_power_lvl_attr));

    dev_basic_attr.zcl_version = ZB_ZCL_VERSION;
    dev_basic_attr.app_version = INIT_BASIC_APP_VERSION;
    dev_basic_attr.stack_version = INIT_BASIC_STACK_VERSION;
    dev_basic_attr.hw_version = INIT_BASIC_HW_VERSION;
    ZB_ZCL_SET_STRING_VAL(dev_basic_attr.mf_name, INIT_BASIC_MANUF_NAME, ZB_ZCL_STRING_CONST_SIZE(INIT_BASIC_MANUF_NAME));
    ZB_ZCL_SET_STRING_VAL(dev_basic_attr.model_id, INIT_BASIC_MODEL_ID, ZB_ZCL_STRING_CONST_SIZE(INIT_BASIC_MODEL_ID));
    ZB_ZCL_SET_STRING_VAL(dev_basic_attr.date_code, INIT_BASIC_DATE_CODE, ZB_ZCL_STRING_CONST_SIZE(INIT_BASIC_DATE_CODE));
    dev_basic_attr.power_source = INIT_BASIC_POWER_SOURCE;

    relay1_on_off_attr.on_off = ZB_FALSE;
    relay2_on_off_attr.on_off = ZB_FALSE;

    reed_bi_attr.out_of_service = ZB_FALSE;
    reed_bi_attr.present_value = ZB_FALSE;
    reed_bi_attr.status_flags = 0;

    tx_power_lvl_attr.current_level = (uint8_t)(((current_tx_power + 8) * 254 + 8) / 16);
    tx_power_lvl_attr.remaining_time = 0;
}

int main(void)
{
    /* Загрузка сохранённой мощности передатчика из NVS */
    settings_subsys_init();
    settings_load();

    /* Инициализация LED и реле */
    gpio_pin_configure_dt(&led_spec, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&relay1_spec, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&relay2_spec, GPIO_OUTPUT_INACTIVE);

    /* Инициализация кнопки и геркона */
    gpio_pin_configure_dt(&btn_spec, GPIO_INPUT);
    gpio_pin_interrupt_configure_dt(&btn_spec, GPIO_INT_EDGE_BOTH);
    gpio_init_callback(&btn_cb_data, btn_isr, BIT(btn_spec.pin));
    gpio_add_callback(btn_spec.port, &btn_cb_data);

    gpio_pin_configure_dt(&reed_spec, GPIO_INPUT);
    gpio_pin_interrupt_configure_dt(&reed_spec, GPIO_INT_EDGE_BOTH);
    gpio_init_callback(&reed_cb_data, reed_isr, BIT(reed_spec.pin));
    gpio_add_callback(reed_spec.port, &reed_cb_data);

    /* Запускаем мигание до подключения к сети */
    k_work_reschedule(&led_blink_work, K_NO_WAIT);

    /* Инициализация Zigbee */
    init_clusters_attr();
    ZB_ZCL_REGISTER_DEVICE_CB(zcl_device_cb);
    ZB_AF_REGISTER_DEVICE_CTX(&gate_ctx);
    zigbee_erase_persistent_storage(ZB_FALSE);
    zigbee_enable();
    return 0;
}
