/*
 * SPDX-FileCopyrightText: 2021-2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier:  LicenseRef-Included
 *
 * Zigbee Composite device
 *
 * This example code is in the Public Domain (or CC0 licensed, at your option.)
 *
 * Unless required by applicable law or agreed to in writing, this
 * software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
 * CONDITIONS OF ANY KIND, either express or implied.
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "ha/esp_zigbee_ha_standard.h"
#include "esp_zigbee_attribute.h"
#include "zcl/esp_zigbee_zcl_power_config.h"
#include "zcl_utility.h"
#include "esp_zb_device.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "ina219.h"
#include "tmp116.h"
#include "mcp4724.h"
#include "esp_pm.h"

#if !defined ZB_ED_ROLE
#error Define ZB_ED_ROLE in idf.py menuconfig to compile light (End Device) source code.
#endif

static const char *TAG = "ESP_TFM_ZB_DEVICE";

/* ============================================================================
 * CONFIGURATION
 * ============================================================================ */
#define MANUFACTURER_NAME       "\x09""UOC"
#define MODEL_IDENTIFIER        "\x10""SHM_ESP32C6_v0.01"
#define SHM_ENDPOINT            26

#define STRAIN_REPORT_INTERVAL_S 300
#define STRAIN_READ_ADVANCE_MS   500

#define TEMP_REPORT_INTERVAL_S   300
#define TEMP_READ_ADVANCE_MS     500

/* I2C */
#define I2C_MASTER_SCL_IO       5
#define I2C_MASTER_SDA_IO       4
#define I2C_MASTER_FREQ_HZ      100000

/* ADC – strain gauge bridge output on ADC1 CH0 (GPIO0 on ESP32-C6) */
#define STRAIN_ADC_CHANNEL      ADC_CHANNEL_0
#define STRAIN_ADC_ATTEN        ADC_ATTEN_DB_12

/* Strain conversion (quarter-bridge):
 * µε = - (4·V_p / (GF · (2·V_p +Vcc)))
 */
#define STRAIN_V_CC             3.3f   /* Fondo escala */
#define STRAIN_GF               2.0f      /* Gauge factor (metal foil, typical) */
// #define STRAIN_SCALE_FACTOR     (4.0f / STRAIN_GF * 1.0e6f)
#define INA333_G                   80.0f

/* Battery (single-cell LiPo measured via INA219 bus voltage) */
#define BATTERY_V_MAX_MV        4500.0f   /* 100% — fully charged LiPo */
#define BATTERY_V_MIN_MV        3500.0f   /* 0%  — cutoff voltage      */
#define BATTERY_REPORT_INTERVAL_S 300    /* report every 5 minutes    */

/* ============================================================================
 * PERIPHERAL HANDLES
 * ============================================================================ */
static i2c_master_bus_handle_t   s_i2c_bus;
static TMP116                    s_tmp116;
static INA219                    s_ina219;
static MCP4724                   s_mcp4724;
static adc_oneshot_unit_handle_t s_adc1_handle;
static adc_cali_handle_t         s_adc1_cali_handle;
static bool                      s_adc1_calibrated;

/* ============================================================================
 * GPIO2 ISR — toggles between POSEDGE and NEGEDGE detection
 * ============================================================================ */
static volatile uint32_t  s_gpio2_count;
static SemaphoreHandle_t  s_gpio2_sem;
static gpio_int_type_t    s_gpio2_intr_type = GPIO_INTR_POSEDGE;

static void IRAM_ATTR gpio2_isr_handler(void *arg)
{
    gpio_intr_disable(GPIO_NUM_2);
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_gpio2_sem, &woken);
    portYIELD_FROM_ISR(woken);
}
static int16_t get_temperature_value(void);
static float   get_deformation_value(void);

/* Scheduled into the Zigbee task context from gpio2_task via esp_zb_scheduler_alarm.
 * Sends an immediate ZCL temperature report only if Configure Reporting is active. */
static void gpio2_strain_report_cb(uint8_t param)
{
    esp_zb_zcl_attr_location_info_t loc = {
        .endpoint_id  = SHM_ENDPOINT,
        .cluster_id   = ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .attr_id      = ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID,
    };
    esp_zb_zcl_reporting_info_t *info = esp_zb_zcl_find_reporting_info(loc);
    if (info) {
        ESP_LOGI(TAG, "Strain reporting info: dst=0x%04x ep=%d", info->dst.short_addr, info->dst.endpoint);
    } else {
        ESP_LOGW(TAG, "Strain reporting info not found — using default dst 0x0000:1");
    }
    uint16_t dst_addr = (info && info->dst.endpoint != 0) ? info->dst.short_addr : 0x0000;
    uint8_t  dst_ep   = (info && info->dst.endpoint != 0) ? info->dst.endpoint   : 1;

    float strain = get_deformation_value();
    esp_zb_zcl_set_attribute_val(SHM_ENDPOINT,
        ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID,
        &strain, false);

    /* direction=TO_CLI tells ZBOSS to look up the attribute on the server side of
     * the cluster. Without it (direction=0, TO_SRV) ZBOSS searches the client side,
     * finds nothing, and fires ZB_ASSERT at zcl_general_commands.c:612. */
    esp_zb_zcl_report_attr_cmd_t cmd = {
        .zcl_basic_cmd = {
            .dst_addr_u.addr_short = dst_addr,
            .dst_endpoint          = dst_ep,
            .src_endpoint          = SHM_ENDPOINT,
        },
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .clusterID    = ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
        .direction    = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI,
        .attributeID  = ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID,
    };
    esp_zb_zcl_report_attr_cmd_req(&cmd);

    ESP_LOGI(TAG, "GPIO2 ISR -> strain report: %.2f uE -> 0x%04x ep%d",
             strain, dst_addr, dst_ep);
}

static void gpio2_task(void *arg)
{
    while (1) {
        if (xSemaphoreTake(s_gpio2_sem, portMAX_DELAY) == pdTRUE) {
            s_gpio2_count++;
            ESP_LOGI(TAG, "GPIO2 %s edge #%lu",
                     (s_gpio2_intr_type == GPIO_INTR_POSEDGE) ? "RISING" : "FALLING",
                     (unsigned long)s_gpio2_count);

            /* Schedule temperature report in Zigbee task context */
            esp_zb_scheduler_alarm(gpio2_strain_report_cb, 0, 0);

            s_gpio2_intr_type = (s_gpio2_intr_type == GPIO_INTR_POSEDGE)
                                  ? GPIO_INTR_NEGEDGE : GPIO_INTR_POSEDGE;
            gpio_set_intr_type(GPIO_NUM_2, s_gpio2_intr_type);
            gpio_intr_enable(GPIO_NUM_2);
        }
    }
}

static void gpio2_init(void)
{
    s_gpio2_sem = xSemaphoreCreateBinary();
    gpio_config_t io_conf = {
        .pin_bit_mask  = (1ULL << GPIO_NUM_2),
        .mode          = GPIO_MODE_INPUT,
        .pull_up_en    = GPIO_PULLUP_DISABLE,
        .pull_down_en  = GPIO_PULLDOWN_DISABLE,
        .intr_type     = GPIO_INTR_POSEDGE,
    };
    gpio_config(&io_conf);

    /* gpio_install_isr_service may already have been called by another component */
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(err);
    }
    gpio_isr_handler_add(GPIO_NUM_2, gpio2_isr_handler, NULL);
    xTaskCreate(gpio2_task, "gpio2_task", 2048, NULL, 10, NULL);
    ESP_LOGI(TAG, "GPIO2 ISR ready (POSEDGE->NEGEDGE->...)");
}

/* ============================================================================
 * ADC CALIBRATION
 * ============================================================================ */
static bool sensors_adc_calibration_init(adc_unit_t unit, adc_channel_t channel,
                                          adc_atten_t atten, adc_cali_handle_t *out_handle)
{
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;
    bool calibrated = false;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id  = unit,
        .chan     = channel,
        .atten    = atten,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ret = adc_cali_create_scheme_curve_fitting(&cali_cfg, &handle);
    if (ret == ESP_OK) calibrated = true;
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    if (!calibrated) {
        adc_cali_line_fitting_config_t cali_cfg = {
            .unit_id  = unit,
            .atten    = atten,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ret = adc_cali_create_scheme_line_fitting(&cali_cfg, &handle);
        if (ret == ESP_OK) calibrated = true;
    }
#endif

    *out_handle = handle;
    if (!calibrated) ESP_LOGW(TAG, "ADC calibration not available — using linear approximation");
    return calibrated;
}

/* ============================================================================
 * SENSOR READS (called from Zigbee scheduler alarm callbacks)
 * ============================================================================ */
static float get_deformation_value(void)
{
#define STRAIN_SAMPLES 50
    int32_t acc_raw = 0;
    for (int i = 0; i < STRAIN_SAMPLES; i++) {
        int adc_raw;
        if (adc_oneshot_read(s_adc1_handle, STRAIN_ADC_CHANNEL, &adc_raw) != ESP_OK) {
            ESP_LOGW(TAG, "ADC0 read failed at sample %d", i);
            return 0.0f;
        }
        acc_raw += adc_raw;
    }
    int adc_raw = (int)(acc_raw / STRAIN_SAMPLES);
#undef STRAIN_SAMPLES

    float voltage_mv;
    if (s_adc1_calibrated) {
        int v_mv = 0;
        adc_cali_raw_to_voltage(s_adc1_cali_handle, adc_raw, &v_mv);
        voltage_mv = (float)v_mv;
    } else {
        voltage_mv = (float)adc_raw * (3300.0f / 4095.0f);
    }

    ESP_LOGI(TAG, "ADC raw (avg 15): %d -> %.2f mV", adc_raw, voltage_mv);
    float voltage_v = voltage_mv / 1000.0f;

    voltage_v = voltage_v - STRAIN_V_CC / 2.0f;

    ESP_LOGI(TAG, "ADC VirtualGND: %.4f V", voltage_v);

    float Vp = voltage_v / INA333_G;

    float num = 4.0f * Vp;
    float denom = STRAIN_GF * (2.0f * Vp + STRAIN_V_CC);
    float strain = -(num / denom) * 1.0e6f;
    ESP_LOGI(TAG, "Strain: %.2f uE", strain);
    return strain;
}

static int16_t get_temperature_value(void)
{
    float temp_c;
    if (tmp116_read_temperature(&s_tmp116, &temp_c) != TMP116_OK) {
        ESP_LOGW(TAG, "TMP116 read failed");
        return 0;
    }
    /* ZCL Temperature Measurement: int16_t in units of 0.01 °C */
    return (int16_t)(temp_c * 100.0f);
}

static void battery_update_cb(uint8_t param)
{
    float voltage_v = 0.0f;
    if (ina219_read_bus_voltage(&s_ina219, &voltage_v) != INA219_OK) {
        ESP_LOGW(TAG, "INA219 read failed — battery not updated");
        esp_zb_scheduler_alarm(battery_update_cb, 0, BATTERY_REPORT_INTERVAL_S * 1000);
        return;
    }

    float voltage_mv = voltage_v * 1000.0f;
    float pct = (voltage_mv - BATTERY_V_MIN_MV) / (BATTERY_V_MAX_MV - BATTERY_V_MIN_MV);
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 1.0f) pct = 1.0f;

    /* ZCL BatteryVoltage:             uint8, LSB = 100 mV  (e.g. 37 = 3.7 V) */
    /* ZCL BatteryPercentageRemaining: uint8, LSB = 0.5 %   (e.g. 200 = 100%) */
    uint8_t bat_v   = (uint8_t)(voltage_mv / 100.0f);
    uint8_t bat_pct = (uint8_t)(pct * 200.0f);

    esp_zb_zcl_set_attribute_val(SHM_ENDPOINT,
        ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_ID,
        &bat_v, false);

    esp_zb_zcl_set_attribute_val(SHM_ENDPOINT,
        ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID,
        &bat_pct, false);

    ESP_LOGI(TAG, "Battery: %.2fV  %u%% (%u/200)", voltage_v, bat_pct / 2, bat_pct);
    esp_zb_scheduler_alarm(battery_update_cb, 0, BATTERY_REPORT_INTERVAL_S * 1000);
}

static void deformation_update_cb(uint8_t param)
{
    float deformation = get_deformation_value();
    esp_zb_zcl_set_attribute_val(SHM_ENDPOINT,
        ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID,
        &deformation, false);
    ESP_LOGI(TAG, "Strain updated: %.2f uE", deformation);
    esp_zb_scheduler_alarm(deformation_update_cb, 0, STRAIN_REPORT_INTERVAL_S * 1000);
}

static void temp_update_cb(uint8_t param)
{
    int16_t temp = get_temperature_value();
    esp_zb_zcl_set_attribute_val(SHM_ENDPOINT,
        ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT,
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID,
        &temp, false);
    ESP_LOGI(TAG, "Temperature updated: %d (%.2f degC)", temp, temp / 100.0f);
    esp_zb_scheduler_alarm(temp_update_cb, 0, TEMP_REPORT_INTERVAL_S * 1000);
}

/* ============================================================================
 * ANALOG INPUT — Configure Reporting delta → hardware threshold
 * ============================================================================ */

/* Apply the reportable-change threshold (µε) received via Configure Reporting.
 * Called from log_all_reporting_configs_cb after the coordinator has had time
 * to send Configure Reporting and the stack has updated its reporting table. */
static void analog_input_configure_for_delta(float delta_ue)
{
    if (delta_ue <= 0.0f) {
        ESP_LOGI(TAG, "AnalogInput delta=0: every change will trigger a report");
    } else {
        ESP_LOGI(TAG, "AnalogInput reporting delta: %.2f uE", delta_ue);
    }
    /* TODO: translate delta_ue into a hardware threshold. */
}

static void log_reporting_config(uint16_t cluster_id, uint16_t attr_id, const char *label)
{
    esp_zb_zcl_attr_location_info_t loc = {
        .endpoint_id  = SHM_ENDPOINT,
        .cluster_id   = cluster_id,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .attr_id      = attr_id,
    };
    esp_zb_zcl_reporting_info_t *info = esp_zb_zcl_find_reporting_info(loc);
    if (info) {
        ESP_LOGI(TAG, "Configure Reporting (%s): min=%us max=%us",
                 label, info->u.send_info.min_interval, info->u.send_info.max_interval);
    } else {
        ESP_LOGW(TAG, "Configure Reporting (%s): NULL", label);
    }
}

/* Polls the ZBOSS reporting table every 10 s to detect when the coordinator
 * sends Configure Reporting. There is no server-side callback for this in the
 * Espressif SDK, so polling is the only option. */
static void log_all_reporting_configs_cb(uint8_t param)
{
    ESP_LOGI(TAG, "--- Reporting table poll ---");
    log_reporting_config(ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT,
                         ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID, "Temperature");
    log_reporting_config(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
                         ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_ID, "BatteryVoltage");
    log_reporting_config(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
                         ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID, "BatteryPct");
    log_reporting_config(ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
                         ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, "Strain");

    esp_zb_scheduler_alarm(log_all_reporting_configs_cb, 0, 10 * 1000);
}

static void register_reporting_info(void)
{
    esp_zb_zcl_reporting_info_t strain_report = {
        .direction    = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
        .ep           = SHM_ENDPOINT,
        .cluster_id   = ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .attr_id      = ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID,
        .u.send_info.min_interval     = STRAIN_REPORT_INTERVAL_S,
        .u.send_info.max_interval     = STRAIN_REPORT_INTERVAL_S,
        .u.send_info.def_min_interval = STRAIN_REPORT_INTERVAL_S,
        .u.send_info.def_max_interval = STRAIN_REPORT_INTERVAL_S,
        .u.send_info.delta.u32        = 0,
        .dst.profile_id               = ESP_ZB_AF_HA_PROFILE_ID,
    };
    ESP_LOGI(TAG, "update_reporting_info(Strain):      %s",
             esp_err_to_name(esp_zb_zcl_update_reporting_info(&strain_report)));

    esp_zb_zcl_reporting_info_t temp_report = {
        .direction    = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
        .ep           = SHM_ENDPOINT,
        .cluster_id   = ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .attr_id      = ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID,
        .u.send_info.min_interval     = TEMP_REPORT_INTERVAL_S,
        .u.send_info.max_interval     = TEMP_REPORT_INTERVAL_S,
        .u.send_info.def_min_interval = TEMP_REPORT_INTERVAL_S,
        .u.send_info.def_max_interval = TEMP_REPORT_INTERVAL_S,
        .u.send_info.delta.s16        = 0,
        .dst.profile_id               = ESP_ZB_AF_HA_PROFILE_ID,
    };
    ESP_LOGI(TAG, "update_reporting_info(Temperature): %s",
             esp_err_to_name(esp_zb_zcl_update_reporting_info(&temp_report)));

    esp_zb_zcl_reporting_info_t bat_v_report = {
        .direction    = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
        .ep           = SHM_ENDPOINT,
        .cluster_id   = ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .attr_id      = ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_ID,
        .u.send_info.min_interval     = BATTERY_REPORT_INTERVAL_S,
        .u.send_info.max_interval     = BATTERY_REPORT_INTERVAL_S,
        .u.send_info.def_min_interval = BATTERY_REPORT_INTERVAL_S,
        .u.send_info.def_max_interval = BATTERY_REPORT_INTERVAL_S,
        .u.send_info.delta.u8         = 0,
        .dst.profile_id               = ESP_ZB_AF_HA_PROFILE_ID,
    };
    ESP_LOGI(TAG, "update_reporting_info(BatteryV):    %s",
             esp_err_to_name(esp_zb_zcl_update_reporting_info(&bat_v_report)));

    esp_zb_zcl_reporting_info_t bat_pct_report = {
        .direction    = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
        .ep           = SHM_ENDPOINT,
        .cluster_id   = ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .attr_id      = ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID,
        .u.send_info.min_interval     = BATTERY_REPORT_INTERVAL_S,
        .u.send_info.max_interval     = BATTERY_REPORT_INTERVAL_S,
        .u.send_info.def_min_interval = BATTERY_REPORT_INTERVAL_S,
        .u.send_info.def_max_interval = BATTERY_REPORT_INTERVAL_S,
        .u.send_info.delta.u8         = 0,
        .dst.profile_id               = ESP_ZB_AF_HA_PROFILE_ID,
    };
    ESP_LOGI(TAG, "update_reporting_info(BatteryPct):  %s",
             esp_err_to_name(esp_zb_zcl_update_reporting_info(&bat_pct_report)));
}

/********************* Zigbee stack functions **************************/
static esp_err_t deferred_driver_init(void)
{
    light_driver_init(LIGHT_DEFAULT_OFF);
    return ESP_OK;
}

static void bdb_start_top_level_commissioning_cb(uint8_t mode_mask)
{
    ESP_RETURN_ON_FALSE(esp_zb_bdb_start_top_level_commissioning(mode_mask) == ESP_OK, , TAG, "Failed to start Zigbee commissioning");
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    uint32_t *p_sg_p       = signal_struct->p_app_signal;
    esp_err_t err_status = signal_struct->esp_err_status;
    esp_zb_app_signal_type_t sig_type = *p_sg_p;
    switch (sig_type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Initialize Zigbee stack");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err_status == ESP_OK) {
            register_reporting_info();
            ESP_LOGI(TAG, "Deferred driver initialization %s", deferred_driver_init() ? "failed" : "successful");
            ESP_LOGI(TAG, "Device started up in %s factory-reset mode", esp_zb_bdb_is_factory_new() ? "" : "non");
            if (esp_zb_bdb_is_factory_new()) {
                ESP_LOGI(TAG, "Start network steering");
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            } else {
                ESP_LOGI(TAG, "Device rebooted");
            }
        } else {
            /* commissioning failed */
            ESP_LOGW(TAG, "Failed to initialize Zigbee stack (status: %s)", esp_err_to_name(err_status));
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (err_status == ESP_OK) {
            esp_zb_ieee_addr_t extended_pan_id;
            esp_zb_get_extended_pan_id(extended_pan_id);
            ESP_LOGI(TAG, "Joined network successfully (Extended PAN ID: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x, PAN ID: 0x%04hx, Channel:%d, Short Address: 0x%04hx)",
                     extended_pan_id[7], extended_pan_id[6], extended_pan_id[5], extended_pan_id[4],
                     extended_pan_id[3], extended_pan_id[2], extended_pan_id[1], extended_pan_id[0],
                     esp_zb_get_pan_id(), esp_zb_get_current_channel(), esp_zb_get_short_address());
        } else {
            ESP_LOGI(TAG, "Network steering was not successful (status: %s)", esp_err_to_name(err_status));
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb, ESP_ZB_BDB_MODE_NETWORK_STEERING, 1000);
        }
        break;
    case ESP_ZB_COMMON_SIGNAL_CAN_SLEEP:
        ESP_LOGI(TAG, ">>> Going to sleep");
        esp_zb_sleep_now();
        ESP_LOGI(TAG, "<<< Woke up");
        break;
    default:
        ESP_LOGI(TAG, "ZDO signal: %s (0x%x), status: %s", esp_zb_zdo_signal_to_string(sig_type), sig_type,
                 esp_err_to_name(err_status));
        break;
    }
}

static esp_err_t zb_attribute_handler(const esp_zb_zcl_set_attr_value_message_t *message)
{
    esp_err_t ret = ESP_OK;
    bool light_state = 0;

    ESP_RETURN_ON_FALSE(message, ESP_FAIL, TAG, "Empty message");
    ESP_RETURN_ON_FALSE(message->info.status == ESP_ZB_ZCL_STATUS_SUCCESS, ESP_ERR_INVALID_ARG, TAG, "Received message: error status(%d)",
                        message->info.status);
    ESP_LOGI(TAG, "Received message: endpoint(%d), cluster(0x%x), attribute(0x%x), data size(%d)", message->info.dst_endpoint, message->info.cluster,
             message->attribute.id, message->attribute.data.size);
    if (message->info.dst_endpoint == SHM_ENDPOINT) {
        if (message->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_ON_OFF) {
            if (message->attribute.id == ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID && message->attribute.data.type == ESP_ZB_ZCL_ATTR_TYPE_BOOL) {
                light_state = message->attribute.data.value ? *(bool *)message->attribute.data.value : light_state;
                ESP_LOGI(TAG, "Light sets to %s", light_state ? "On" : "Off");
                light_driver_set_power(light_state);
            }
        }
        else {
            ESP_LOGW(TAG, "Unsupported cluster(0x%x)", message->info.cluster);
        }
    }
    return ret;
}

static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    esp_err_t ret = ESP_OK;
    switch (callback_id) {
    case ESP_ZB_CORE_SET_ATTR_VALUE_CB_ID: // Set attribute value, refer to esp_zb_zcl_set_attr_value_message_t
        ret = zb_attribute_handler((esp_zb_zcl_set_attr_value_message_t *)message);
        break;
    case ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID: // Read attribute response (fired when THIS device initiates a read as client)
    {
        esp_zb_zcl_cmd_read_attr_resp_message_t *read_attr_resp = (esp_zb_zcl_cmd_read_attr_resp_message_t *)message;
        ESP_LOGI(TAG, "Read attribute response: endpoint(%d), cluster(0x%x), status(%d)",
                 read_attr_resp->info.dst_endpoint,
                 read_attr_resp->info.cluster,
                 read_attr_resp->info.status);
        break;
    }
    case ESP_ZB_CORE_CMD_REPORT_CONFIG_RESP_CB_ID: // Response to a Configure Reporting we sent (client role only)
        break;
    case ESP_ZB_CORE_CMD_DEFAULT_RESP_CB_ID: {
        esp_zb_zcl_cmd_default_resp_message_t *dr =
            (esp_zb_zcl_cmd_default_resp_message_t *)message;
        ESP_LOGI(TAG, "Default resp: cluster=0x%04x resp_to_cmd=0x%02x status=%d src=0x%04x",
                 dr->info.cluster, dr->resp_to_cmd, dr->status_code,
                 dr->info.src_address.u.short_addr);
        break;
    }
    default:
        ESP_LOGW(TAG, "Receive Zigbee action(0x%x) callback", callback_id);
        break;
    }
    return ret;
}

/* ============================================================================
 * SLEEP / WAKEUP CALLBACKS (esp_pm, requires CONFIG_PM_ENABLE=y)
 * ============================================================================ */
static esp_err_t on_sleep(int64_t sleep_time_us, void *arg)
{
    ESP_LOGI(TAG, ">>> Going to sleep (max %lld us)", sleep_time_us);
    return ESP_OK;
}

static esp_err_t on_wakeup(int64_t sleep_time_us, void *arg)
{
    ESP_LOGI(TAG, "<<< Woke up (slept %lld us)", sleep_time_us);
    return ESP_OK;
}

static void esp_zb_task(void *pvParameters)
{
    /* Initialize Zigbee stack */
    esp_zb_cfg_t zb_nwk_cfg = ESP_ZB_ZED_CONFIG();
    esp_zb_init(&zb_nwk_cfg);
    esp_zb_sleep_enable(true);

    esp_pm_sleep_cbs_register_config_t sleep_cbs = {
        .enter_cb       = on_sleep,
        .exit_cb        = on_wakeup,
        .enter_cb_user_arg = NULL,
        .exit_cb_user_arg  = NULL,
        .enter_cb_prior = 0,
        .exit_cb_prior  = 0,
    };
    esp_pm_light_sleep_register_cbs(&sleep_cbs);

    esp_zb_cluster_list_t *cl = esp_zb_zcl_cluster_list_create();

    /* Analog Input (0x000C) - Deformation */
    esp_zb_analog_input_cluster_cfg_t analogi_cfg = {
        .out_of_service = false,
        .present_value  = 0.0f,
        .status_flags   = 0,
    };
    esp_zb_attribute_list_t *analogi = esp_zb_analog_input_cluster_create(&analogi_cfg);
        char desc[] = "\x09""Strain uE";
    esp_zb_analog_input_cluster_add_attr(analogi,
        ESP_ZB_ZCL_ATTR_ANALOG_INPUT_DESCRIPTION_ID, desc);
    uint16_t units = 95; /* BACnet: other */
    esp_zb_analog_input_cluster_add_attr(analogi,
        ESP_ZB_ZCL_ATTR_ANALOG_INPUT_ENGINEERING_UNITS_ID, &units);
    esp_zb_cluster_list_add_analog_input_cluster(cl, analogi, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* Temperature Measurement (0x0402) */
    esp_zb_temperature_meas_cluster_cfg_t temp_cfg = {
        .measured_value = 2200,
        .min_value      = -4000,
        .max_value      = 12500,
    };
    esp_zb_cluster_list_add_temperature_meas_cluster(cl,
        esp_zb_temperature_meas_cluster_create(&temp_cfg),
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* On/Off Light (0x0006) */
    esp_zb_on_off_light_cfg_t light_cfg = ESP_ZB_DEFAULT_ON_OFF_LIGHT_CONFIG();
    esp_zb_cluster_list_add_on_off_cluster(cl,
        esp_zb_on_off_cluster_create(&light_cfg.on_off_cfg),
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* Power Configuration (0x0001) — battery level via INA219 */
    esp_zb_power_config_cluster_cfg_t pwr_cfg = { 0 };
    esp_zb_attribute_list_t *pwr = esp_zb_power_config_cluster_create(&pwr_cfg);
    uint8_t bat_v_init   = (uint8_t)(BATTERY_V_MAX_MV / 100.0f);  /* assume full at boot */
    uint8_t bat_pct_init = 200;
    esp_zb_power_config_cluster_add_attr(pwr,
        ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_ID, &bat_v_init);
    esp_zb_power_config_cluster_add_attr(pwr,
        ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID, &bat_pct_init);
    esp_zb_cluster_list_add_power_config_cluster(cl, pwr, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

    /* --- Endpoint creation --- */
    esp_zb_ep_list_t *ep_list = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t ep_cfg = {
        .endpoint         = SHM_ENDPOINT,
        .app_profile_id   = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id    = ESP_ZB_HA_CUSTOM_ATTR_DEVICE_ID,
        .app_device_version = 0,
    };
    esp_zb_ep_list_add_ep(ep_list, cl, ep_cfg);
    esp_zb_device_register(ep_list);
    
    ESP_LOGI(TAG, "EP %d registered: AnalogInput + Temperature + OnOffLight", SHM_ENDPOINT);

    /* Registers the core action handler */
    esp_zb_core_action_handler_register(zb_action_handler);

    /* Sets the primary network channel */
    esp_zb_set_primary_network_channel_set(ESP_ZB_PRIMARY_CHANNEL_MASK);

    /* Read sensors just before the first report fires */
    esp_zb_scheduler_alarm(deformation_update_cb, 0, STRAIN_REPORT_INTERVAL_S * 1000 - STRAIN_READ_ADVANCE_MS);
    esp_zb_scheduler_alarm(temp_update_cb, 0, TEMP_REPORT_INTERVAL_S * 1000 - TEMP_READ_ADVANCE_MS);
    esp_zb_scheduler_alarm(battery_update_cb, 0, BATTERY_REPORT_INTERVAL_S * 1000);

    esp_zb_scheduler_alarm(log_all_reporting_configs_cb, 0, 10 * 1000);


    /* Starts the Zigbee stack */
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

void app_main(void)
{
    esp_zb_platform_config_t config = {
        .radio_config = ESP_ZB_DEFAULT_RADIO_CONFIG(),
        .host_config = ESP_ZB_DEFAULT_HOST_CONFIG(),
    };
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_zb_platform_config(&config));

    ESP_LOGI(TAG, "================================");
    ESP_LOGI(TAG, " Structure Health Monitoring");
    ESP_LOGI(TAG, " -> Strain Gauge INA333 + TMP116");
    ESP_LOGI(TAG, " Zigbee 3.0 / ESP32-C6");
    ESP_LOGI(TAG, " ESP-IDF v6.0");
    ESP_LOGI(TAG, "================================");

    /* ----- I2C bus (SCL=GPIO5, SDA=GPIO4) ----- */
    i2c_master_bus_config_t i2c_bus_config = {
        .clk_source             = I2C_CLK_SRC_DEFAULT,
        .i2c_port               = 0,
        .scl_io_num             = I2C_MASTER_SCL_IO,
        .sda_io_num             = I2C_MASTER_SDA_IO,
        .glitch_ignore_cnt      = 7,
        .flags.enable_internal_pullup = false,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, &s_i2c_bus));

    /* ----- GPIO2 ISR ----- */
    gpio2_init();

    /* ----- MCP4724 DAC — sets bridge excitation voltage ----- */
    if (mcp4724_init(&s_mcp4724, s_i2c_bus, 0x60, 3.3f) == MCP4724_OK &&
        mcp4724_check(&s_mcp4724) == MCP4724_OK) {
        // Set to the middle of ADC full scale to allow for bidirectional
        // strain measurement. Full rectifier.
        mcp4724_set_voltage(&s_mcp4724, 3.0f*(STRAIN_V_CC / 4.0f));
        ESP_LOGI(TAG, "MCP4724 ready, Vcc=%.1fV", STRAIN_V_CC / 1000.0f);
    } else {
        ESP_LOGW(TAG, "MCP4724 not found at 0x60");
    }

    /* ----- INA219 PSU monitor ----- */
    if (ina219_init(&s_ina219, s_i2c_bus, 0x40, 0.1f, 3.2f) == INA219_OK) {
        s_ina219.bus_voltage_offset_v = 4.391f - 4.432f;
        vTaskDelay(pdMS_TO_TICKS(10));  /* allow device to settle after calibration write */
        if (ina219_configure(&s_ina219, INA219_RANGE_32V, INA219_GAIN_80mV, INA219_RES_12BIT_1S) == INA219_OK) {
            ESP_LOGI(TAG, "INA219 ready");
        } else {
            ESP_LOGW(TAG, "INA219 configure failed — bus voltage reads may be unavailable");
        }
    } else {
        ESP_LOGW(TAG, "INA219 not found at 0x40");
    }

    /* ----- TMP116 temperature sensor ----- */
    if (tmp116_init(&s_tmp116, s_i2c_bus, 0x48) == TMP116_OK) {
        tmp116_configure(&s_tmp116, TMP116_RES_14BIT, TMP116_CONVERT_MODE_CONTINUOUS);
        ESP_LOGI(TAG, "TMP116 ready");
    } else {
        ESP_LOGW(TAG, "TMP116 not found at 0x48");
    }

    /* ----- ADC1 Channel 0 — strain bridge output ----- */
    adc_oneshot_unit_init_cfg_t adc_init = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&adc_init, &s_adc1_handle));
    adc_oneshot_chan_cfg_t adc_chan = {
        .atten    = STRAIN_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc1_handle, STRAIN_ADC_CHANNEL, &adc_chan));
    s_adc1_calibrated = sensors_adc_calibration_init(ADC_UNIT_1, STRAIN_ADC_CHANNEL,
                                                      STRAIN_ADC_ATTEN, &s_adc1_cali_handle);

    xTaskCreate(esp_zb_task, "Zigbee_main", 4096, NULL, 5, NULL);
}
