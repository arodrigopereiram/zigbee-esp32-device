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
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "ha/esp_zigbee_ha_standard.h"
#include "esp_zigbee_attribute.h"
#include "zcl_utility.h"
#include "esp_zb_device.h"

#if !defined ZB_ED_ROLE
#error Define ZB_ED_ROLE in idf.py menuconfig to compile light (End Device) source code.
#endif

static const char *TAG = "ESP_TFM_ZB_DEVICE";

/* ============================================================================
 * CONFIGURATION
 * ============================================================================ */
#define MANUFACTURER_NAME       "\x09""UOC"
#define MODEL_IDENTIFIER        "\x10""SHM_ESP32C6_v0.01"
#define SHM_ENDPOINT            26 /* Endpoint for Structure Health Monitoring 
                                        (arbitrary) */

#define STRAIN_REPORT_INTERVAL_S 60  /* report strain every N seconds */
#define STRAIN_READ_ADVANCE_MS   500 /* read strain sensor this many ms before report */
#define TEMP_REPORT_INTERVAL_S  60  /* report temperature every N seconds */
#define TEMP_READ_ADVANCE_MS    500  /* read sensor this many ms before report */

static float get_deformation_value(void)
{
    /* TODO: replace with real strain gauge read */
    static float simulated = 100.0f;
    simulated += 12.5f;
    return simulated;
}

static void deformation_update_cb(uint8_t param)
{
    float deformation = get_deformation_value();
    esp_zb_zcl_set_attribute_val(SHM_ENDPOINT,
        ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID,
        &deformation, false);
    ESP_LOGI(TAG, "Deformation updated: %.2f uE", deformation);
    esp_zb_scheduler_alarm(deformation_update_cb, 0, STRAIN_REPORT_INTERVAL_S * 1000);
}

static int16_t get_temperature_value(void)
{
    /* TODO: replace with real sensor read */
    static int16_t simulated = 2200;
    simulated += 10;
    return simulated;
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

/********************* Define functions **************************/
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
    default:
        ESP_LOGW(TAG, "Receive Zigbee action(0x%x) callback", callback_id);
        break;
    }
    return ret;
}

static void esp_zb_task(void *pvParameters)
{
    /* Initialize Zigbee stack */
    esp_zb_cfg_t zb_nwk_cfg = ESP_ZB_ZED_CONFIG();
    esp_zb_init(&zb_nwk_cfg);
    esp_zb_sleep_enable(true);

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

    /* Configure ZCL reporting for temperature every TEMP_REPORT_INTERVAL_S seconds */
    esp_zb_zcl_reporting_info_t temp_report = {
        .direction    = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI,
        .ep           = SHM_ENDPOINT,
        .cluster_id   = ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .attr_id      = ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID,
        .u.send_info.min_interval = TEMP_REPORT_INTERVAL_S,
        .u.send_info.max_interval = TEMP_REPORT_INTERVAL_S,
        .u.send_info.delta.s16    = 0,
    };
    esp_zb_zcl_update_reporting_info(&temp_report);

    /* Read sensors just before the first report fires */
    esp_zb_scheduler_alarm(deformation_update_cb, 0, STRAIN_REPORT_INTERVAL_S * 1000 - STRAIN_READ_ADVANCE_MS);
    esp_zb_scheduler_alarm(temp_update_cb, 0, TEMP_REPORT_INTERVAL_S * 1000 - TEMP_READ_ADVANCE_MS);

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
    ESP_LOGI(TAG, " -> Strain Gauge Sensor");
    ESP_LOGI(TAG, " Zigbee 3.0 / ESP32-C6");
    ESP_LOGI(TAG, " ESP-IDF v6.0");
    ESP_LOGI(TAG, "================================");

    xTaskCreate(esp_zb_task, "Zigbee_main", 4096, NULL, 5, NULL);
}
