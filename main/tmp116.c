#include "tmp116.h"
#include "esp_log.h"

#define I2C_TIMEOUT_MS              10
#define TMP116_REG_TEMP_RESULT      0x00
#define TMP116_REG_CONFIG           0x01
#define TMP116_REG_T_LOW            0x02
#define TMP116_REG_T_HIGH           0x03
#define TMP116_REG_DEVICE_ID        0x0E
#define TMP116_REG_MANUFACTURER_ID  0x0F

#define TMP116_DEVICE_ID            0x1150
#define TMP116_MANUFACTURER_ID      0x5449

#define TMP116_CONFIG_MODE_MASK     0x0300
#define TMP116_CONFIG_RES_MASK      0x0070

static const char *TAG = "TMP116";

/* Funciones auxiliares para I2C */
static TMP116_Status i2c_read_register(TMP116 *dev, uint8_t reg, uint16_t *value)
{
    uint8_t buf[2];
    esp_err_t err = i2c_master_transmit(dev->dev_handle, &reg, 1, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C write register addr error: 0x%x", err);
        return TMP116_ERR_I2C;
    }
    err = i2c_master_receive(dev->dev_handle, buf, 2, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C read error: 0x%x", err);
        return TMP116_ERR_I2C;
    }
    *value = (uint16_t)((buf[0] << 8) | buf[1]);
    return TMP116_OK;
}

static TMP116_Status i2c_write_register(TMP116 *dev, uint8_t reg, uint16_t value)
{
    uint8_t buf[3];
    buf[0] = reg;
    buf[1] = (uint8_t)(value >> 8);
    buf[2] = (uint8_t)(value & 0xFF);
    esp_err_t err = i2c_master_transmit(dev->dev_handle, buf, 3, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C write error: 0x%x", err);
        return TMP116_ERR_I2C;
    }
    return TMP116_OK;
}

/* Convierte el valor raw de 16 bits signed a temperatura en °C */
static float convert_raw_to_celsius(uint16_t raw)
{
    /* El TMP116 usa 16-bit signed en los bits [15:0]
     * LSB = 0.0078125°C (1/128°C) para resolución máxima
     * Los primeros 8 bits son parte entera, los últimos 8 bits son fraccionarios */
    int16_t signed_val = (int16_t)raw;
    return (float)signed_val / 128.0f;  /* Conversión a °C */
}

TMP116_Status tmp116_init(TMP116 *dev, i2c_master_bus_handle_t bus, uint8_t addr)
{
    if (!dev) return TMP116_ERR_NULL;

    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr,
        .scl_speed_hz    = 100000,
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &dev->dev_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add device to I2C bus");
        return TMP116_ERR_I2C;
    }

    ESP_LOGI(TAG, "TMP116 initialized at 0x%02X", addr);
    return TMP116_OK;
}

TMP116_Status tmp116_configure(TMP116 *dev, TMP116_Resolution res, TMP116_ConversionMode mode)
{
    if (!dev) return TMP116_ERR_NULL;

    /* Lee la configuración actual */
    uint16_t config;
    TMP116_Status status = i2c_read_register(dev, TMP116_REG_CONFIG, &config);
    if (status != TMP116_OK) {
        ESP_LOGE(TAG, "Failed to read configuration register");
        return status;
    }

    /* Limpia los bits de modo y resolución */
    config &= ~TMP116_CONFIG_MODE_MASK;
    config &= ~TMP116_CONFIG_RES_MASK;

    /* Configura modo de conversión (bits [9:8]) */
    config |= (uint16_t)((mode & 0x03) << 8);

    /* Configura resolución (bits [6:4]) */
    config |= (uint16_t)((res & 0x07) << 4);

    status = i2c_write_register(dev, TMP116_REG_CONFIG, config);
    if (status != TMP116_OK) {
        ESP_LOGE(TAG, "Failed to write configuration register");
        return status;
    }

    ESP_LOGI(TAG, "TMP116 configured: mode=%d, resolution=%d", mode, res);
    return TMP116_OK;
}

TMP116_Status tmp116_read_temperature(TMP116 *dev, float *temp_c)
{
    if (!dev || !temp_c) return TMP116_ERR_NULL;

    uint16_t raw;
    TMP116_Status status = i2c_read_register(dev, TMP116_REG_TEMP_RESULT, &raw);
    if (status != TMP116_OK) return status;

    *temp_c = convert_raw_to_celsius(raw);
    return TMP116_OK;
}

TMP116_Status tmp116_read_temperature_f(TMP116 *dev, float *temp_f)
{
    if (!dev || !temp_f) return TMP116_ERR_NULL;

    float temp_c;
    TMP116_Status status = tmp116_read_temperature(dev, &temp_c);
    if (status != TMP116_OK) return status;

    *temp_f = (temp_c * 9.0f / 5.0f) + 32.0f;
    return TMP116_OK;
}

TMP116_Status tmp116_check(TMP116 *dev)
{
    if (!dev) return TMP116_ERR_NULL;

    uint16_t device_id;
    TMP116_Status status = i2c_read_register(dev, TMP116_REG_DEVICE_ID, &device_id);
    if (status != TMP116_OK) return status;

    /* Verifica que el device ID sea el correcto (0x1150 para TMP116) */
    if (device_id != TMP116_DEVICE_ID) {
        ESP_LOGW(TAG, "Device ID mismatch: expected 0x%04X, got 0x%04X", TMP116_DEVICE_ID, device_id);
        return TMP116_ERR_NOT_FOUND;
    }

    ESP_LOGI(TAG, "TMP116 verified: Device ID = 0x%04X", device_id);
    return TMP116_OK;
}
