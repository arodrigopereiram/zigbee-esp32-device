#include "ina219.h"
#include "esp_log.h"

#define I2C_TIMEOUT_MS              10
#define INA219_REG_CONFIG           0x00
#define INA219_REG_SHUNT_VOLTAGE    0x01
#define INA219_REG_BUS_VOLTAGE      0x02
#define INA219_REG_POWER            0x03
#define INA219_REG_CURRENT          0x04
#define INA219_REG_CALIBRATION      0x05

#define INA219_CONFIG_RESET         0x8000
#define INA219_CONFIG_MODE_MASK     0x0007
#define INA219_CONFIG_MODE_CONTINUOUS_BOTH 0x0007

static const char *TAG = "INA219";

/* Funciones auxiliares para I2C */
static INA219_Status i2c_read_register(INA219 *dev, uint8_t reg, uint16_t *value)
{
    uint8_t buf[2];
    esp_err_t err = i2c_master_transmit(dev->dev_handle, &reg, 1, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C write register addr error: 0x%x", err);
        return INA219_ERR_I2C;
    }
    err = i2c_master_receive(dev->dev_handle, buf, 2, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C read error: 0x%x", err);
        return INA219_ERR_I2C;
    }
    *value = (uint16_t)((buf[0] << 8) | buf[1]);
    return INA219_OK;
}

static INA219_Status i2c_write_register(INA219 *dev, uint8_t reg, uint16_t value)
{
    uint8_t buf[3];
    buf[0] = reg;
    buf[1] = (uint8_t)(value >> 8);
    buf[2] = (uint8_t)(value & 0xFF);
    esp_err_t err = i2c_master_transmit(dev->dev_handle, buf, 3, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C write error: 0x%x", err);
        return INA219_ERR_I2C;
    }
    return INA219_OK;
}

/* Convierte dos16 signed a float */
static float convert_s16_to_float(uint16_t raw)
{
    int16_t signed_val = (int16_t)raw;
    return (float)signed_val;
}

INA219_Status ina219_init(INA219 *dev, i2c_master_bus_handle_t bus,
                          uint8_t addr, float shunt_ohms, float max_current)
{
    if (!dev) return INA219_ERR_NULL;

    dev->shunt_resistor_ohms = shunt_ohms;
    dev->bus_voltage_offset_v = 0.0f;

    /* Calcula el LSB de corriente:
     * current_lsb = max_current / 2^15 (para aprovechar el rango 16-bit signed) */
    dev->current_lsb = max_current / 32768.0f;

    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr,
        .scl_speed_hz    = 100000,
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &dev->dev_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add device to I2C bus");
        return INA219_ERR_I2C;
    }

    /* Calcula y escribe el valor de calibración */
    uint16_t cal_value = (uint16_t)(0.04096f / (dev->current_lsb * shunt_ohms));
    INA219_Status status = i2c_write_register(dev, INA219_REG_CALIBRATION, cal_value);
    if (status != INA219_OK) {
        ESP_LOGE(TAG, "Failed to write calibration register");
        return status;
    }

    ESP_LOGI(TAG, "INA219 initialized at 0x%02X (shunt=%.3fΩ, current_lsb=%.6fA)",
             addr, shunt_ohms, dev->current_lsb);
    return INA219_OK;
}

INA219_Status ina219_configure(INA219 *dev, INA219_BusRange range,
                                INA219_ShuntGain gain, INA219_Resolution res)
{
    if (!dev) return INA219_ERR_NULL;

    /* Construye el registro de configuración:
     * Bits [15:13]: Reservado
     * Bits [12]: Bus voltage range (1 = 32V, 0 = 16V)
     * Bits [11:9]: PGA gain (Shunt voltage range)
     * Bits [8:4]: Bus voltage resolution and averaging
     * Bits [3:0]: Shunt voltage resolution, current, averaging */

    uint16_t config = INA219_CONFIG_MODE_CONTINUOUS_BOTH;  /* Modo continuo */
    config |= (uint16_t)((range & 1) << 13);
    config |= (uint16_t)((gain & 3) << 11);
    config |= (uint16_t)((res & 0x0F) << 7);   /* BADC bits [10:7] */
    config |= (uint16_t)((res & 0x0F) << 3);   /* SADC bits [6:3]  */

    INA219_Status status = i2c_write_register(dev, INA219_REG_CONFIG, config);
    if (status != INA219_OK) {
        ESP_LOGE(TAG, "Failed to write configuration register");
        return status;
    }

    ESP_LOGI(TAG, "INA219 configured: range=%d, gain=%d, res=%d", range, gain, res);
    return INA219_OK;
}

INA219_Status ina219_read_bus_voltage(INA219 *dev, float *voltage_v)
{
    if (!dev || !voltage_v) return INA219_ERR_NULL;

    uint16_t raw;
    INA219_Status status = i2c_read_register(dev, INA219_REG_BUS_VOLTAGE, &raw);
    if (status != INA219_OK) return status;

    /* Bit 0 es el flag de overflow. Bits [15:3] contienen el voltaje.
     * LSB = 4 mV para rango 0–16V */
    uint16_t voltage_raw = (raw >> 3) & 0x1FFF;  /* 13 bits */
    *voltage_v = (float)voltage_raw * 0.004f + dev->bus_voltage_offset_v;
    return INA219_OK;
}

INA219_Status ina219_read_shunt_voltage(INA219 *dev, float *voltage_v)
{
    if (!dev || !voltage_v) return INA219_ERR_NULL;

    uint16_t raw;
    INA219_Status status = i2c_read_register(dev, INA219_REG_SHUNT_VOLTAGE, &raw);
    if (status != INA219_OK) return status;

    /* Signed 16-bit value. LSB = 10 uV */
    float shunt_voltage_uv = convert_s16_to_float(raw) * 10.0f;
    *voltage_v = shunt_voltage_uv / 1e6f;  /* Convierte a voltios */
    return INA219_OK;
}

INA219_Status ina219_read_current(INA219 *dev, float *current_a)
{
    if (!dev || !current_a) return INA219_ERR_NULL;

    uint16_t raw;
    INA219_Status status = i2c_read_register(dev, INA219_REG_CURRENT, &raw);
    if (status != INA219_OK) return status;

    /* Signed 16-bit value. LSB definido por calibración */
    *current_a = convert_s16_to_float(raw) * dev->current_lsb;
    return INA219_OK;
}

INA219_Status ina219_read_power(INA219 *dev, float *power_w)
{
    if (!dev || !power_w) return INA219_ERR_NULL;

    uint16_t raw;
    INA219_Status status = i2c_read_register(dev, INA219_REG_POWER, &raw);
    if (status != INA219_OK) return status;

    /* Unsigned 16-bit value. LSB = 20 * current_lsb (típicamente 20 mW) */
    float power_lsb = 20.0f * dev->current_lsb;
    *power_w = (float)raw * power_lsb;
    return INA219_OK;
}

INA219_Status ina219_check(INA219 *dev)
{
    if (!dev) return INA219_ERR_NULL;

    uint16_t config;
    INA219_Status status = i2c_read_register(dev, INA219_REG_CONFIG, &config);
    if (status != INA219_OK) return status;

    /* Verifica que el dispositivo responda */
    ESP_LOGI(TAG, "INA219 config register: 0x%04X", config);
    return INA219_OK;
}
