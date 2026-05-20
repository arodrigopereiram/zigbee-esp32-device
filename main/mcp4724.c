#include "mcp4724.h"

#define MCP4724_DAC_MAX       4095u
#define CMD_FAST_WRITE        0x00u
#define CMD_WRITE_DAC_EEPROM  0x60u
#define I2C_TIMEOUT_MS        10

static uint16_t voltage_to_raw(float voltage_v, float vdd_v)
{
    float ratio = voltage_v / vdd_v;
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;
    uint32_t raw = (uint32_t)(ratio * MCP4724_DAC_MAX + 0.5f);
    if (raw > MCP4724_DAC_MAX) raw = MCP4724_DAC_MAX;
    return (uint16_t)raw;
}

static MCP4724_Status transmit(MCP4724 *dev, const uint8_t *buf, size_t len)
{
    esp_err_t err = i2c_master_transmit(dev->dev_handle, buf, len, I2C_TIMEOUT_MS);
    return (err == ESP_OK) ? MCP4724_OK : MCP4724_ERR_I2C;
}

MCP4724_Status mcp4724_init(MCP4724 *dev, i2c_master_bus_handle_t bus,
                             uint8_t addr, float vdd_v)
{
    if (!dev) return MCP4724_ERR_NULL;
    dev->vdd = vdd_v;
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr,
        .scl_speed_hz    = 400000,
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &dev->dev_handle);
    return (err == ESP_OK) ? MCP4724_OK : MCP4724_ERR_I2C;
}

MCP4724_Status mcp4724_set_raw(MCP4724 *dev, uint16_t raw, MCP4724_PowerDown pd)
{
    if (!dev) return MCP4724_ERR_NULL;
    if (raw > MCP4724_DAC_MAX) return MCP4724_ERR_RANGE;

    /* Fast-write: 2 bytes (datasheet §5.6.1)
     * Byte 0: C2=0 C1=0 PD1 PD0 D11 D10 D9 D8
     * Byte 1: D7..D0 */
    uint8_t buf[2];
    buf[0] = (uint8_t)(CMD_FAST_WRITE | ((pd & 0x03u) << 4) | ((raw >> 8) & 0x0Fu));
    buf[1] = (uint8_t)(raw & 0xFFu);
    return transmit(dev, buf, 2);
}

MCP4724_Status mcp4724_set_voltage(MCP4724 *dev, float voltage_v)
{
    if (!dev) return MCP4724_ERR_NULL;
    if (voltage_v < 0.0f || voltage_v > dev->vdd) return MCP4724_ERR_RANGE;
    return mcp4724_set_raw(dev, voltage_to_raw(voltage_v, dev->vdd), MCP4724_PD_NORMAL);
}

MCP4724_Status mcp4724_set_voltage_eeprom(MCP4724 *dev, float voltage_v)
{
    if (!dev) return MCP4724_ERR_NULL;
    if (voltage_v < 0.0f || voltage_v > dev->vdd) return MCP4724_ERR_RANGE;

    uint16_t raw = voltage_to_raw(voltage_v, dev->vdd);
    /* Write DAC + EEPROM: 3 bytes (datasheet §5.6.3)
     * Byte 0: C2=1 C1=1 C0=0 x PD1 PD0 x x  → 0x60 | (pd<<1)
     * Byte 1: D11..D4
     * Byte 2: D3..D0 0 0 0 0 */
    uint8_t buf[3];
    buf[0] = (uint8_t)(CMD_WRITE_DAC_EEPROM | ((MCP4724_PD_NORMAL & 0x03u) << 1));
    buf[1] = (uint8_t)((raw >> 4) & 0xFFu);
    buf[2] = (uint8_t)((raw & 0x0Fu) << 4);
    return transmit(dev, buf, 3);
}

MCP4724_Status mcp4724_power_down(MCP4724 *dev, MCP4724_PowerDown pd)
{
    if (!dev) return MCP4724_ERR_NULL;
    if (pd == MCP4724_PD_NORMAL) return MCP4724_OK;
    return mcp4724_set_raw(dev, 0, pd);
}

MCP4724_Status mcp4724_power_up(MCP4724 *dev)
{
    if (!dev) return MCP4724_ERR_NULL;
    return mcp4724_set_raw(dev, 0, MCP4724_PD_NORMAL);
}

MCP4724_Status mcp4724_check(MCP4724 *dev)
{
    if (!dev) return MCP4724_ERR_NULL;

    uint8_t buf[5];
    esp_err_t err = i2c_master_receive(dev->dev_handle, buf, sizeof(buf), I2C_TIMEOUT_MS);
    if (err != ESP_OK) return MCP4724_ERR_I2C;

    /* Bits [5:4] y [1:0] del byte de estado son siempre 0 en el MCP4724.
     * Cualquier otro valor indica que hay otro dispositivo en esa dirección. */
    if ((buf[0] & 0x33u) != 0x00u) return MCP4724_ERR_NOT_FOUND;

    return MCP4724_OK;
}
