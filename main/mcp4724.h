#ifndef MCP4724_H
#define MCP4724_H

#include <stdint.h>
#include "driver/i2c_master.h"

typedef enum {
    MCP4724_OK            =  0,
    MCP4724_ERR_I2C       = -1,
    MCP4724_ERR_RANGE     = -2,
    MCP4724_ERR_NULL      = -3,
    MCP4724_ERR_NOT_FOUND = -4,  /* el dispositivo no parece un MCP4724 */
} MCP4724_Status;

typedef enum {
    MCP4724_PD_NORMAL = 0x00,
    MCP4724_PD_1K     = 0x01,
    MCP4724_PD_100K   = 0x02,
    MCP4724_PD_500K   = 0x03,
} MCP4724_PowerDown;

typedef struct {
    i2c_master_dev_handle_t dev_handle;
    float                   vdd;
} MCP4724;

/*
 * Registra el dispositivo en el bus I2C y guarda el handle internamente.
 *   bus   : bus ya inicializado con i2c_new_master_bus()
 *   addr  : dirección 7-bit del MCP4724 (0x60–0x67)
 *   vdd_v : tensión de alimentación en voltios; define el techo de Vout
 */
MCP4724_Status mcp4724_init(MCP4724 *dev, i2c_master_bus_handle_t bus,
                             uint8_t addr, float vdd_v);

/* Escribe un código crudo de 12 bits (0–4095). Vout = raw/4095 * VDD */
MCP4724_Status mcp4724_set_raw(MCP4724 *dev, uint16_t raw, MCP4724_PowerDown pd);

/* Convierte voltage_v a código y lo aplica. voltage_v debe estar en [0, vdd]. */
MCP4724_Status mcp4724_set_voltage(MCP4724 *dev, float voltage_v);

/* Igual que mcp4724_set_voltage, pero además persiste el valor en EEPROM. */
MCP4724_Status mcp4724_set_voltage_eeprom(MCP4724 *dev, float voltage_v);

MCP4724_Status mcp4724_power_down(MCP4724 *dev, MCP4724_PowerDown pd);
MCP4724_Status mcp4724_power_up(MCP4724 *dev);

/*
 * Lee 5 bytes del dispositivo y valida el byte de estado.
 * Bits [5:4] y [1:0] son fijos en 0 en el MCP4724 (device code).
 * Retorna MCP4724_OK si el dispositivo responde y parece un MCP4724.
 * Retorna MCP4724_ERR_NOT_FOUND si el byte de estado no coincide.
 * Retorna MCP4724_ERR_I2C si no hay ACK (dirección incorrecta/sin dispositivo).
 */
MCP4724_Status mcp4724_check(MCP4724 *dev);

#endif /* MCP4724_H */
