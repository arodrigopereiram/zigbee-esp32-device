#ifndef INA219_H
#define INA219_H

#include <stdint.h>
#include "driver/i2c_master.h"

typedef enum {
    INA219_OK            =  0,
    INA219_ERR_I2C       = -1,
    INA219_ERR_RANGE     = -2,
    INA219_ERR_NULL      = -3,
    INA219_ERR_NOT_FOUND = -4,
} INA219_Status;

typedef enum {
    INA219_RANGE_16V  = 0,
    INA219_RANGE_32V  = 1,
} INA219_BusRange;

typedef enum {
    INA219_GAIN_40mV   = 0,  /* ± 40 mV shunt voltage range */
    INA219_GAIN_80mV   = 1,  /* ± 80 mV shunt voltage range */
    INA219_GAIN_160mV  = 2,  /* ± 160 mV shunt voltage range */
    INA219_GAIN_320mV  = 3,  /* ± 320 mV shunt voltage range */
} INA219_ShuntGain;

typedef enum {
    INA219_RES_9BIT_1S    = 0,   /* 9-bit resolution, 1 sample */
    INA219_RES_10BIT_1S   = 1,   /* 10-bit resolution, 1 sample */
    INA219_RES_11BIT_1S   = 2,   /* 11-bit resolution, 1 sample */
    INA219_RES_12BIT_1S   = 3,   /* 12-bit resolution, 1 sample */
    INA219_RES_12BIT_2S   = 9,   /* 12-bit resolution, 2 samples */
    INA219_RES_12BIT_4S   = 10,  /* 12-bit resolution, 4 samples */
    INA219_RES_12BIT_8S   = 11,  /* 12-bit resolution, 8 samples */
    INA219_RES_12BIT_16S  = 12,  /* 12-bit resolution, 16 samples */
    INA219_RES_12BIT_32S  = 13,  /* 12-bit resolution, 32 samples */
    INA219_RES_12BIT_64S  = 14,  /* 12-bit resolution, 64 samples */
    INA219_RES_12BIT_128S = 15,  /* 12-bit resolution, 128 samples */
} INA219_Resolution;

typedef struct {
    i2c_master_dev_handle_t dev_handle;
    float                   shunt_resistor_ohms;  /* Resistencia shunt en ohmios */
    float                   current_lsb;          /* Corriente por LSB (A/bit) */
    float                   bus_voltage_offset_v; /* Offset de calibración (referencia - medido) */
} INA219;

/* Inicializa el dispositivo INA219 en el bus I2C.
 * addr         : dirección 7-bit del INA219 (0x40–0x4F, típico 0x40)
 * shunt_ohms   : resistencia shunt en ohmios (e.g. 0.1, 0.01)
 * max_current  : corriente máxima esperada en amperios
 */
INA219_Status ina219_init(INA219 *dev, i2c_master_bus_handle_t bus,
                          uint8_t addr, float shunt_ohms, float max_current);

/* Configura el rango del bus, ganancia del shunt, y resolución.
 */
INA219_Status ina219_configure(INA219 *dev, INA219_BusRange range,
                                INA219_ShuntGain gain, INA219_Resolution res);

/* Lee y retorna el voltaje del bus (V).
 */
INA219_Status ina219_read_bus_voltage(INA219 *dev, float *voltage_v);

/* Lee y retorna la corriente (A).
 */
INA219_Status ina219_read_current(INA219 *dev, float *current_a);

/* Lee y retorna la potencia (W).
 */
INA219_Status ina219_read_power(INA219 *dev, float *power_w);

/* Lee el voltaje del shunt (V) sin conversión.
 */
INA219_Status ina219_read_shunt_voltage(INA219 *dev, float *voltage_v);

/* Verifica que el dispositivo sea un INA219.
 */
INA219_Status ina219_check(INA219 *dev);

#endif /* INA219_H */
