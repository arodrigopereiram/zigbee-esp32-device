#ifndef TMP116_H
#define TMP116_H

#include <stdint.h>
#include "driver/i2c_master.h"

typedef enum {
    TMP116_OK            =  0,
    TMP116_ERR_I2C       = -1,
    TMP116_ERR_RANGE     = -2,
    TMP116_ERR_NULL      = -3,
    TMP116_ERR_NOT_FOUND = -4,
} TMP116_Status;

typedef enum {
    TMP116_RES_8BIT   = 0,   /* 0.5°C resolution */
    TMP116_RES_9BIT   = 1,   /* 0.25°C resolution */
    TMP116_RES_10BIT  = 2,   /* 0.125°C resolution */
    TMP116_RES_11BIT  = 3,   /* 0.0625°C resolution */
    TMP116_RES_12BIT  = 4,   /* 0.03125°C resolution */
    TMP116_RES_13BIT  = 5,   /* 0.015625°C resolution */
    TMP116_RES_14BIT  = 6,   /* 0.0078125°C resolution */
} TMP116_Resolution;

typedef enum {
    TMP116_CONVERT_MODE_CONTINUOUS = 0,  /* Conversión continua */
    TMP116_CONVERT_MODE_ONESHOT    = 1,  /* Conversión de una sola vez */
    TMP116_CONVERT_MODE_SLEEP      = 2,  /* Modo sleep */
} TMP116_ConversionMode;

typedef struct {
    i2c_master_dev_handle_t dev_handle;
} TMP116;

/* Inicializa el dispositivo TMP116 en el bus I2C.
 * addr : dirección 7-bit del TMP116 (0x48–0x4F, típico 0x48)
 */
TMP116_Status tmp116_init(TMP116 *dev, i2c_master_bus_handle_t bus, uint8_t addr);

/* Configura la resolución y modo de conversión.
 */
TMP116_Status tmp116_configure(TMP116 *dev, TMP116_Resolution res, TMP116_ConversionMode mode);

/* Lee la temperatura en grados Celsius.
 */
TMP116_Status tmp116_read_temperature(TMP116 *dev, float *temp_c);

/* Lee la temperatura en grados Fahrenheit.
 */
TMP116_Status tmp116_read_temperature_f(TMP116 *dev, float *temp_f);

/* Verifica que el dispositivo sea un TMP116.
 */
TMP116_Status tmp116_check(TMP116 *dev);

#endif /* TMP116_H */
