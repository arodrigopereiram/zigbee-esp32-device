# Callbacks de light sleep vía esp_pm

Documentación de los cambios de configuración y código necesarios para registrar callbacks de entrada y salida de light sleep usando la API `esp_pm` de ESP-IDF v6.0.

---

## Contexto

El ESP Zigbee SDK v1.6.8 **no expone** ninguna función `esp_zb_sleep_register_cb`. Para interceptar los eventos de sleep/wakeup del sistema existen dos mecanismos:

| Mecanismo | Guard de compilación | Controlado por |
|---|---|---|
| `ESP_ZB_COMMON_SIGNAL_CAN_SLEEP` (signal handler) | ninguno | Stack Zigbee |
| `esp_pm_light_sleep_register_cbs` | `CONFIG_PM_LIGHT_SLEEP_CALLBACKS` | Framework PM de IDF |

Este documento describe el segundo mecanismo.

---

## 1. Cambios de configuración

### 1.1 `sdkconfig` / `sdkconfig.defaults`

Tres flags deben estar activos (en este proyecto ya lo están):

```
CONFIG_PM_ENABLE=y
CONFIG_FREERTOS_USE_TICKLESS_IDLE=y
CONFIG_PM_LIGHT_SLEEP_CALLBACKS=y
```

`CONFIG_PM_LIGHT_SLEEP_CALLBACKS` es el guard **crítico**: es el único que activa la declaración de `esp_pm_light_sleep_register_cbs` en `esp_pm.h`. Sin él el compilador lanza:

```
error: implicit declaration of function 'esp_pm_light_sleep_register_cbs'
```

#### Añadir a `sdkconfig.defaults`

```
#
# Power Management
#
CONFIG_PM_LIGHT_SLEEP_CALLBACKS=y
```

#### Cambiar en `sdkconfig` (línea ~1637)

```
# antes:
# CONFIG_PM_LIGHT_SLEEP_CALLBACKS is not set

# después:
CONFIG_PM_LIGHT_SLEEP_CALLBACKS=y
```

> **Nota**: editar `sdkconfig` directamente es suficiente para la build actual. `sdkconfig.defaults` garantiza que el valor persiste tras un `idf.py fullclean` o `idf.py menuconfig`.

---

## 2. Cambios de código

### 2.1 Include

```c
#include "esp_pm.h"
```

### 2.2 Firma de los callbacks

La función callback debe tener la firma `esp_pm_light_sleep_cb_t`:

```c
typedef esp_err_t (*esp_pm_light_sleep_cb_t)(int64_t sleep_time_us, void *arg);
```

- En el **enter callback** `sleep_time_us` es el tiempo de sleep esperado (µs).
- En el **exit callback** `sleep_time_us` es el tiempo de sleep real transcurrido (µs).

```c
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
```

### 2.3 Registro de los callbacks

Llamar a `esp_pm_light_sleep_register_cbs` desde `esp_zb_task` antes de entrar al bucle Zigbee:

```c
esp_pm_sleep_cbs_register_config_t sleep_cbs = {
    .enter_cb          = on_sleep,
    .exit_cb           = on_wakeup,
    .enter_cb_user_arg = NULL,
    .exit_cb_user_arg  = NULL,
    .enter_cb_prior    = 0,   /* menor valor = mayor prioridad de ejecución */
    .exit_cb_prior     = 0,
};
esp_pm_light_sleep_register_cbs(&sleep_cbs);
```

---

## 3. Restricciones de los callbacks

Los callbacks se ejecutan desde el contexto de la **tarea IDLE** de FreeRTOS:

- **No** llamar a funciones bloqueantes (`vTaskDelay`, `xSemaphoreTake` con timeout, etc.).
- **No** llamar a funciones del stack Zigbee (no son thread-safe desde IDLE).
- `ESP_LOGI` es seguro porque usa UART en modo no bloqueante.

---

## 4. Relación con `ESP_ZB_COMMON_SIGNAL_CAN_SLEEP`

Ambos mecanismos coexisten y son complementarios:

```
Stack Zigbee detecta inactividad
        │
        ▼
ESP_ZB_COMMON_SIGNAL_CAN_SLEEP  ──► signal handler ──► ESP_LOGI + esp_zb_sleep_now()
                                                                    │
                                                                    ▼
                                                         esp_light_sleep_start()
                                                                    │
                                              on_sleep() ◄──────────┤  (PM callback, antes de dormir)
                                                                    │
                                                              [MCU dormido]
                                                                    │
                                             on_wakeup() ◄──────────┘  (PM callback, tras despertar)
```

- `CAN_SLEEP` se dispara **antes** de llamar a `esp_zb_sleep_now()`, desde el contexto de la tarea Zigbee.
- `on_sleep` / `on_wakeup` se disparan en la capa de `esp_light_sleep_start`, desde el contexto IDLE.

---

## 5. Localización en el código

| Elemento | Fichero | Línea aprox. |
|---|---|---|
| `#include "esp_pm.h"` | `main/esp_zb_device.c` | 32 |
| `on_sleep` / `on_wakeup` | `main/esp_zb_device.c` | 452–465 |
| `esp_pm_light_sleep_register_cbs` | `main/esp_zb_device.c` | 474–482 |
| `ESP_ZB_COMMON_SIGNAL_CAN_SLEEP` | `main/esp_zb_device.c` | 387–391 |
| `CONFIG_PM_LIGHT_SLEEP_CALLBACKS=y` | `sdkconfig` / `sdkconfig.defaults` | — |
