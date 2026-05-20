# Integración de sensores y GPIO ISR — `esp_zb_device.c`

> Documento generado a partir de la sesión de desarrollo del 2026-05-18.  
> Refleja el estado final del fichero `main/esp_zb_device.c` tras todas las modificaciones.

---

## Índice

1. [Resumen de cambios](#1-resumen-de-cambios)
2. [Ficheros añadidos al proyecto](#2-ficheros-añadidos-al-proyecto)
3. [Dependencias en CMakeLists.txt](#3-dependencias-en-cmakeliststxt)
4. [Hardware — mapa de pines y direcciones I2C](#4-hardware--mapa-de-pines-y-direcciones-i2c)
5. [Constantes de configuración ajustables](#5-constantes-de-configuración-ajustables)
6. [Inicialización de periféricos en `app_main`](#6-inicialización-de-periféricos-en-app_main)
7. [Lectura de deformación (ADC0)](#7-lectura-de-deformación-adc0)
8. [Lectura de temperatura (TMP116)](#8-lectura-de-temperatura-tmp116)
9. [GPIO2 ISR — detección de flancos alternantes](#9-gpio2-isr--detección-de-flancos-alternantes)
10. [Reporte ZCL de temperatura disparado por GPIO2](#10-reporte-zcl-de-temperatura-disparado-por-gpio2)
11. [Configure Reporting de Analog Input → umbral hardware](#11-configure-reporting-de-analog-input--umbral-hardware)
12. [Índice de funciones](#12-índice-de-funciones)

---

## 1. Resumen de cambios

| Área | Estado antes | Estado después |
|---|---|---|
| Lectura de deformación | Simulada (contador incremental) | ADC1 CH0 real con calibración |
| Lectura de temperatura | Simulada (contador incremental) | TMP116 vía I2C |
| Sensores I2C | Sin inicializar | MCP4724 + INA219 + TMP116 en bus I2C0 |
| GPIO2 | Sin uso | ISR alternante POSEDGE↔NEGEDGE + semáforo |
| Reporte por evento | No existía | GPIO2 dispara reporte ZCL de temperatura inmediato |
| Configure Reporting | Sin callback | Extrae delta de µε y llama a hook de HW |
| Drivers de sensor | No existían en el proyecto | `ina219.c/h`, `tmp116.c/h`, `mcp4724.c/h` copiados a `main/` |

---

## 2. Ficheros añadidos al proyecto

```
main/
├── ina219.c / ina219.h      — Monitor de corriente/tensión INA219 (I2C, 0x40)
├── tmp116.c / tmp116.h      — Sensor de temperatura TMP116 (I2C, 0x48)
└── mcp4724.c / mcp4724.h   — DAC de tensión de excitación MCP4724 (I2C, 0x60)
```

Estos drivers se originan en `C:\Users\rodrigo\oneshot_read\main\` y se han copiado sin modificación.

---

## 3. Dependencias en CMakeLists.txt

```cmake
idf_component_register(
    SRC_DIRS  "."
    INCLUDE_DIRS "."
    PRIV_REQUIRES nvs_flash esp_driver_uart ieee802154
                  esp_adc esp_driver_i2c esp_driver_gpio   ← añadidas
)
```

Con `SRC_DIRS "."` el build system compila automáticamente todos los `.c` del directorio, incluyendo los drivers nuevos.

---

## 4. Hardware — mapa de pines y direcciones I2C

| Señal | GPIO | Notas |
|---|---|---|
| I2C SCL | GPIO5 | Pull-up **externo** 4.7 kΩ recomendado |
| I2C SDA | GPIO4 | Pull-up **externo** 4.7 kΩ recomendado |
| ADC1 CH0 (strain) | GPIO0 | Salida del puente Wheatstone |
| GPIO2 ISR | GPIO2 | Señal de evento externo, sin pull |

| Dispositivo | Dirección I2C | Función |
|---|---|---|
| MCP4724 | 0x60 | DAC — tensión de excitación del puente (1.8 V) |
| INA219 | 0x40 | Monitor de corriente/tensión de la fuente |
| TMP116 | 0x48 | Sensor de temperatura de precisión |

> **Nota sobre pull-ups internos:** El ESP32-C6 dispone de pull-ups internos de ≈45 kΩ. Para I2C a 100 kHz con tres dispositivos en el bus, esta resistencia es demasiado alta y puede causar errores esporádicos. Se han desactivado (`enable_internal_pullup = false`) asumiendo resistencias externas en el PCB.

---

## 5. Constantes de configuración ajustables

```c
/* Intervalo de reporte periódico */
#define STRAIN_REPORT_INTERVAL_S  60
#define TEMP_REPORT_INTERVAL_S    60

/* Bus I2C */
#define I2C_MASTER_SCL_IO   5
#define I2C_MASTER_SDA_IO   4
#define I2C_MASTER_FREQ_HZ  100000

/* ADC — strain */
#define STRAIN_ADC_CHANNEL   ADC_CHANNEL_0   // GPIO0 en ESP32-C6
#define STRAIN_ADC_ATTEN     ADC_ATTEN_DB_12

/* Conversión a microstrain (puente de cuarto):
 * µε = (V_out_mV / V_ex_mV) × (4 / GF) × 1e6  */
#define STRAIN_V_EX_MV       1800.0f   // Tensión de excitación fijada por MCP4724
#define STRAIN_GF            2.0f      // Factor de galga (metal foil típico)
```

Para cambiar la configuración del puente (medio puente → `4` por `2`, puente completo → `4` por `1`) sólo hay que actualizar `STRAIN_GF` y `STRAIN_SCALE_FACTOR`.

---

## 6. Inicialización de periféricos en `app_main`

Todo se inicializa **antes** de lanzar la tarea Zigbee, de modo que cuando los callbacks del scheduler disparan, los periféricos ya están listos.

```
app_main()
 │
 ├─ nvs_flash_init()
 ├─ esp_zb_platform_config()
 │
 ├─ i2c_new_master_bus()          → s_i2c_bus (SCL=5, SDA=4, 100 kHz)
 ├─ gpio2_init()                  → ISR + semáforo + gpio2_task
 │
 ├─ mcp4724_init() + mcp4724_check()
 │    └─ mcp4724_set_voltage(1.8V)   → excitación del puente Wheatstone
 │
 ├─ ina219_init() + ina219_configure()
 │    └─ bus_voltage_offset = -0.041V (calibrado en banco)
 │
 ├─ tmp116_init() + tmp116_configure(14-bit, CONTINUOUS)
 │
 ├─ adc_oneshot_new_unit(ADC_UNIT_1)
 ├─ adc_oneshot_config_channel(CH0, ATTEN_DB_12)
 ├─ sensors_adc_calibration_init()  → s_adc1_calibrated
 │
 └─ xTaskCreate(esp_zb_task)
```

---

## 7. Lectura de deformación (ADC0)

### Función: `get_deformation_value() → float µε`

```
adc_oneshot_read(s_adc1_handle, ADC_CHANNEL_0, &adc_raw)
        │
        ├─ [calibración disponible]
        │    adc_cali_raw_to_voltage() → voltage_mv  (mV)
        │
        └─ [sin calibración]
             voltage_mv = adc_raw × 3300 / 4095       (aprox. lineal)
        │
        ▼
µε = (voltage_mv / STRAIN_V_EX_MV) × STRAIN_SCALE_FACTOR
   = (voltage_mv / 1800) × (4/2) × 1e6
```

El resultado en µε se publica cada 60 s en el atributo ZCL:

- Cluster: `0x000C` Analog Input
- Atributo: `0x0055` Present Value (float)
- Descripción: `"Strain uE"`
- Engineering Units: `95` (BACnet — other)

### Flujo del reporte periódico

```
Zigbee scheduler alarm (cada 60 s)
  └─ deformation_update_cb()
       ├─ get_deformation_value()       ← ADC0
       ├─ esp_zb_zcl_set_attribute_val(EP26, 0x000C, present_value)
       ├─ ESP_LOGI "Deformation updated: X.XX uE"
       └─ esp_zb_scheduler_alarm(deformation_update_cb, 60 000 ms)  ← re-arma
```

---

## 8. Lectura de temperatura (TMP116)

### Función: `get_temperature_value() → int16_t (0.01 °C)`

```
tmp116_read_temperature(&s_tmp116, &temp_c)
        │
        ▼
ZCL int16_t = (int16_t)(temp_c × 100)
  → 25.00 °C → 2500
  → -10.50 °C → -1050
```

El TMP116 se configura en modo **continuo, 14 bits** (resolución 0.0078125 °C).

El resultado se publica cada 60 s en el atributo ZCL:

- Cluster: `0x0402` Temperature Measurement
- Atributo: `0x0000` Measured Value (int16, 0.01 °C)
- Rango configurado: −40.00 °C … +125.00 °C

### Flujo del reporte periódico

```
Zigbee scheduler alarm (cada 60 s)
  └─ temp_update_cb()
       ├─ get_temperature_value()       ← TMP116 I2C
       ├─ esp_zb_zcl_set_attribute_val(EP26, 0x0402, measured_value)
       ├─ ESP_LOGI "Temperature updated: XXXX (XX.XX degC)"
       └─ esp_zb_scheduler_alarm(temp_update_cb, 60 000 ms)  ← re-arma
```

---

## 9. GPIO2 ISR — detección de flancos alternantes

La ISR captura un flanco (subida o bajada), deshabilita inmediatamente el GPIO, despierta `gpio2_task` mediante semáforo binario y, desde la tarea, alterna al flanco opuesto antes de rehabilitar.

### Flujo completo

```
[Señal externa en GPIO2]
        │
        ▼ (contexto ISR — IRAM)
gpio2_isr_handler()
  ├─ gpio_intr_disable(GPIO_NUM_2)   ← evita rebotes / re-entrada
  ├─ xSemaphoreGiveFromISR()
  └─ portYIELD_FROM_ISR()            ← despierta gpio2_task si tiene mayor prioridad

        │
        ▼ (contexto FreeRTOS — gpio2_task, prio 10)
gpio2_task()
  ├─ xSemaphoreTake(s_gpio2_sem, portMAX_DELAY)
  ├─ s_gpio2_count++
  ├─ ESP_LOGI "GPIO2 RISING/FALLING edge #N"
  ├─ esp_zb_scheduler_alarm(gpio2_temp_report_cb, 0, 0)  ← encola en ZB task
  ├─ s_gpio2_intr_type = POSEDGE → NEGEDGE → POSEDGE…
  ├─ gpio_set_intr_type(GPIO_NUM_2, nuevo_tipo)
  └─ gpio_intr_enable(GPIO_NUM_2)
```

### Inicialización (`gpio2_init`)

```c
GPIO2: INPUT, sin pull-up, sin pull-down, inicia en POSEDGE
gpio_install_isr_service(0)      // tolerante a "ya instalado"
gpio_isr_handler_add(GPIO_NUM_2, gpio2_isr_handler, NULL)
xTaskCreate(gpio2_task, "gpio2_task", 2048, NULL, prio=10, NULL)
```

---

## 10. Reporte ZCL de temperatura disparado por GPIO2

Cuando `gpio2_task` detecta un flanco, programa mediante `esp_zb_scheduler_alarm` un callback que se ejecuta **en el contexto de la tarea Zigbee** (necesario para llamar a las APIs ZCL de forma segura).

### Por qué `esp_zb_scheduler_alarm` y no llamada directa

Las funciones ZCL (`esp_zb_zcl_set_attribute_val`, `esp_zb_zcl_report_attr_cmd_req`) no son thread-safe desde tareas FreeRTOS externas al stack Zigbee. El scheduler de ESP Zigbee usa una cola interna thread-safe, de modo que un alarm con delay=0 es el mecanismo correcto para delegar trabajo al contexto Zigbee desde cualquier tarea.

### Flujo

```
gpio2_task  →  esp_zb_scheduler_alarm(gpio2_temp_report_cb, param=0, delay=0)
                        │
                        ▼ (contexto Zigbee task)
gpio2_temp_report_cb()
  ├─ esp_zb_zcl_find_reporting_info(EP26, 0x0402, SERVER, measured_value)
  │    ├─ NULL  → ESP_LOGD "reporting not configured" → return
  │    └─ OK    → continúa
  │
  ├─ get_temperature_value()              ← lee TMP116
  ├─ esp_zb_zcl_set_attribute_val(...)    ← actualiza atributo local
  │
  ├─ esp_zb_zcl_report_attr_cmd_t cmd = {
  │       src_endpoint = 26,
  │       address_mode = DST_ADDR_ENDP_NOT_PRESENT,  // usa binding table
  │       cluster = 0x0402, attribute = 0x0000
  │   }
  ├─ esp_zb_zcl_report_attr_cmd_req(&cmd)
  └─ ESP_LOGI "GPIO2 ISR -> temperature report: XXXX (XX.XX degC)"
```

El flag `address_mode = ESP_ZB_APS_ADDR_MODE_DST_ADDR_ENDP_NOT_PRESENT` indica al stack que busque el destino en la **binding table**, de modo que el reporte va al coordinador que configuró el reporting sin necesidad de hardcodear ninguna dirección.

La condición `esp_zb_zcl_find_reporting_info != NULL` garantiza que el reporte sólo se envía si el coordinador ha configurado previamente el cluster de temperatura (vía Configure Reporting).

---

## 11. Configure Reporting de Analog Input → umbral hardware

### Contexto

El comando ZCL Configure Reporting (ID 0x06, general command) permite al coordinador fijar:

- `min_interval`: tiempo mínimo entre reportes (s)
- `max_interval`: tiempo máximo entre reportes (s)
- `reportable_change` (delta): cambio mínimo del atributo que dispara un reporte no solicitado

Para el cluster Analog Input (`present_value` tipo `float`, ZCL 0x39), el delta es un float en µε. Este umbral puede usarse para adaptar la sensibilidad del hardware de adquisición.

### Callback en `zb_action_handler`

```c
case ESP_ZB_CORE_CMD_REPORT_CONFIG_RESP_CB_ID:
    ret = analog_input_reporting_handler(
        (esp_zb_zcl_cmd_config_report_resp_message_t *)message);
    break;
```

> **Nota sobre el callback ID:** `ESP_ZB_CORE_CMD_REPORT_CONFIG_RESP_CB_ID` se dispara cuando el stack procesa una transacción de Configure Reporting. En el contexto del servidor (este dispositivo), la tabla de reporting ya está actualizada cuando el callback llega. Si en tu versión del SDK el ID no fuera el correcto, comprueba `ESP_ZB_CORE_REPORT_CFG_RECEIVED_CB_ID` o equivalente en `esp_zigbee_core.h`.

### Flujo

```
Coordinador → ZCL Configure Reporting Request
              (cluster 0x000C · present_value · delta = X µε)
                        │
                        ▼ (ZCL stack — interno)
                  Actualiza tabla de reporting
                  Envía Configure Reporting Response → coordinador
                        │
                        ▼ (callback — contexto Zigbee task)
analog_input_reporting_handler(msg)
  ├─ filtro: msg->info.dst_endpoint == 26 && cluster == 0x000C
  │
  ├─ esp_zb_zcl_find_reporting_info(EP26, 0x000C, SERVER, present_value)
  │    └─ NULL → LOGW "no entry" → return
  │
  ├─ memcpy(&delta_ue, &info->u.send_info.delta.u32, sizeof(float))
  │    (float almacenado en campo uint32 — memcpy evita strict-aliasing UB)
  │
  ├─ ESP_LOGI "Configure Reporting: min=Xs max=Xs delta=X.XX uE"
  │
  └─ analog_input_configure_for_delta(delta_ue)
          ├─ delta <= 0 → "any change reports"
          └─ delta > 0  → [TODO] configurar hardware:
                           · Aumentar oversampling ADC si delta < umbral_ruido
                           · Configurar alerta INA219 para detectar deriva de V_ex
                           · Ajustar V_ex via MCP4724 para optimizar rango dinámico
```

### Extracción del delta float desde la tabla de reporting

```c
float delta_ue = 0.0f;
memcpy(&delta_ue, &info->u.send_info.delta.u32, sizeof(float));
```

El atributo `present_value` es de tipo ZCL single-precision float (0x39). El stack almacena el delta en `esp_zb_zcl_attr_var_t`, que es una unión cuyo campo más ancho disponible es `u32`. Un cast directo violaría strict-aliasing; `memcpy` de 4 bytes es la forma correcta y portable.

---

## 12. Índice de funciones

| Función | Descripción | Contexto de ejecución |
|---|---|---|
| `gpio2_isr_handler` | ISR de flanco GPIO2; deshabilita GPIO y da semáforo | ISR (IRAM) |
| `gpio2_task` | Tarea FreeRTOS; procesa el semáforo, alterna flanco, encola alarm ZB | FreeRTOS task |
| `gpio2_init` | Configura GPIO2, instala ISR, crea tarea | `app_main` |
| `gpio2_temp_report_cb` | Comprueba reporting activo, lee TMP116, envía reporte ZCL | Zigbee task (via scheduler) |
| `sensors_adc_calibration_init` | Inicializa esquema de calibración ADC (curve fitting o line fitting) | `app_main` |
| `get_deformation_value` | Lee ADC0, convierte a µε | Zigbee task (via scheduler) |
| `get_temperature_value` | Lee TMP116 vía I2C, devuelve int16 ZCL | Zigbee task (via scheduler) |
| `deformation_update_cb` | Scheduler alarm periódico; actualiza atributo Analog Input | Zigbee task |
| `temp_update_cb` | Scheduler alarm periódico; actualiza atributo Temperature | Zigbee task |
| `analog_input_configure_for_delta` | Aplica umbral hardware según delta recibido (stub con TODO) | Zigbee task |
| `analog_input_reporting_handler` | Extrae delta de la tabla de reporting y llama al stub HW | Zigbee task |
| `zb_action_handler` | Dispatcher de callbacks ZCL del stack | Zigbee task |
| `app_main` | Inicializa periféricos y lanza tarea Zigbee | Main task |
