#pragma once

#include <stdint.h>

// ============================================================================
// Modo de compilación: Simulador Wokwi (1) vs. Hardware físico ESP32-S3 (0)
// Puede sobreescribirse desde build.ps1 con -DUSE_WOKWI_SIM=0 o =1
// ============================================================================
#ifndef USE_WOKWI_SIM
#define USE_WOKWI_SIM 0
#endif

// Habilitar TFLite Micro cuando se integre el modelo .tflite cuantizado
#ifndef USE_TFLITE_MICRO
#define USE_TFLITE_MICRO 0
#endif

// ============================================================================
// Identificación del dispositivo
// ============================================================================
#define DEVICE_ID           "esp32s3-bme280-01"
#define FIRMWARE_VERSION    "1.1.0"

// ============================================================================
// Asignación de pines ESP32-S3-DevKitC-1 (N16R8)
// Hardware definitivo: ESP32-S3 + BME280 (I2C) + MQ-135 (ADC1) + LDR (ADC1)
// IMPORTANTE: Se evitan estrictamente:
//   - GPIO 26..32 (SPI Flash)
//   - GPIO 33..37 (OPI PSRAM en módulos N16R8)
//   - GPIO 19..20 (USB nativo D-/D+)
//   - GPIO 0, 3, 45, 46 (Strapping pins)
//   - GPIO 43..44 (UART0 TX/RX consola Serial)
//   - ADC2 (incompatible simultáneamente con Wi-Fi; se usa ADC1: GPIO 1..10)
// ============================================================================

// Alarma local (LED / buzzer activo) compartida en ambos modos
#define PIN_ALARM           6
#define PIN_ALARM_LED       PIN_ALARM

// Resolución ADC común (12 bits: 0..4095, atenuación ADC_11db -> 0..3.3V)
#define ADC_RESOLUTION_BITS 12

#if USE_WOKWI_SIM
// ----------------------------------------------------------------------------
// Pines exclusivos de simulación en Wokwi (DHT22 + potenciómetro VOC + botón)
// ----------------------------------------------------------------------------
#define PIN_VOC_ADC         4       // ADC1_CH3: Potenciómetro simulador VOC (50..500)
#define PIN_DHT22           5       // Sensor DHT22 (temperatura y humedad simuladas)
#define PIN_DOOR_BTN        7       // Botón puerta (INPUT_PULLUP)
#define DOOR_ACTIVE_LOW     1       // 1: LOW = puerta abierta (botón presionado en Wokwi)
#else
// ----------------------------------------------------------------------------
// Pines exclusivos de hardware físico: BME280 + MQ-135 + LDR
// ----------------------------------------------------------------------------
#define PIN_I2C_SDA         8       // Bus I2C SDA para Bosch BME280
#define PIN_I2C_SCL         9       // Bus I2C SCL para Bosch BME280
#define I2C_FREQ_HZ         100000  // 100 kHz estable para BME280
#define BME280_ADDR_PRIMARY 0x76    // Dirección I2C primaria del módulo BME280
#define BME280_ADDR_ALT     0x77    // Dirección I2C alternativa (fallback)

#define PIN_MQ135           1       // ADC1_CH3: Salida analógica AO del sensor MQ-135
#define PIN_LDR             5       // ADC1_CH4: Divisor resistivo de fotorresistencia LDR
#endif

// ============================================================================
// Calibración MQ-135 y umbral de fotorresistencia LDR
// ============================================================================
#define MQ135_ADC_SAMPLES           10U     // Promedio de 10 lecturas rápidas para filtrar ruido ADC
#define MQ135_BASELINE_WINDOW_MS    30000U  // Ventana inicial de calibración de línea base (30 s)
#define MQ135_VOC_BASELINE_INDEX    100.0f  // Índice VOC asignado a la línea base (aire limpio)
#define MQ135_VOC_INDEX_MIN         50.0f   // Límite inferior de escala voc_index
#define MQ135_VOC_INDEX_MAX         500.0f  // Límite superior de escala voc_index
// Ganancia de mapeo sobre mqBaseline: +270 cuentas ADC (~0.22V) => voc_index ≈ 221.5 (> 220)
#define MQ135_VOC_GAIN_PER_COUNT    0.45f

// Umbral ADC (0..4095) para detectar puerta abierta por entrada de luz en la LDR
#ifndef LDR_DOOR_OPEN_THRESHOLD
#define LDR_DOOR_OPEN_THRESHOLD     825
#endif
// 0: door_open = (ldrVal > LDR_DOOR_OPEN_THRESHOLD)  [más luz => mayor voltaje]
// 1: door_open = (ldrVal < LDR_DOOR_OPEN_THRESHOLD)  [módulo con lógica invertida]
#ifndef LDR_INVERT_LOGIC
#define LDR_INVERT_LOGIC            0
#endif

// ============================================================================
// Conectividad Wi-Fi y endpoint HTTP de desktop_app/
// ============================================================================
#if USE_WOKWI_SIM
  #ifndef WIFI_SSID
  #define WIFI_SSID             "Wokwi-GUEST"
  #endif
  #ifndef WIFI_PASS
  #define WIFI_PASS             ""
  #endif
  #define WIFI_CHANNEL          6   // Acelera la asociación Wi-Fi dentro de Wokwi
  #ifndef SERVER_TELEMETRY_URL
  // Con Wokwi IoT Gateway activo, host.wokwi.internal apunta al localhost del PC
  #define SERVER_TELEMETRY_URL  "http://host.wokwi.internal:8000/api/v1/telemetry"
  #endif
#else
  #ifndef WIFI_SSID
  #define WIFI_SSID             "ASUSTUFA15 3718"
  #endif
  #ifndef WIFI_PASS
  #define WIFI_PASS             "9@2pM903"
  #endif
  #define WIFI_CHANNEL          0   // Escaneo automático de canal en hardware físico
  #ifndef SERVER_TELEMETRY_URL
  #define SERVER_TELEMETRY_URL  "http://192.168.137.1:8000/api/v1/telemetry"
  #endif
#endif

#define HTTP_TIMEOUT_MS             3000
#define WIFI_RECONNECT_INTERVAL_MS  10000

// ============================================================================
// Respaldo y telemetría por USB Serial (NDJSON)
// ============================================================================
#define SERIAL_BAUD_RATE            115200
// 1: emite cada trama JSON por Serial además de HTTP (ideal para desktop_app/ y debug)
// 0: emite JSON por Serial únicamente como respaldo cuando HTTP falla o no hay Wi-Fi
#define SERIAL_TELEMETRY_ALWAYS     1
#define SERIAL_CMD_BUF_SIZE         512

// ============================================================================
// Arquitectura FreeRTOS SMP (ESP32-S3 Dual-Core Xtensa LX7)
// ============================================================================
#define CORE_NET                    0       // Core 0: Stack Wi-Fi, HTTP POST y USB Serial
#define CORE_APP                    1       // Core 1: Adquisición determinista + Edge ML

#define TASK_SENSOR_STACK           4096
#define TASK_ML_STACK               6144    // Espacio holgado para futura arena TFLite Micro
#define TASK_NET_STACK              8192    // WiFi + HTTPClient + ArduinoJson

#define TASK_SENSOR_PRIO            3       // Máxima prioridad de aplicación
#define TASK_ML_PRIO                2
#define TASK_NET_PRIO               1

#define SENSOR_QUEUE_LEN            4
#define TELEMETRY_QUEUE_LEN         6

// ============================================================================
// Tiempos de muestreo y umbrales por defecto (actualizables remotamente)
// ============================================================================
#define DEFAULT_SAMPLE_INTERVAL_MS  2000U   // DHT22 requiere >= 2000 ms; ideal para BME280+MQ-135
#if USE_WOKWI_SIM
#define MIN_SAMPLE_INTERVAL_MS      2000U   // Límite físico de refresco del DHT22
#else
#define MIN_SAMPLE_INTERVAL_MS      1000U   // BME280 + ADC MQ-135/LDR
#endif
#define MAX_SAMPLE_INTERVAL_MS      60000U

#define DEFAULT_TEMP_HIGH_C         28.0f   // Umbral superior de temperatura (°C)
#define DEFAULT_TEMP_LOW_C          2.0f    // Umbral inferior de temperatura (°C)
#define DEFAULT_VOC_HIGH_INDEX      220.0f  // Umbral de alerta VOC (escala 50..500; base ≈ 100)
#define DEFAULT_VOC_LOW_KOHM        50.0f   // Umbral heredado para compatibilidad de contrato
#define DEFAULT_DT_DT_WARN_C_MIN    1.5f    // Pendiente térmica anómala (°C/min)
#define DEFAULT_DOOR_ALARM_SEC      20U     // Segundos con puerta abierta antes de alerta
