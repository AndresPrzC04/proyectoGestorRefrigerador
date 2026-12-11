#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// ============================================================================
// Clases de inferencia Edge AI
// ============================================================================
enum class AlertClass_t : uint8_t {
    NORMAL = 0,
    THERMAL_EXCURSION = 1,
    VOC_CONTAMINATION = 2,
    DOOR_OPEN_ANOMALY = 3,
    CRITICAL_COMBINED = 4
};

inline const char* alertClassToString(AlertClass_t cls) {
    switch (cls) {
        case AlertClass_t::NORMAL:            return "NORMAL";
        case AlertClass_t::THERMAL_EXCURSION: return "THERMAL_EXCURSION";
        case AlertClass_t::VOC_CONTAMINATION: return "VOC_CONTAMINATION";
        case AlertClass_t::DOOR_OPEN_ANOMALY: return "DOOR_OPEN_ANOMALY";
        case AlertClass_t::CRITICAL_COMBINED: return "CRITICAL_COMBINED";
        default:                              return "UNKNOWN";
    }
}

// Número fijo de características normalizadas para el tensor de entrada ML
constexpr uint8_t EDGE_ML_NUM_FEATURES = 5;
constexpr uint8_t EDGE_ML_NUM_CLASSES  = 5;

// ============================================================================
// Muestra unificada de sensores (producida por HAL en Core 1)
// Estructura POD compatible con copias directas en colas FreeRTOS (xQueueSend)
// ============================================================================
struct SensorSample_t {
    uint32_t seq;                   // Contador monotónico de muestras
    uint64_t timestamp_ms;          // Marca de tiempo local (millis())
    float    temperature_c;         // Temperatura en °C (BME280 / DHT22)
    float    humidity_pct;          // Humedad relativa en % (BME280 / DHT22)
    float    pressure_hpa;          // Presión barométrica en hPa (BME280 / 1013.25 en Wokwi)
    float    voc_index;             // Índice VOC MQ-135 en escala 50.0..500.0 (base ≈ 100.0)
    float    gas_resistance_kohm;   // Equivalente en kOhm (compatibilidad contrato JSON)
    uint16_t voc_adc_raw;           // Promedio ADC 12 bits MQ-135 / potenciómetro (0..4095)
    uint16_t ldr_adc_raw;           // Lectura ADC 12 bits de la LDR (0..4095 en HW, 0 en Wokwi)
    bool     mq_calibrated;         // true cuando finalizó la ventana inicial de mqBaseline
    bool     door_open;             // Estado lógico de puerta (LDR en HW / botón en Wokwi)
    uint32_t door_open_sec;         // Tiempo acumulado continuo con puerta abierta (s)
    bool     sensor_valid;          // false si la lectura del sensor ambiental falló
    bool     simulated;             // true cuando USE_WOKWI_SIM == 1
};

// ============================================================================
// Resultado de inferencia Edge ML (producido por edge_ml en Core 1)
// ============================================================================
struct InferenceResult_t {
    float        dt_dt_c_per_min;                       // Derivada térmica suavizada (°C/min)
    float        dgas_dt_kohm_per_min;                  // Derivada VOC equivalente (compatibilidad)
    float        norm_features[EDGE_ML_NUM_FEATURES];   // Vector normalizado Z-score para ML/TFLite
    float        class_probs[EDGE_ML_NUM_CLASSES];      // Probabilidades softmax por clase
    float        anomaly_score;                         // Índice de anomalía [0.0 .. 1.0]
    float        confidence;                            // Confianza de la clase predicha [0.0 .. 1.0]
    AlertClass_t predicted_class;                       // Clase ganadora
    bool         alarm_triggered;                       // true si se debe disparar alarma local
    uint32_t     inference_time_us;                     // Latencia de inferencia en microsegundos
};

// ============================================================================
// Estado de control bidireccional (actualizado desde desktop_app/ vía HTTP o Serial)
// Protegido por g_controlMutex entre Core 0 y Core 1
// ============================================================================
struct DeviceControl_t {
    bool     led_override_enabled;  // true: el servidor/PC controla directamente la alarma/LED
    bool     led_override_state;    // Estado deseado de PIN_ALARM cuando led_override_enabled == true
    bool     alarm_muted;           // true: silencia disparo automático de alarma
    uint32_t sample_interval_ms;    // Intervalo de muestreo dinámico (ms)
    float    temp_high_c;           // Umbral de temperatura alta (°C)
    float    temp_low_c;            // Umbral de temperatura baja (°C)
    float    voc_high_index;        // Umbral superior de voc_index (50..500; default 220)
    float    voc_low_kohm;          // Umbral heredado para compatibilidad bidireccional
    float    dt_dt_threshold;       // Umbral de pendiente térmica |dT/dt| (°C/min)
    uint32_t door_alarm_sec;        // Umbral de puerta abierta (s)
    uint32_t config_version;        // Se incrementa en cada actualización remota/Serial
};

// ============================================================================
// Paquete completo de telemetría (Core 1 -> Core 0 vía g_telemetryQueue)
// ============================================================================
struct TelemetryPacket_t {
    SensorSample_t    sample;
    InferenceResult_t inference;
    bool              led_active;
    uint32_t          config_version;
};

// Constructor por defecto de parámetros de control
inline DeviceControl_t makeDefaultDeviceControl() {
    DeviceControl_t ctrl{};
    ctrl.led_override_enabled = false;
    ctrl.led_override_state   = false;
    ctrl.alarm_muted          = false;
    ctrl.sample_interval_ms   = DEFAULT_SAMPLE_INTERVAL_MS;
    ctrl.temp_high_c          = DEFAULT_TEMP_HIGH_C;
    ctrl.temp_low_c           = DEFAULT_TEMP_LOW_C;
    ctrl.voc_high_index       = DEFAULT_VOC_HIGH_INDEX;
    ctrl.voc_low_kohm         = DEFAULT_VOC_LOW_KOHM;
    ctrl.dt_dt_threshold      = DEFAULT_DT_DT_WARN_C_MIN;
    ctrl.door_alarm_sec       = DEFAULT_DOOR_ALARM_SEC;
    ctrl.config_version       = 1U;
    return ctrl;
}
