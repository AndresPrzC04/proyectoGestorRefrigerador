#include "edge_ml.h"
#include "config.h"

#include <Arduino.h>
#include <esp_timer.h>
#include <math.h>
#include <string.h>

#if USE_TFLITE_MICRO
  // ==========================================================================
  // Integración lista para TensorFlow Lite Micro (ESP32-S3)
  // 1. Exportar modelo cuantizado como arreglo C en "model_data.h" (g_edge_model_tflite)
  // 2. Instalar librería "EloquentTinyML" o "TensorFlowLite_ESP32"
  // 3. Compilar con -DUSE_TFLITE_MICRO=1
  // ==========================================================================
  #include "model_data.h"
  #include <tensorflow/lite/micro/micro_interpreter.h>
  #include <tensorflow/lite/micro/micro_mutable_op_resolver.h>
  #include <tensorflow/lite/schema/schema_generated.h>
#endif

namespace {

// Parámetros de estandarización Z-score (deben coincidir con el pipeline de entrenamiento)
constexpr float FEAT_MEAN[EDGE_ML_NUM_FEATURES] = {
    22.0f,   // [0] Temperatura (°C)
    50.0f,   // [1] Humedad relativa (%)
    100.0f,  // [2] Índice VOC MQ-135 (escala 50..500, base ≈ 100)
    0.0f,    // [3] Derivada térmica dT/dt (°C/min)
    0.0f     // [4] Característica de puerta abierta (0 = cerrada, >=1 = abierta)
};

constexpr float FEAT_STD[EDGE_ML_NUM_FEATURES] = {
    8.0f,    // [0] °C
    20.0f,   // [1] %
    80.0f,   // [2] Índice VOC
    1.5f,    // [3] °C/min
    1.0f     // [4] Adimensional
};

// Parámetros de suavizado EMA para derivadas finitas
constexpr float DERIV_EMA_ALPHA   = 0.45f;
constexpr float MAX_ABS_DT_DT     = 30.0f;   // °C/min
constexpr float MAX_ABS_DGAS_DT   = 300.0f;  // kOhm/min

// Estado interno de historial (propiedad exclusiva de TaskEdgeML en Core 1)
bool     s_hasPrev         = false;
float    s_prevTempC       = 0.0f;
float    s_prevGasKohm     = 0.0f;
uint64_t s_prevTimestampMs = 0ULL;
float    s_emaDtDt         = 0.0f;
float    s_emaDgasDt       = 0.0f;

#if USE_TFLITE_MICRO
constexpr size_t TFLITE_ARENA_SIZE = 16 * 1024;
alignas(16) uint8_t s_tensorArena[TFLITE_ARENA_SIZE];
const tflite::Model* s_model = nullptr;
tflite::MicroInterpreter* s_interpreter = nullptr;
TfLiteTensor* s_inputTensor  = nullptr;
TfLiteTensor* s_outputTensor = nullptr;
bool s_tfliteReady = false;
#endif

inline float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void computeSoftmax(const float logits[EDGE_ML_NUM_CLASSES], float probs[EDGE_ML_NUM_CLASSES]) {
    float maxLogit = logits[0];
    for (uint8_t i = 1; i < EDGE_ML_NUM_CLASSES; ++i) {
        if (logits[i] > maxLogit) {
            maxLogit = logits[i];
        }
    }

    float sumExp = 0.0f;
    for (uint8_t i = 0; i < EDGE_ML_NUM_CLASSES; ++i) {
        probs[i] = expf(logits[i] - maxLogit);
        sumExp += probs[i];
    }

    if (sumExp > 1e-6f) {
        for (uint8_t i = 0; i < EDGE_ML_NUM_CLASSES; ++i) {
            probs[i] /= sumExp;
        }
    } else {
        probs[0] = 1.0f;
        for (uint8_t i = 1; i < EDGE_ML_NUM_CLASSES; ++i) {
            probs[i] = 0.0f;
        }
    }
}

void runFallbackEdgeClassifier(
    const SensorSample_t& sample,
    const DeviceControl_t& control,
    float dtDt,
    float dgasDt,
    const float norm[EDGE_ML_NUM_FEATURES],
    float outProbs[EDGE_ML_NUM_CLASSES]
) {
    // 1. Severidades físicas calibradas frente a los umbrales dinámicos de DeviceControl_t
    float tempExcess = 0.0f;
    if (sample.temperature_c > control.temp_high_c) {
        tempExcess = (sample.temperature_c - control.temp_high_c) / 4.0f;
    } else if (sample.temperature_c < control.temp_low_c) {
        tempExcess = (control.temp_low_c - sample.temperature_c) / 4.0f;
    }

    const float absDtDt = fabsf(dtDt);
    const float slopeRatio = (control.dt_dt_threshold > 0.05f)
        ? (absDtDt / control.dt_dt_threshold)
        : 0.0f;
    const float thermalSeverity = clampf(tempExcess + (slopeRatio > 1.0f ? (slopeRatio - 0.6f) * 1.4f : 0.0f), 0.0f, 5.0f);

    // En MQ-135 un aumento de voc_index (50..500, base ≈ 100) indica exposición a gases/alcohol
    float vocExcess = 0.0f;
    if (sample.voc_index > control.voc_high_index) {
        vocExcess = (sample.voc_index - control.voc_high_index) / 60.0f;
    }
    const float vocDropBonus = (dgasDt < -25.0f) ? clampf((-dgasDt - 25.0f) / 40.0f, 0.0f, 1.5f) : 0.0f;
    const float vocSeverity  = clampf(vocExcess + vocDropBonus, 0.0f, 5.0f);

    float doorSeverity = 0.0f;
    if (sample.door_open) {
        const float doorThresh = (control.door_alarm_sec > 0U) ? static_cast<float>(control.door_alarm_sec) : 10.0f;
        const float timeRatio  = static_cast<float>(sample.door_open_sec) / doorThresh;
        // Crece suavemente mientras está abierta y cruza el umbral al llegar a door_alarm_sec
        // o antes si se acompaña de deriva térmica rápida
        doorSeverity = clampf(0.45f + timeRatio * 1.6f + (absDtDt > 0.6f ? 0.8f : 0.0f), 0.0f, 5.0f);
    }

    // 2. Capa lineal ligera sobre el vector normalizado + términos de severidad
    //    (misma interfaz de salida softmax de 5 clases que un modelo MLP TFLite Micro)
    const float combinedSeverity =
        (thermalSeverity > 0.9f && vocSeverity > 0.9f)
            ? (thermalSeverity + vocSeverity) * 0.85f
            : ((thermalSeverity > 0.9f && doorSeverity > 1.4f)
                ? (thermalSeverity + doorSeverity) * 0.70f
                : 0.0f);

    float logits[EDGE_ML_NUM_CLASSES];
    logits[static_cast<uint8_t>(AlertClass_t::NORMAL)] =
        2.6f - 1.55f * thermalSeverity - 1.60f * vocSeverity - 1.25f * doorSeverity - 0.10f * fabsf(norm[1]);

    logits[static_cast<uint8_t>(AlertClass_t::THERMAL_EXCURSION)] =
        -1.2f + 2.50f * thermalSeverity + 0.25f * fabsf(norm[3]) - 0.35f * vocSeverity;

    logits[static_cast<uint8_t>(AlertClass_t::VOC_CONTAMINATION)] =
        -1.2f + 2.60f * vocSeverity + 0.20f * norm[2] - 0.35f * thermalSeverity;

    logits[static_cast<uint8_t>(AlertClass_t::DOOR_OPEN_ANOMALY)] =
        -1.6f + 2.25f * doorSeverity + 0.35f * norm[4] - 0.30f * vocSeverity;

    logits[static_cast<uint8_t>(AlertClass_t::CRITICAL_COMBINED)] =
        -2.4f + 2.40f * combinedSeverity;

    computeSoftmax(logits, outProbs);
}

} // namespace

// ============================================================================
// Implementación pública Edge ML
// ============================================================================

bool edgeMlInit() {
    edgeMlReset();

#if USE_TFLITE_MICRO
    s_model = tflite::GetModel(g_edge_model_tflite);
    if (s_model->version() != TFLITE_SCHEMA_VERSION) {
        s_tfliteReady = false;
        return false;
    }

    static tflite::MicroMutableOpResolver<4> s_resolver;
    s_resolver.AddFullyConnected();
    s_resolver.AddRelu();
    s_resolver.AddSoftmax();
    s_resolver.AddQuantize();

    static tflite::MicroInterpreter s_staticInterpreter(
        s_model, s_resolver, s_tensorArena, TFLITE_ARENA_SIZE
    );
    s_interpreter = &s_staticInterpreter;

    if (s_interpreter->AllocateTensors() != kTfLiteOk) {
        s_tfliteReady = false;
        return false;
    }

    s_inputTensor  = s_interpreter->input(0);
    s_outputTensor = s_interpreter->output(0);
    s_tfliteReady  = (s_inputTensor != nullptr && s_outputTensor != nullptr);
    return s_tfliteReady;
#else
    return true;
#endif
}

void edgeMlReset() {
    s_hasPrev         = false;
    s_prevTempC       = 0.0f;
    s_prevGasKohm     = 0.0f;
    s_prevTimestampMs = 0ULL;
    s_emaDtDt         = 0.0f;
    s_emaDgasDt       = 0.0f;
}

void edgeMlNormalizeFeatures(
    const SensorSample_t& sample,
    float dtDtCPerMin,
    float outNorm[EDGE_ML_NUM_FEATURES]
) {
    const float doorFeature = sample.door_open
        ? (1.0f + clampf(static_cast<float>(sample.door_open_sec) / 60.0f, 0.0f, 2.0f))
        : 0.0f;

    const float raw[EDGE_ML_NUM_FEATURES] = {
        sample.temperature_c,
        sample.humidity_pct,
        sample.voc_index,
        dtDtCPerMin,
        doorFeature
    };

    for (uint8_t i = 0; i < EDGE_ML_NUM_FEATURES; ++i) {
        const float z = (raw[i] - FEAT_MEAN[i]) / FEAT_STD[i];
        outNorm[i] = clampf(z, -5.0f, 5.0f);
    }
}

InferenceResult_t edgeMlInfer(
    const SensorSample_t& sample,
    const DeviceControl_t& control
) {
    const int64_t tStartUs = esp_timer_get_time();

    InferenceResult_t res{};

    // 1. Cálculo de derivadas temporales dT/dt (°C/min) y dGas/dt (kOhm/min)
    if (sample.sensor_valid) {
        if (!s_hasPrev) {
            s_hasPrev         = true;
            s_prevTempC       = sample.temperature_c;
            s_prevGasKohm     = sample.gas_resistance_kohm;
            s_prevTimestampMs = sample.timestamp_ms;
            s_emaDtDt         = 0.0f;
            s_emaDgasDt       = 0.0f;
        } else if (sample.timestamp_ms > s_prevTimestampMs) {
            const float dtSec = static_cast<float>(sample.timestamp_ms - s_prevTimestampMs) / 1000.0f;
            if (dtSec >= 0.1f) {
                const float rawDtDt   = clampf(((sample.temperature_c - s_prevTempC) / dtSec) * 60.0f, -MAX_ABS_DT_DT, MAX_ABS_DT_DT);
                const float rawDgasDt = clampf(((sample.gas_resistance_kohm - s_prevGasKohm) / dtSec) * 60.0f, -MAX_ABS_DGAS_DT, MAX_ABS_DGAS_DT);

                s_emaDtDt   = (DERIV_EMA_ALPHA * rawDtDt)   + ((1.0f - DERIV_EMA_ALPHA) * s_emaDtDt);
                s_emaDgasDt = (DERIV_EMA_ALPHA * rawDgasDt) + ((1.0f - DERIV_EMA_ALPHA) * s_emaDgasDt);

                s_prevTempC       = sample.temperature_c;
                s_prevGasKohm     = sample.gas_resistance_kohm;
                s_prevTimestampMs = sample.timestamp_ms;
            }
        }
    }

    res.dt_dt_c_per_min      = s_emaDtDt;
    res.dgas_dt_kohm_per_min = s_emaDgasDt;

    // 2. Normalización Z-score de características
    edgeMlNormalizeFeatures(sample, res.dt_dt_c_per_min, res.norm_features);

    // 3. Inferencia (TFLite Micro o clasificador Edge embebido por defecto)
#if USE_TFLITE_MICRO
    if (s_tfliteReady) {
        if (s_inputTensor->type == kTfLiteInt8) {
            const float scale = s_inputTensor->params.scale;
            const int32_t zp  = s_inputTensor->params.zero_point;
            for (uint8_t i = 0; i < EDGE_ML_NUM_FEATURES; ++i) {
                const int32_t q = static_cast<int32_t>(roundf(res.norm_features[i] / scale)) + zp;
                s_inputTensor->data.int8[i] = static_cast<int8_t>(clampf(static_cast<float>(q), -128.0f, 127.0f));
            }
        } else {
            memcpy(s_inputTensor->data.f, res.norm_features, sizeof(res.norm_features));
        }

        if (s_interpreter->Invoke() == kTfLiteOk) {
            if (s_outputTensor->type == kTfLiteInt8) {
                const float scale = s_outputTensor->params.scale;
                const int32_t zp  = s_outputTensor->params.zero_point;
                for (uint8_t i = 0; i < EDGE_ML_NUM_CLASSES; ++i) {
                    res.class_probs[i] = clampf((static_cast<float>(s_outputTensor->data.int8[i]) - zp) * scale, 0.0f, 1.0f);
                }
            } else {
                for (uint8_t i = 0; i < EDGE_ML_NUM_CLASSES; ++i) {
                    res.class_probs[i] = clampf(s_outputTensor->data.f[i], 0.0f, 1.0f);
                }
            }
        } else {
            runFallbackEdgeClassifier(sample, control, res.dt_dt_c_per_min, res.dgas_dt_kohm_per_min, res.norm_features, res.class_probs);
        }
    } else {
        runFallbackEdgeClassifier(sample, control, res.dt_dt_c_per_min, res.dgas_dt_kohm_per_min, res.norm_features, res.class_probs);
    }
#else
    runFallbackEdgeClassifier(
        sample,
        control,
        res.dt_dt_c_per_min,
        res.dgas_dt_kohm_per_min,
        res.norm_features,
        res.class_probs
    );
#endif

    // 4. Post-procesamiento: clase ganadora, confianza, score de anomalía y política de alarma
    uint8_t bestIdx  = 0U;
    float   bestProb = res.class_probs[0];
    for (uint8_t i = 1; i < EDGE_ML_NUM_CLASSES; ++i) {
        if (res.class_probs[i] > bestProb) {
            bestProb = res.class_probs[i];
            bestIdx  = i;
        }
    }

    res.predicted_class = static_cast<AlertClass_t>(bestIdx);
    res.confidence      = clampf(bestProb, 0.0f, 1.0f);
    res.anomaly_score   = clampf(1.0f - res.class_probs[static_cast<uint8_t>(AlertClass_t::NORMAL)], 0.0f, 1.0f);
    res.alarm_triggered = (res.predicted_class != AlertClass_t::NORMAL) && !control.alarm_muted;

    const int64_t elapsedUs = esp_timer_get_time() - tStartUs;
    res.inference_time_us = (elapsedUs > 0) ? static_cast<uint32_t>(elapsedUs) : 1U;

    return res;
}
