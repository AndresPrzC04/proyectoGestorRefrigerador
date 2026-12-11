#pragma once

#include "types.h"

// Inicializa el motor Edge ML (o el intérprete TFLite Micro si USE_TFLITE_MICRO == 1)
bool edgeMlInit();

// Reinicia el historial de derivadas (dT/dt y dGas/dt) y filtros internos
void edgeMlReset();

// Normaliza el vector de entrada [temp_c, humidity_pct, gas_kohm, dt_dt, door_feature]
// mediante estandarización Z-score acotada a [-5.0, 5.0], lista para tensores TFLite Micro.
void edgeMlNormalizeFeatures(
    const SensorSample_t& sample,
    float dtDtCPerMin,
    float outNorm[EDGE_ML_NUM_FEATURES]
);

// Ejecuta cálculo de derivadas, normalización e inferencia Edge AI, devolviendo
// probabilidades por clase, índice de anomalía, clase ganadora y latencia en us.
InferenceResult_t edgeMlInfer(
    const SensorSample_t& sample,
    const DeviceControl_t& control
);
