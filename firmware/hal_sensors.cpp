#include "hal_sensors.h"
#include "config.h"

#include <Arduino.h>
#include <math.h>

#if USE_WOKWI_SIM
  #include <DHT.h>
  static DHT s_dht(PIN_DHT22, DHT22);
#else
  #include <Wire.h>
  #include <Adafruit_Sensor.h>
  #include <Adafruit_BME280.h>
  #include <Adafruit_BMP280.h>
  static Adafruit_BME280 s_bme;
  static Adafruit_BMP280 s_bmp(&Wire);
#endif

// ============================================================================
// Estado interno encapsulado del módulo HAL
// ============================================================================
namespace {

bool            s_sensorReady    = false;
EnvSensorType_t s_envType        = EnvSensorType_t::NONE;
uint8_t         s_envAddr        = 0U;
bool            s_ledState       = false;
uint32_t        s_sampleSeq      = 0U;

// Seguimiento de puerta abierta continua
bool            s_doorPrevState  = false;
uint32_t        s_doorOpenedAtMs = 0U;

// Estado de línea base MQ-135 (calibración durante los primeros MQ135_BASELINE_WINDOW_MS)
uint32_t        s_mqCalibStartMs = 0U;
double          s_mqBaselineSum  = 0.0;
uint32_t        s_mqBaselineCnt  = 0U;
float           s_mqBaseline     = 0.0f;
bool            s_mqCalibrated   = false;

// Últimos valores válidos para degradación controlada ante error puntual de lectura
float           s_lastTempC      = 22.0f;
float           s_lastHumPct     = 55.0f;
float           s_lastPressHpa   = 1013.25f;
float           s_lastVocIndex   = MQ135_VOC_BASELINE_INDEX;

constexpr uint8_t LDR_OVERSAMPLE_COUNT     = 4;
constexpr float   BMP280_NOMINAL_HUMIDITY  = 55.0f;
constexpr uint8_t CHIP_ID_REG_ADDR         = 0xD0U;
constexpr uint8_t CHIP_ID_BME280           = 0x60U;
constexpr uint8_t CHIP_ID_BMP280           = 0x58U;
constexpr uint8_t CHIP_ID_BME680           = 0x61U;

#if USE_WOKWI_SIM
constexpr uint8_t DOOR_DEBOUNCE_SAMPLES    = 3;
#endif

inline float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

// Convierte voc_index [50..500] en una resistencia equivalente [300..5 kOhm]
// para mantener coherente el campo heredado gas_resistance_kohm del contrato JSON.
inline float vocIndexToEquivGasKohm(float vocIndex) {
    const float ratio = clampf(
        (vocIndex - MQ135_VOC_INDEX_MIN) / (MQ135_VOC_INDEX_MAX - MQ135_VOC_INDEX_MIN),
        0.0f,
        1.0f
    );
    return 300.0f - (ratio * 295.0f);
}

uint16_t readAdcAverage(uint8_t pin, uint8_t samples) {
    uint32_t accum = 0U;
    for (uint8_t i = 0U; i < samples; ++i) {
        accum += static_cast<uint32_t>(analogRead(pin));
        if (i + 1U < samples) {
            delayMicroseconds(500);
        }
    }
    return static_cast<uint16_t>(accum / samples);
}

#if USE_WOKWI_SIM
bool readRawDoorBtn() {
    const int level = digitalRead(PIN_DOOR_BTN);
  #if DOOR_ACTIVE_LOW
    return (level == LOW);
  #else
    return (level == HIGH);
  #endif
}
#else
bool readBoschChipId(uint8_t addr, uint8_t& outChipId) {
    Wire.beginTransmission(addr);
    Wire.write(CHIP_ID_REG_ADDR);
    if (Wire.endTransmission(false) != 0U) {
        return false;
    }
    if (Wire.requestFrom(addr, static_cast<uint8_t>(1U)) != 1) {
        return false;
    }
    outChipId = Wire.read();
    return true;
}

void scanI2cBus(uint8_t& outBoschAddr, uint8_t& outChipId) {
    outBoschAddr = 0U;
    outChipId    = 0U;

    Serial.printf("[I2C] Escaneando bus I2C (SDA=GPIO%d, SCL=GPIO%d, 0x08..0x77)...\n", PIN_I2C_SDA, PIN_I2C_SCL);
    uint8_t foundCount = 0U;

    for (uint8_t addr = 0x08U; addr <= 0x77U; ++addr) {
        Wire.beginTransmission(addr);
        const uint8_t err = Wire.endTransmission();
        if (err == 0U) {
            ++foundCount;
            Serial.printf("[I2C] Dispositivo encontrado en 0x%02X\n", addr);

            if (addr == BME280_ADDR_PRIMARY || addr == BME280_ADDR_ALT) {
                uint8_t chipId = 0U;
                if (readBoschChipId(addr, chipId)) {
                    const char* chipName = "Desconocido";
                    if (chipId == CHIP_ID_BME280) {
                        chipName = "BME280";
                    } else if (chipId == CHIP_ID_BMP280) {
                        chipName = "BMP280 - sin sensor de humedad";
                    } else if (chipId == CHIP_ID_BME680) {
                        chipName = "BME680";
                    }
                    Serial.printf("[I2C] 0x%02X Chip ID (0xD0) = 0x%02X (%s)\n", addr, chipId, chipName);

                    if (outBoschAddr == 0U && (chipId == CHIP_ID_BME280 || chipId == CHIP_ID_BMP280)) {
                        outBoschAddr = addr;
                        outChipId    = chipId;
                    }
                } else {
                    Serial.printf("[I2C] 0x%02X fallo al leer registro Chip ID 0xD0\n", addr);
                }
            }
        }
    }

    if (foundCount == 0U) {
        Serial.println("[I2C] No se encontraron dispositivos I2C (revisar cableado SDA/SCL y alimentacion 3.3V)");
    } else {
        Serial.printf("[I2C] Escaneo finalizado: %u dispositivo(s) encontrado(s)\n", foundCount);
    }
}

bool initEnvSensor(bool runScan = true) {
    s_envType = EnvSensorType_t::NONE;
    s_envAddr = 0U;

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);

    uint8_t detectedAddr = 0U;
    uint8_t detectedId   = 0U;

    if (runScan) {
        scanI2cBus(detectedAddr, detectedId);
    } else {
        const uint8_t addrs[2] = { BME280_ADDR_PRIMARY, BME280_ADDR_ALT };
        for (uint8_t i = 0U; i < 2U; ++i) {
            uint8_t cid = 0U;
            if (readBoschChipId(addrs[i], cid) && (cid == CHIP_ID_BME280 || cid == CHIP_ID_BMP280)) {
                detectedAddr = addrs[i];
                detectedId   = cid;
                break;
            }
        }
    }

    if (detectedId == CHIP_ID_BME280 && detectedAddr != 0U) {
        if (s_bme.begin(detectedAddr, &Wire)) {
            s_bme.setSampling(
                Adafruit_BME280::MODE_NORMAL,
                Adafruit_BME280::SAMPLING_X8,   // Temperatura
                Adafruit_BME280::SAMPLING_X4,   // Presión
                Adafruit_BME280::SAMPLING_X2,   // Humedad
                Adafruit_BME280::FILTER_X4,     // Filtro IIR
                Adafruit_BME280::STANDBY_MS_500
            );
            s_envType = EnvSensorType_t::BME280;
            s_envAddr = detectedAddr;
            Serial.printf("[HAL] Sensor ambiental activo: BME280 (0x%02X, Chip ID 0x60)\n", s_envAddr);
            return true;
        }
    } else if (detectedId == CHIP_ID_BMP280 && detectedAddr != 0U) {
        if (s_bmp.begin(detectedAddr)) {
            s_bmp.setSampling(
                Adafruit_BMP280::MODE_NORMAL,
                Adafruit_BMP280::SAMPLING_X8,   // Temperatura
                Adafruit_BMP280::SAMPLING_X4,   // Presión
                Adafruit_BMP280::FILTER_X4,     // Filtro IIR
                Adafruit_BMP280::STANDBY_MS_500
            );
            s_envType = EnvSensorType_t::BMP280;
            s_envAddr = detectedAddr;
            Serial.printf("[HAL] Sensor ambiental activo: BMP280 (0x%02X, Chip ID 0x58, humedad nominal 55.0%%)\n", s_envAddr);
            return true;
        }
    }

    return false;
}

bool evaluateLdrDoorOpen(uint16_t ldrVal) {
  #if LDR_INVERT_LOGIC
    return (ldrVal < LDR_DOOR_OPEN_THRESHOLD);
  #else
    return (ldrVal > LDR_DOOR_OPEN_THRESHOLD);
  #endif
}

float updateMq135AndComputeVocIndex(uint16_t adcAvg, uint32_t nowMs) {
    const uint32_t elapsedMs = nowMs - s_mqCalibStartMs;

    if (!s_mqCalibrated) {
        s_mqBaselineSum += static_cast<double>(adcAvg);
        s_mqBaselineCnt++;
        s_mqBaseline = static_cast<float>(s_mqBaselineSum / static_cast<double>(s_mqBaselineCnt));

        if (elapsedMs >= MQ135_BASELINE_WINDOW_MS) {
            s_mqCalibrated = true;
        }
    }

    // Mapeo del incremento sobre mqBaseline a escala voc_index [50.0 .. 500.0]
    //   delta == 0   => ~100.0 (línea base de aire limpio)
    //   delta >  0   => sube proporcionalmente (gases/alcohol superan 220.0)
    //   delta <  0   => desciende suavemente hacia 50.0 (aire más limpio que en arranque)
    const float delta = static_cast<float>(adcAvg) - s_mqBaseline;
    float vocIndex = MQ135_VOC_BASELINE_INDEX;

    if (delta >= 0.0f) {
        vocIndex = MQ135_VOC_BASELINE_INDEX + (delta * MQ135_VOC_GAIN_PER_COUNT);
    } else {
        vocIndex = MQ135_VOC_BASELINE_INDEX + (delta * 0.15f);
    }

    return clampf(vocIndex, MQ135_VOC_INDEX_MIN, MQ135_VOC_INDEX_MAX);
}
#endif

} // namespace

// ============================================================================
// Implementación pública HAL
// ============================================================================

bool halSensorsInit() {
    // 1. Alarma local (PIN_ALARM = GPIO 6 en ambos modos)
    pinMode(PIN_ALARM, OUTPUT);
    halSetAlarmLed(false);

    // 2. Configuración ADC común (12 bits: 0..4095)
    analogReadResolution(ADC_RESOLUTION_BITS);

    halSensorsResetMqBaseline();

#if USE_WOKWI_SIM
    // 3A. Modo Simulador Wokwi (DHT22 + Potenciómetro VOC + Botón puerta)
    pinMode(PIN_DOOR_BTN, INPUT_PULLUP);
    analogSetPinAttenuation(PIN_VOC_ADC, ADC_11db);
    s_dht.begin();
    s_mqCalibrated = true; // En simulación no requiere calentamiento de 30 s

    s_doorPrevState  = halReadDoorOpen();
    s_doorOpenedAtMs = s_doorPrevState ? millis() : 0U;
    s_sensorReady    = true;
    return true;
#else
    // 3B. Modo Hardware físico (BME280/BMP280 I2C + MQ-135 ADC1 + LDR ADC1)
    analogSetPinAttenuation(PIN_MQ135, ADC_11db);
    analogSetPinAttenuation(PIN_LDR, ADC_11db);

    s_sensorReady    = initEnvSensor(true);
    s_doorPrevState  = halReadDoorOpen();
    s_doorOpenedAtMs = s_doorPrevState ? millis() : 0U;
    return s_sensorReady;
#endif
}

EnvSensorType_t halSensorsGetEnvType() {
    return s_envType;
}

const char* halSensorsGetEnvTypeName() {
    switch (s_envType) {
        case EnvSensorType_t::BME280: return "BME280";
        case EnvSensorType_t::BMP280: return "BMP280";
        default:                      return "NONE";
    }
}

void halSensorsResetMqBaseline() {
    s_mqCalibStartMs = millis();
    s_mqBaselineSum  = 0.0;
    s_mqBaselineCnt  = 0U;
    s_mqBaseline     = 0.0f;
    s_mqCalibrated   = (USE_WOKWI_SIM != 0);
}

float halSensorsGetMqBaseline() {
    return s_mqBaseline;
}

bool halSensorsIsMqCalibrated() {
    return s_mqCalibrated;
}

uint16_t halReadLdrRaw() {
#if USE_WOKWI_SIM
    return 0U;
#else
    return readAdcAverage(PIN_LDR, LDR_OVERSAMPLE_COUNT);
#endif
}

bool halReadDoorOpen() {
#if USE_WOKWI_SIM
    uint8_t activeVotes = 0U;
    for (uint8_t i = 0U; i < DOOR_DEBOUNCE_SAMPLES; ++i) {
        if (readRawDoorBtn()) {
            ++activeVotes;
        }
        if (i + 1U < DOOR_DEBOUNCE_SAMPLES) {
            delay(2);
        }
    }
    return (activeVotes > (DOOR_DEBOUNCE_SAMPLES / 2U));
#else
    const uint16_t ldrVal = halReadLdrRaw();
    return evaluateLdrDoorOpen(ldrVal);
#endif
}

bool halSensorsRead(SensorSample_t& out) {
    const uint32_t nowMs = millis();

    out = {};
    out.seq          = ++s_sampleSeq;
    out.timestamp_ms = static_cast<uint64_t>(nowMs);
    out.simulated    = (USE_WOKWI_SIM != 0);

#if USE_WOKWI_SIM
    // --- Puerta (botón pulsador Wokwi) ---
    const bool doorOpen = halReadDoorOpen();
    out.ldr_adc_raw     = 0U;
    out.door_open       = doorOpen;

    // --- Potenciómetro VOC (promedio 10 lecturas en GPIO 4 -> voc_index 50..500) ---
    const uint16_t adcAvg = readAdcAverage(PIN_VOC_ADC, MQ135_ADC_SAMPLES);
    out.voc_adc_raw       = adcAvg;
    out.mq_calibrated     = true;

    const float adcNorm  = static_cast<float>(adcAvg) / 4095.0f;
    const float vocIndex = MQ135_VOC_INDEX_MIN +
                           (adcNorm * (MQ135_VOC_INDEX_MAX - MQ135_VOC_INDEX_MIN));
    out.voc_index           = vocIndex;
    out.gas_resistance_kohm = vocIndexToEquivGasKohm(vocIndex);
    s_lastVocIndex          = vocIndex;

    // --- DHT22 (temperatura y humedad) ---
    const float t = s_dht.readTemperature();
    const float h = s_dht.readHumidity();

    if (!isnan(t) && !isnan(h)) {
        out.temperature_c = t;
        out.humidity_pct  = h;
        out.pressure_hpa  = 1013.25f;
        out.sensor_valid  = true;

        s_lastTempC    = t;
        s_lastHumPct   = h;
        s_lastPressHpa = 1013.25f;
    } else {
        out.temperature_c = s_lastTempC;
        out.humidity_pct  = s_lastHumPct;
        out.pressure_hpa  = s_lastPressHpa;
        out.sensor_valid  = false;
    }
#else
    // --- LDR (GPIO 5, ADC1 12 bits) -> detección de puerta abierta por luz ---
    const uint16_t ldrVal = halReadLdrRaw();
    const bool doorOpen   = evaluateLdrDoorOpen(ldrVal);
    out.ldr_adc_raw       = ldrVal;
    out.door_open         = doorOpen;

    // --- MQ-135 (GPIO 4, ADC1 12 bits, promedio de 10 lecturas rápidas + línea base 30s) ---
    const uint16_t mqAvg  = readAdcAverage(PIN_MQ135, MQ135_ADC_SAMPLES);
    const float vocIndex  = updateMq135AndComputeVocIndex(mqAvg, nowMs);
    out.voc_adc_raw         = mqAvg;
    out.voc_index           = vocIndex;
    out.gas_resistance_kohm = vocIndexToEquivGasKohm(vocIndex);
    out.mq_calibrated       = s_mqCalibrated;
    s_lastVocIndex          = vocIndex;

    // --- Sensor ambiental I2C: auto-detección BME280 (0x60) o BMP280 (0x58) ---
    if (!s_sensorReady) {
        static uint8_t s_retryCount = 0U;
        const bool shouldScan = ((s_retryCount++ % 5U) == 0U);
        s_sensorReady = initEnvSensor(shouldScan);
    }

    if (s_sensorReady && s_envType == EnvSensorType_t::BME280) {
        const float t    = s_bme.readTemperature();
        const float h    = s_bme.readHumidity();
        const float pHpa = s_bme.readPressure() / 100.0f;

        const bool valid = (!isnan(t) && !isnan(h) && !isnan(pHpa) && pHpa > 300.0f && pHpa < 1200.0f);
        if (valid) {
            out.temperature_c = t;
            out.humidity_pct  = h;
            out.pressure_hpa  = pHpa;
            out.sensor_valid  = true;

            s_lastTempC    = t;
            s_lastHumPct   = h;
            s_lastPressHpa = pHpa;
        } else {
            s_sensorReady     = false;
            out.temperature_c = s_lastTempC;
            out.humidity_pct  = s_lastHumPct;
            out.pressure_hpa  = s_lastPressHpa;
            out.sensor_valid  = false;
        }
    } else if (s_sensorReady && s_envType == EnvSensorType_t::BMP280) {
        const float t    = s_bmp.readTemperature();
        const float pHpa = s_bmp.readPressure() / 100.0f;

        const bool valid = (!isnan(t) && !isnan(pHpa) && pHpa > 300.0f && pHpa < 1200.0f);
        if (valid) {
            out.temperature_c = t;
            out.humidity_pct  = BMP280_NOMINAL_HUMIDITY; // 55.0% nominal (BMP280 no mide humedad)
            out.pressure_hpa  = pHpa;
            out.sensor_valid  = true;

            s_lastTempC    = t;
            s_lastHumPct   = BMP280_NOMINAL_HUMIDITY;
            s_lastPressHpa = pHpa;
        } else {
            s_sensorReady     = false;
            out.temperature_c = s_lastTempC;
            out.humidity_pct  = BMP280_NOMINAL_HUMIDITY;
            out.pressure_hpa  = s_lastPressHpa;
            out.sensor_valid  = false;
        }
    } else {
        out.temperature_c = s_lastTempC;
        out.humidity_pct  = s_lastHumPct;
        out.pressure_hpa  = s_lastPressHpa;
        out.sensor_valid  = false;
    }
#endif

    // Actualización común del contador de segundos continuos con puerta abierta
    if (out.door_open) {
        if (!s_doorPrevState) {
            s_doorOpenedAtMs = nowMs;
        }
        out.door_open_sec = (nowMs - s_doorOpenedAtMs) / 1000U;
    } else {
        s_doorOpenedAtMs  = 0U;
        out.door_open_sec = 0U;
    }
    s_doorPrevState = out.door_open;

    return out.sensor_valid;
}

void halSetAlarmLed(bool on) {
    s_ledState = on;
    digitalWrite(PIN_ALARM, on ? HIGH : LOW);
}

bool halGetAlarmLed() {
    return s_ledState;
}
