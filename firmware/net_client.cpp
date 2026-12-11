#include "net_client.h"
#include "config.h"

#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <math.h>
#include <string.h>

// Compatibilidad transparente entre ArduinoJson v6 y v7
#if defined(ARDUINOJSON_VERSION_MAJOR) && (ARDUINOJSON_VERSION_MAJOR >= 7)
  using TelemetryJsonDoc = JsonDocument;
  using ControlJsonDoc   = JsonDocument;
#else
  using TelemetryJsonDoc = StaticJsonDocument<1024>;
  using ControlJsonDoc   = StaticJsonDocument<512>;
#endif

namespace {

uint32_t s_lastReconnectMs = 0U;
bool     s_wifiStarted     = false;

// Buffer de línea para comandos JSON entrantes por USB Serial
char     s_serialCmdBuf[SERIAL_CMD_BUF_SIZE];
size_t   s_serialCmdLen = 0U;

void beginWiFiConnection() {
    if (WIFI_CHANNEL > 0) {
        WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL);
    } else {
        WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
    s_lastReconnectMs = millis();
    s_wifiStarted     = true;
}

inline float round2(float v) {
    return roundf(v * 100.0f) / 100.0f;
}

inline float round3(float v) {
    return roundf(v * 1000.0f) / 1000.0f;
}

} // namespace

// ============================================================================
// Implementación pública del cliente de red y respaldo Serial
// ============================================================================

void netClientInit() {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false); // Evita latencias en HTTP POST y mejora estabilidad en Wokwi
    WiFi.setAutoReconnect(true);
    beginWiFiConnection();
}

bool netClientIsConnected() {
    return (WiFi.status() == WL_CONNECTED);
}

int8_t netClientGetRssi() {
    if (!netClientIsConnected()) {
        return -127;
    }
    return static_cast<int8_t>(WiFi.RSSI());
}

bool netClientMaintainWiFi() {
    if (netClientIsConnected()) {
        return true;
    }

    const uint32_t nowMs = millis();
    if (!s_wifiStarted || (nowMs - s_lastReconnectMs >= WIFI_RECONNECT_INTERVAL_MS)) {
        WiFi.disconnect(false);
        beginWiFiConnection();
    }
    return false;
}

String netClientBuildTelemetryJson(const TelemetryPacket_t& pkt) {
    TelemetryJsonDoc doc;

    doc["device_id"]    = DEVICE_ID;
    doc["fw_version"]   = FIRMWARE_VERSION;
    doc["seq"]          = pkt.sample.seq;
    doc["timestamp_ms"] = pkt.sample.timestamp_ms;
    doc["simulated"]    = pkt.sample.simulated;

    // Bloque de sensores (HAL) - mantiene intacto el contrato JSON con desktop_app/
    doc["sensors"]["temperature_c"]       = round2(pkt.sample.temperature_c);
    doc["sensors"]["humidity_pct"]        = round2(pkt.sample.humidity_pct);
    doc["sensors"]["pressure_hpa"]        = round2(pkt.sample.pressure_hpa);
    doc["sensors"]["voc_index"]           = round2(pkt.sample.voc_index);
    doc["sensors"]["gas_resistance_kohm"] = round2(pkt.sample.gas_resistance_kohm);
    doc["sensors"]["voc_adc_raw"]         = pkt.sample.voc_adc_raw;
    doc["sensors"]["ldr_adc_raw"]         = pkt.sample.ldr_adc_raw;
    doc["sensors"]["mq_calibrated"]       = pkt.sample.mq_calibrated;
    doc["sensors"]["door_open"]           = pkt.sample.door_open;
    doc["sensors"]["door_open_sec"]       = pkt.sample.door_open_sec;
    doc["sensors"]["valid"]               = pkt.sample.sensor_valid;

    // Bloque Edge ML
    doc["edge_ml"]["dt_dt_c_per_min"]      = round3(pkt.inference.dt_dt_c_per_min);
    doc["edge_ml"]["dgas_dt_kohm_per_min"] = round2(pkt.inference.dgas_dt_kohm_per_min);
    doc["edge_ml"]["anomaly_score"]        = round3(pkt.inference.anomaly_score);
    doc["edge_ml"]["confidence"]           = round3(pkt.inference.confidence);
    doc["edge_ml"]["class_id"]             = static_cast<uint8_t>(pkt.inference.predicted_class);
    doc["edge_ml"]["class_name"]           = alertClassToString(pkt.inference.predicted_class);
    doc["edge_ml"]["alarm"]                = pkt.inference.alarm_triggered;
    doc["edge_ml"]["inference_us"]         = pkt.inference.inference_time_us;

    // Estado del dispositivo y salud del sistema
    const bool wifiUp = netClientIsConnected();
    doc["status"]["led_active"]     = pkt.led_active;
    doc["status"]["wifi_connected"] = wifiUp;
    doc["status"]["wifi_rssi"]      = netClientGetRssi();
    doc["status"]["free_heap"]      = ESP.getFreeHeap();
    doc["status"]["config_version"] = pkt.config_version;

    String payload;
    payload.reserve(640);
    serializeJson(doc, payload);
    return payload;
}

bool netClientApplyControlJson(
    const String& jsonBody,
    DeviceControl_t& inOutControl,
    bool& outMlResetRequested
) {
    outMlResetRequested = false;

    if (jsonBody.length() < 2) {
        return false;
    }

    ControlJsonDoc doc;
    const DeserializationError err = deserializeJson(doc, jsonBody);
    if (err) {
        return false;
    }

    // Soporta tanto respuesta plana {...} como anidada {"status":"ok","control":{...}}
    JsonVariantConst root = doc.as<JsonVariantConst>();
    JsonVariantConst ctrl = !root["control"].isNull() ? root["control"] : root;

    bool changed = false;

    // Control de LED: soporta shorthand "led": "on"|"off"|"auto" o banderas explícitas
    if (!ctrl["led"].isNull()) {
        const char* ledMode = ctrl["led"].as<const char*>();
        if (ledMode != nullptr) {
            if (strcmp(ledMode, "on") == 0) {
                inOutControl.led_override_enabled = true;
                inOutControl.led_override_state   = true;
                changed = true;
            } else if (strcmp(ledMode, "off") == 0) {
                inOutControl.led_override_enabled = true;
                inOutControl.led_override_state   = false;
                changed = true;
            } else if (strcmp(ledMode, "auto") == 0) {
                inOutControl.led_override_enabled = false;
                changed = true;
            }
        }
    }

    if (!ctrl["led_override"].isNull()) {
        inOutControl.led_override_enabled = ctrl["led_override"].as<bool>();
        changed = true;
    }
    if (!ctrl["led_state"].isNull()) {
        inOutControl.led_override_state = ctrl["led_state"].as<bool>();
        changed = true;
    }
    if (!ctrl["alarm_muted"].isNull()) {
        inOutControl.alarm_muted = ctrl["alarm_muted"].as<bool>();
        changed = true;
    }

    if (!ctrl["sample_interval_ms"].isNull()) {
        uint32_t interval = ctrl["sample_interval_ms"].as<uint32_t>();
        if (interval < MIN_SAMPLE_INTERVAL_MS) interval = MIN_SAMPLE_INTERVAL_MS;
        if (interval > MAX_SAMPLE_INTERVAL_MS) interval = MAX_SAMPLE_INTERVAL_MS;
        if (interval != inOutControl.sample_interval_ms) {
            inOutControl.sample_interval_ms = interval;
            changed = true;
        }
    }

    if (!ctrl["temp_high_c"].isNull()) {
        const float v = ctrl["temp_high_c"].as<float>();
        if (isfinite(v) && v > -40.0f && v < 85.0f) {
            inOutControl.temp_high_c = v;
            changed = true;
        }
    }
    if (!ctrl["temp_low_c"].isNull()) {
        const float v = ctrl["temp_low_c"].as<float>();
        if (isfinite(v) && v > -40.0f && v < 85.0f) {
            inOutControl.temp_low_c = v;
            changed = true;
        }
    }
    if (!ctrl["voc_high_index"].isNull()) {
        const float v = ctrl["voc_high_index"].as<float>();
        if (isfinite(v) && v >= MQ135_VOC_INDEX_MIN && v <= MQ135_VOC_INDEX_MAX) {
            inOutControl.voc_high_index = v;
            changed = true;
        }
    }
    if (!ctrl["voc_low_kohm"].isNull()) {
        const float v = ctrl["voc_low_kohm"].as<float>();
        if (isfinite(v) && v >= 1.0f && v <= 500.0f) {
            inOutControl.voc_low_kohm = v;
            changed = true;
        }
    }
    if (!ctrl["dt_dt_threshold"].isNull()) {
        const float v = ctrl["dt_dt_threshold"].as<float>();
        if (isfinite(v) && v >= 0.1f && v <= 20.0f) {
            inOutControl.dt_dt_threshold = v;
            changed = true;
        }
    }
    if (!ctrl["door_alarm_sec"].isNull()) {
        uint32_t sec = ctrl["door_alarm_sec"].as<uint32_t>();
        if (sec < 1U)    sec = 1U;
        if (sec > 3600U) sec = 3600U;
        inOutControl.door_alarm_sec = sec;
        changed = true;
    }

    if (!ctrl["reset_ml"].isNull() && ctrl["reset_ml"].as<bool>()) {
        outMlResetRequested = true;
    }

    if (changed) {
        inOutControl.config_version++;
    }

    return changed;
}

NetSendStatus_t netClientPostTelemetry(
    const String& jsonPayload,
    DeviceControl_t& inOutControl
) {
    NetSendStatus_t status{};

    if (!netClientIsConnected()) {
        return status;
    }

    status.http_attempted = true;

    WiFiClient client;
    HTTPClient http;
    http.setTimeout(HTTP_TIMEOUT_MS);
    http.setReuse(false);

    if (!http.begin(client, SERVER_TELEMETRY_URL)) {
        status.http_code = -1;
        return status;
    }

    http.addHeader("Content-Type", "application/json");
    http.addHeader("X-Device-Id", DEVICE_ID);
    http.addHeader("X-Fw-Version", FIRMWARE_VERSION);

    const int httpCode = http.POST(jsonPayload);
    status.http_code = httpCode;

    if (httpCode >= 200 && httpCode < 300) {
        status.http_ok = true;
        const String respBody = http.getString();
        if (respBody.length() > 0) {
            status.control_updated = netClientApplyControlJson(
                respBody,
                inOutControl,
                status.ml_reset_requested
            );
        }
    }

    http.end();
    return status;
}

bool netClientPollSerialControl(
    DeviceControl_t& inOutControl,
    bool& outMlResetRequested
) {
    outMlResetRequested = false;
    bool updated = false;

    while (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());

        if (c == '\r') {
            continue;
        }

        if (c == '\n') {
            if (s_serialCmdLen > 0U) {
                s_serialCmdBuf[s_serialCmdLen] = '\0';
                // Solo intenta parsear líneas que parezcan objetos JSON
                if (s_serialCmdBuf[0] == '{') {
                    bool resetReq = false;
                    const bool changed = netClientApplyControlJson(
                        String(s_serialCmdBuf),
                        inOutControl,
                        resetReq
                    );
                    if (changed)  updated = true;
                    if (resetReq) outMlResetRequested = true;
                }
                s_serialCmdLen = 0U;
            }
            continue;
        }

        if (s_serialCmdLen + 1U < SERIAL_CMD_BUF_SIZE) {
            s_serialCmdBuf[s_serialCmdLen++] = c;
        } else {
            // Descarte seguro ante desbordamiento de línea
            s_serialCmdLen = 0U;
        }
    }

    return (updated || outMlResetRequested);
}
