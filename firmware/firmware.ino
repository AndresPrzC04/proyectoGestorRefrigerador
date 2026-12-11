#include <Arduino.h>
#include <WiFi.h>
#include <stdarg.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/event_groups.h>

#include "config.h"
#include "types.h"
#include "hal_sensors.h"
#include "edge_ml.h"
#include "net_client.h"

// ============================================================================
// Primitivos FreeRTOS SMP compartidos entre Core 0 (Red) y Core 1 (Sensores/ML)
// ============================================================================
static QueueHandle_t      g_sensorQueue    = nullptr;
static QueueHandle_t      g_telemetryQueue = nullptr;
static SemaphoreHandle_t  g_controlMutex   = nullptr;
static SemaphoreHandle_t  g_serialMutex    = nullptr;
static EventGroupHandle_t g_sysEvents      = nullptr;

static DeviceControl_t    g_deviceControl  = makeDefaultDeviceControl();
static bool               g_lastMlAlarm    = false;

// Bits del EventGroup de estado del sistema
constexpr EventBits_t EVT_WIFI_CONNECTED = (1U << 0);
constexpr EventBits_t EVT_ALARM_ACTIVE   = (1U << 1);
constexpr EventBits_t EVT_ML_RESET_REQ   = (1U << 2);

// ============================================================================
// Utilidades thread-safe para Serial, control bidireccional y LED local
// ============================================================================
static void serialPrintLocked(const char* line) {
    if (g_serialMutex != nullptr && xSemaphoreTake(g_serialMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        Serial.println(line);
        xSemaphoreGive(g_serialMutex);
    } else {
        Serial.println(line);
    }
}

static void serialPrintfLocked(const char* fmt, ...) {
    char buf[256];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    serialPrintLocked(buf);
}

static DeviceControl_t getControlSnapshot() {
    DeviceControl_t copy = makeDefaultDeviceControl();
    if (g_controlMutex != nullptr && xSemaphoreTake(g_controlMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        copy = g_deviceControl;
        xSemaphoreGive(g_controlMutex);
    }
    return copy;
}

static bool updateLedFromStateLocked(bool mlAlarm) {
    g_lastMlAlarm = mlAlarm;
    const bool effectiveLed = g_deviceControl.led_override_enabled
        ? g_deviceControl.led_override_state
        : (mlAlarm && !g_deviceControl.alarm_muted);
    halSetAlarmLed(effectiveLed);
    return effectiveLed;
}

static void commitControlUpdate(const DeviceControl_t& updated, bool mlResetReq) {
    if (g_controlMutex != nullptr && xSemaphoreTake(g_controlMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        g_deviceControl = updated;
        // Aplica cambios de LED override o muteo de inmediato sin esperar al siguiente ciclo
        updateLedFromStateLocked(g_lastMlAlarm);
        xSemaphoreGive(g_controlMutex);
    }

    if (mlResetReq && g_sysEvents != nullptr) {
        xEventGroupSetBits(g_sysEvents, EVT_ML_RESET_REQ);
    }
}

// ============================================================================
// Tarea 1 (Core 1 - Alta prioridad): Adquisición determinista de sensores HAL
// ============================================================================
static void taskSensors(void* /*pvParams*/) {
    TickType_t lastWakeTick = xTaskGetTickCount();

    for (;;) {
        SensorSample_t sample{};
        halSensorsRead(sample);

        // Envío no bloqueante: si la cola está llena, descarta la muestra más vieja
        if (xQueueSend(g_sensorQueue, &sample, 0) != pdTRUE) {
            SensorSample_t dropped{};
            xQueueReceive(g_sensorQueue, &dropped, 0);
            xQueueSend(g_sensorQueue, &sample, 0);
        }

        const DeviceControl_t ctrl = getControlSnapshot();
        const uint32_t intervalMs = (ctrl.sample_interval_ms >= MIN_SAMPLE_INTERVAL_MS)
            ? ctrl.sample_interval_ms
            : MIN_SAMPLE_INTERVAL_MS;

        vTaskDelayUntil(&lastWakeTick, pdMS_TO_TICKS(intervalMs));
    }
}

// ============================================================================
// Tarea 2 (Core 1 - Prioridad media-alta): Derivada dT/dt + Inferencia Edge ML
// ============================================================================
static void taskEdgeML(void* /*pvParams*/) {
    SensorSample_t sample{};

    for (;;) {
        if (xQueueReceive(g_sensorQueue, &sample, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        // Verifica solicitud remota de reinicio de historial/filtros Edge ML
        if (g_sysEvents != nullptr) {
            const EventBits_t bits = xEventGroupClearBits(g_sysEvents, EVT_ML_RESET_REQ);
            if ((bits & EVT_ML_RESET_REQ) != 0U) {
                edgeMlReset();
                serialPrintLocked("[FW] Edge ML history reset by remote command");
            }
        }

        const DeviceControl_t ctrl = getControlSnapshot();
        const InferenceResult_t inference = edgeMlInfer(sample, ctrl);

        // Actualiza actuador LED local bajo mutex compartido
        bool ledActive = false;
        if (g_controlMutex != nullptr && xSemaphoreTake(g_controlMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            ledActive = updateLedFromStateLocked(inference.alarm_triggered);
            xSemaphoreGive(g_controlMutex);
        }

        if (g_sysEvents != nullptr) {
            if (inference.alarm_triggered) {
                xEventGroupSetBits(g_sysEvents, EVT_ALARM_ACTIVE);
            } else {
                xEventGroupClearBits(g_sysEvents, EVT_ALARM_ACTIVE);
            }
        }

        TelemetryPacket_t pkt{};
        pkt.sample         = sample;
        pkt.inference      = inference;
        pkt.led_active     = ledActive;
        pkt.config_version = ctrl.config_version;

        // Publica paquete hacia Core 0 sin bloquear el pipeline en tiempo real
        if (xQueueSend(g_telemetryQueue, &pkt, 0) != pdTRUE) {
            TelemetryPacket_t dropped{};
            xQueueReceive(g_telemetryQueue, &dropped, 0);
            xQueueSend(g_telemetryQueue, &pkt, 0);
        }
    }
}

// ============================================================================
// Tarea 3 (Core 0 - Stack de Red): Wi-Fi, HTTP POST JSON y respaldo USB Serial
// ============================================================================
static void taskTelemetry(void* /*pvParams*/) {
    bool prevWifiConnected = false;
    TelemetryPacket_t pkt{};

    for (;;) {
        // 1. Mantenimiento no bloqueante de Wi-Fi
        const bool wifiConnected = netClientMaintainWiFi();
        if (wifiConnected != prevWifiConnected) {
            prevWifiConnected = wifiConnected;
            if (wifiConnected) {
                if (g_sysEvents != nullptr) {
                    xEventGroupSetBits(g_sysEvents, EVT_WIFI_CONNECTED);
                }
                serialPrintfLocked(
                    "[FW] WiFi connected | IP=%s | RSSI=%d dBm | URL=%s",
                    WiFi.localIP().toString().c_str(),
                    static_cast<int>(netClientGetRssi()),
                    SERVER_TELEMETRY_URL
                );
            } else {
                if (g_sysEvents != nullptr) {
                    xEventGroupClearBits(g_sysEvents, EVT_WIFI_CONNECTED);
                }
                serialPrintLocked("[FW] WiFi disconnected (using USB Serial fallback)");
            }
        }

        // 2. Comandos bidireccionales entrantes por USB Serial (no bloqueante)
        {
            DeviceControl_t ctrlCopy = getControlSnapshot();
            bool mlResetReq = false;
            if (netClientPollSerialControl(ctrlCopy, mlResetReq)) {
                commitControlUpdate(ctrlCopy, mlResetReq);
                serialPrintfLocked(
                    "[FW] Control updated via USB Serial (cfg_v=%lu, interval=%lu ms, led_ovr=%d)",
                    static_cast<unsigned long>(ctrlCopy.config_version),
                    static_cast<unsigned long>(ctrlCopy.sample_interval_ms),
                    ctrlCopy.led_override_enabled ? 1 : 0
                );
            }
        }

        // 3. Espera paquete de telemetría con timeout corto para mantener Serial reactivo
        if (xQueueReceive(g_telemetryQueue, &pkt, pdMS_TO_TICKS(100)) != pdTRUE) {
            continue;
        }

        // 4. Serialización JSON única (compartida entre HTTP POST y respaldo USB Serial)
        const String jsonPayload = netClientBuildTelemetryJson(pkt);

        // 5. Envío HTTP POST a desktop_app/ y parseo de respuesta bidireccional
        DeviceControl_t ctrlCopy = getControlSnapshot();
        const NetSendStatus_t netStatus = netClientPostTelemetry(jsonPayload, ctrlCopy);

        if (netStatus.control_updated || netStatus.ml_reset_requested) {
            commitControlUpdate(ctrlCopy, netStatus.ml_reset_requested);
            serialPrintfLocked(
                "[FW] Control updated via HTTP response (cfg_v=%lu, interval=%lu ms, led_ovr=%d)",
                static_cast<unsigned long>(ctrlCopy.config_version),
                static_cast<unsigned long>(ctrlCopy.sample_interval_ms),
                ctrlCopy.led_override_enabled ? 1 : 0
            );
        }

        // 6. Emisión NDJSON por USB Serial (siempre activa o como respaldo cuando HTTP falla)
#if SERIAL_TELEMETRY_ALWAYS
        serialPrintLocked(jsonPayload.c_str());
#else
        if (!netStatus.http_ok) {
            serialPrintLocked(jsonPayload.c_str());
        }
#endif
    }
}

// ============================================================================
// Punto de entrada Arduino-ESP32 + arranque FreeRTOS SMP
// ============================================================================
void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(300);

    g_sensorQueue    = xQueueCreate(SENSOR_QUEUE_LEN, sizeof(SensorSample_t));
    g_telemetryQueue = xQueueCreate(TELEMETRY_QUEUE_LEN, sizeof(TelemetryPacket_t));
    g_controlMutex   = xSemaphoreCreateMutex();
    g_serialMutex    = xSemaphoreCreateMutex();
    g_sysEvents      = xEventGroupCreate();

    if (g_sensorQueue == nullptr || g_telemetryQueue == nullptr ||
        g_controlMutex == nullptr || g_serialMutex == nullptr ||
        g_sysEvents == nullptr) {
        Serial.println("[FW][FATAL] Failed to allocate FreeRTOS primitives");
        for (;;) {
            delay(1000);
        }
    }

    serialPrintfLocked(
        "[FW] Booting %s v%s | Mode=%s | Cores=%d | FreeHeap=%lu B",
        DEVICE_ID,
        FIRMWARE_VERSION,
        USE_WOKWI_SIM ? "WOKWI_SIM (DHT22+ADC+BTN)" : "HARDWARE (BME280+MQ135+LDR)",
        ESP.getChipCores(),
        static_cast<unsigned long>(ESP.getFreeHeap())
    );

    const bool halOk = halSensorsInit();
    serialPrintfLocked("[FW] HAL sensors init: %s", halOk ? "OK" : "DEGRADED (will retry)");

    const bool mlOk = edgeMlInit();
    serialPrintfLocked(
        "[FW] Edge ML init: %s (%s)",
        mlOk ? "OK" : "FALLBACK",
        USE_TFLITE_MICRO ? "TFLite Micro" : "Built-in Softmax Classifier"
    );

    netClientInit();
    serialPrintfLocked("[FW] Target endpoint: %s", SERVER_TELEMETRY_URL);

    // Core 1: Adquisición determinista y Edge ML
    xTaskCreatePinnedToCore(
        taskSensors,
        "TaskSensors",
        TASK_SENSOR_STACK,
        nullptr,
        TASK_SENSOR_PRIO,
        nullptr,
        CORE_APP
    );

    xTaskCreatePinnedToCore(
        taskEdgeML,
        "TaskEdgeML",
        TASK_ML_STACK,
        nullptr,
        TASK_ML_PRIO,
        nullptr,
        CORE_APP
    );

    // Core 0: Conectividad Wi-Fi, HTTP POST y USB Serial NDJSON
    xTaskCreatePinnedToCore(
        taskTelemetry,
        "TaskTelemetry",
        TASK_NET_STACK,
        nullptr,
        TASK_NET_PRIO,
        nullptr,
        CORE_NET
    );

    serialPrintLocked("[FW] FreeRTOS SMP tasks launched (Core1: Sensors+ML | Core0: Net+Serial)");
}

void loop() {
    // Toda la ejecución corre en tareas FreeRTOS dedicadas; liberamos el stack de loopTask
    vTaskDelete(nullptr);
}
