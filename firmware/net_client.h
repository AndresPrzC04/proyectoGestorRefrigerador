#pragma once

#include <Arduino.h>
#include <stdbool.h>
#include "types.h"

// Resultado detallado de una transmisión HTTP POST a desktop_app/
struct NetSendStatus_t {
    bool http_attempted;
    bool http_ok;
    int  http_code;
    bool control_updated;
    bool ml_reset_requested;
};

// Configura Wi-Fi STA (no bloqueante) y buffers del cliente de red/Serial.
void netClientInit();

// Mantiene la conexión Wi-Fi activa sin bloquear la tarea de telemetría.
// Retorna true si Wi-Fi está conectado actualmente.
bool netClientMaintainWiFi();

// Indica si hay conectividad Wi-Fi y devuelve el RSSI actual (o -127 si desconectado).
bool   netClientIsConnected();
int8_t netClientGetRssi();

// Serializa el paquete de telemetría a una cadena JSON compacta (NDJSON).
String netClientBuildTelemetryJson(const TelemetryPacket_t& pkt);

// Envía la trama JSON vía HTTP POST a SERVER_TELEMETRY_URL y parsea la respuesta
// bidireccional de control en `inOutControl`.
NetSendStatus_t netClientPostTelemetry(
    const String& jsonPayload,
    DeviceControl_t& inOutControl
);

// Lee de forma no bloqueante posibles comandos JSON entrantes por USB Serial
// (mismo formato que la respuesta HTTP bidireccional).
// Retorna true si se aplicó algún cambio en `inOutControl` o `outMlResetRequested`.
bool netClientPollSerialControl(
    DeviceControl_t& inOutControl,
    bool& outMlResetRequested
);

// Parsea una cadena JSON de control (raíz o subobjeto "control") y actualiza `inOutControl`.
bool netClientApplyControlJson(
    const String& jsonBody,
    DeviceControl_t& inOutControl,
    bool& outMlResetRequested
);
