#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "types.h"

// Tipo de sensor ambiental I2C detectado automáticamente por registro Chip ID (0xD0)
enum class EnvSensorType_t : uint8_t {
    NONE   = 0,
    BME280 = 1, // Chip ID 0x60: temperatura, humedad y presión reales
    BMP280 = 2  // Chip ID 0x58: temperatura y presión reales, humedad nominal (55.0%)
};

// Inicializa los periféricos de sensores y alarma local según USE_WOKWI_SIM:
//   - USE_WOKWI_SIM == 1: DHT22 + Potenciómetro VOC + Botón puerta + LED (PIN_ALARM)
//   - USE_WOKWI_SIM == 0: Auto-detección BME280 (0x60) / BMP280 (0x58) + MQ-135 + LDR + Alarma
bool halSensorsInit();

// Realiza una adquisición completa de sensores, actualiza mqBaseline / door_open_sec
// y rellena `out`.
bool halSensorsRead(SensorSample_t& out);

// Devuelve el tipo y nombre del sensor ambiental detectado en hardware físico.
EnvSensorType_t halSensorsGetEnvType();
const char*     halSensorsGetEnvTypeName();

// Lectura del estado lógico de puerta (LDR en hardware físico, botón en Wokwi).
bool halReadDoorOpen();

// Lectura cruda ADC 12 bits de la LDR en modo hardware (retorna 0 en modo Wokwi).
uint16_t halReadLdrRaw();

// Consulta o reinicia la calibración de línea base mqBaseline del MQ-135.
float halSensorsGetMqBaseline();
bool  halSensorsIsMqCalibrated();
void  halSensorsResetMqBaseline();

// Controla la salida física de alarma local (PIN_ALARM = GPIO 6).
void halSetAlarmLed(bool on);

// Devuelve el estado actual de la salida de alarma local.
bool halGetAlarmLed();
