# Sistema Embebido de Monitoreo Ambiental con Edge AI (ESP32-S3 + FreeRTOS SMP)

Firmware modular en C++ (Arduino-ESP32 + FreeRTOS SMP) diseñado para una tarjeta **ESP32-S3 (N16R8: 16 MB Flash, 8 MB OPI PSRAM)** con sensores ambientales **Bosch BME280 / BMP280 (I2C)**, sensor de gases **MQ-135 (ADC1)** y **fotorresistencia LDR (ADC1)** para detección de apertura de puerta.

El sistema realiza adquisición determinista e inferencia **Edge ML** en tiempo real en el **Core 1**, mientras gestiona conectividad **Wi-Fi**, transmisión **HTTP POST JSON** (`POST /api/v1/telemetry`), control bidireccional remoto y respaldo **USB Serial (NDJSON)** en el **Core 0**. Además incluye una capa de abstracción de hardware (**HAL**) que permite alternar entre **hardware físico** y **Wokwi Simulator** mediante la bandera `USE_WOKWI_SIM`.

---

## Aplicaciones

- **Cadena de frío y refrigeración crítica**: detección temprana de excursiones térmicas (temperatura fuera de rango o pendiente `dT/dt` elevada) y puertas dejadas abiertas mediante entrada de luz (LDR).
- **Cámaras de almacenamiento e incubadoras**: vigilancia continua de temperatura, humedad, presión barométrica y calidad de aire / compuestos orgánicos volátiles (VOC).
- **Laboratorios y entornos industriales ligeros**: disparo de alarma local inmediata (autónoma incluso sin Wi-Fi) y registro centralizado en una aplicación de escritorio (`desktop_app/`).

---

## Arquitectura del Firmware (FreeRTOS SMP Dual-Core)

El diseño aprovecha los dos núcleos Xtensa LX7 del ESP32-S3 para aislar la latencia de red del ciclo determinista de sensores e inferencia:

```mermaid
flowchart LR
    subgraph CORE1["Core 1 (CORE_APP) — Tiempo Real y Edge AI"]
        TS["TaskSensors (Prio 3)<br/>vTaskDelayUntil + HAL"]
        QS[("g_sensorQueue<br/>SensorSample_t [4]")]
        TML["TaskEdgeML (Prio 2)<br/>dT/dt + Z-Score + Softmax/TFLite"]
        LED["Alarma Local<br/>GPIO 6 (PIN_ALARM)"]
        TS --> QS --> TML
        TML --> LED
    end

    subgraph SYNC["Primitivos de Sincronización"]
        QT[("g_telemetryQueue<br/>TelemetryPacket_t [6]")]
        MTX["g_controlMutex<br/>DeviceControl_t"]
        EVG["g_sysEvents<br/>EventGroup"]
        SMTX["g_serialMutex<br/>Serial NDJSON"]
    end

    subgraph CORE0["Core 0 (CORE_NET) — Comunicaciones"]
        TN["TaskTelemetry (Prio 1)<br/>Wi-Fi STA + HTTP POST + Serial"]
    end

    subgraph PC["desktop_app/ (PC)"]
        API["POST /api/v1/telemetry<br/>Respuesta JSON Bidireccional"]
        SER["USB Serial 115200<br/>Respaldo NDJSON + Comandos"]
    end

    TML --> QT --> TN
    TN <--> API
    TN <--> SER
    TN -. "actualiza umbrales / override" .-> MTX
    MTX -. "snapshot" .-> TS
    MTX -. "snapshot + LED" .-> TML
    TN -. "EVT_ML_RESET_REQ" .-> EVG
    EVG -.-> TML
    TN --- SMTX
```

### Flujo de ejecución y sincronización
1. **`TaskSensors` (Core 1, Prioridad 3)**: ejecuta lecturas periódicas con `vTaskDelayUntil` usando `sample_interval_ms`. Si `g_sensorQueue` está llena, descarta la muestra más antigua para priorizar siempre datos frescos sin bloquearse.
2. **`TaskEdgeML` (Core 1, Prioridad 2)**: recibe cada `SensorSample_t`, calcula las derivadas temporales suavizadas (`dT/dt`, `dGas/dt`), normaliza el vector de características, ejecuta el clasificador Edge ML y actualiza el pin de alarma local (`PIN_ALARM`) combinando la predicción local con posibles sobrescrituras remotas (`led_override`, `alarm_muted`).
3. **`TaskTelemetry` (Core 0, Prioridad 1)**: mantiene la conexión Wi-Fi sin bloquear la adquisición, escucha comandos JSON entrantes por USB Serial, serializa cada `TelemetryPacket_t` en JSON con `ArduinoJson`, envía el `HTTP POST` a `desktop_app/`, aplica la configuración bidireccional recibida y emite la trama NDJSON por Serial como espejo/respaldo.
4. **`loop()`**: llama a `vTaskDelete(nullptr)` para liberar el stack de la tarea por defecto de Arduino (~8 KB de RAM).

---

## Estructura del Proyecto y Módulos

```text
.
├── .gitignore
├── README.md
└── firmware/
    ├── firmware.ino         # Arranque, primitivos FreeRTOS SMP y tareas Core 0 / Core 1
    ├── config.h             # Bandera USE_WOKWI_SIM, pinout ESP32-S3, Wi-Fi, URL y umbrales
    ├── types.h              # Estructuras POD: SensorSample_t, InferenceResult_t, DeviceControl_t
    ├── hal_sensors.h/.cpp   # Capa HAL: BME280/BMP280 + MQ-135 + LDR (HW) vs DHT22+ADC+BTN (Wokwi)
    ├── edge_ml.h/.cpp       # Derivada dT/dt, normalización Z-score y clasificador Edge AI (TFLite ready)
    ├── net_client.h/.cpp    # Wi-Fi STA, HTTP POST JSON, control bidireccional y respaldo Serial NDJSON
    ├── diagram.json         # Circuito completo para simulación en Wokwi
    ├── wokwi.toml           # Configuración para la extensión Wokwi Simulator en VS Code
    └── build.ps1            # Script PowerShell para instalar librerías, compilar y flashear con arduino-cli
```

| Módulo | Responsabilidad principal |
| :--- | :--- |
| **`firmware.ino`** | Inicializa `Serial`, crea colas/mutexes/`EventGroup`, arranca `HAL`, `EdgeML` y `NetClient`, y fija las 3 tareas a sus núcleos con `xTaskCreatePinnedToCore`. |
| **`config.h`** | Centraliza la configuración de compilación (`USE_WOKWI_SIM`, `USE_TFLITE_MICRO`), asignación de pines seguros para ESP32-S3 N16R8, calibración MQ-135/LDR, Wi-Fi y parámetros FreeRTOS. |
| **`types.h`** | Define tipos POD (`memcpy`-safe, sin `String` dinámico) para intercambio seguro por colas FreeRTOS y clases de alerta (`AlertClass_t`). |
| **`hal_sensors`** | Abstrae los sensores físicos vs. simulados. En hardware realiza escaneo I2C (`0x08..0x77`), lee el registro Chip ID `0xD0` para distinguir **BME280 (`0x60`)** de **BMP280 (`0x58`)**, promedia 10 lecturas del **MQ-135** con línea base de 30 s (`voc_index 50..500`) y evalúa la **LDR** para `door_open`. |
| **`edge_ml`** | Calcula `dT/dt` (°C/min) y `dGas/dt` con filtro EMA, normaliza 5 características por Z-score, perfila la latencia en microsegundos (`esp_timer_get_time`) y ejecuta clasificación softmax de 5 clases (con integración directa lista para **TFLite Micro**). |
| **`net_client`** | Gestiona reconexión Wi-Fi no bloqueante, serialización JSON (`ArduinoJson` v6/v7), envío `HTTPClient` POST con encabezados `X-Device-Id`/`X-Fw-Version` y parseo unificado de comandos de control recibidos por HTTP o USB Serial. |
| **`build.ps1`** | Automatiza `arduino-cli` para instalar el core `esp32:esp32` y librerías (`ArduinoJson`, `DHT sensor library`, `Adafruit Unified Sensor`, `Adafruit BME280 Library`, `Adafruit BMP280 Library`, `Adafruit BusIO`), compilar y subir a la placa. |

---

## Conexiones de Hardware (ESP32-S3 N16R8)

> **Pines reservados evitados en el diseño:** `GPIO 26..32` (SPI Flash), `GPIO 33..37` (OPI PSRAM en N16R8), `GPIO 19..20` (USB nativo), `GPIO 0, 3, 45, 46` (strapping pins), `GPIO 43..44` (UART0) y canales **ADC2** (incompatibles simultáneamente con Wi-Fi). Todos los sensores analógicos usan **ADC1 (`GPIO 1..10`)** con resolución de 12 bits (`0..4095`) y atenuación `ADC_11db`.

### Modo Hardware Físico (`USE_WOKWI_SIM = 0`)

| Periférico | Pin del módulo | GPIO ESP32-S3 | Notas |
| :--- | :--- | :---: | :--- |
| **BME280 / BMP280** (I2C) | `SDA` | `GPIO 8` | Bus I2C a 100 kHz. Auto-detecta `0x76` / `0x77` y Chip ID `0xD0` (`0x60` BME280, `0x58` BMP280 con humedad nominal `55.0%`). |
| **BME280 / BMP280** (I2C) | `SCL` | `GPIO 9` | Alimentar módulo a **3.3 V** y `GND` común. |
| **MQ-135** (Gas / VOC) | `AO` | `GPIO 1` (`ADC1_CH0`) | Promedio de 10 muestras rápidas. Calibra `mqBaseline` durante los primeros `30 s` → `voc_index` `50..500` (base ≈ `100`, alerta > `220`). *Si el módulo se alimenta a 5 V, usar divisor resistivo para no exceder 3.3 V en la entrada ADC.* |
| **Fotorresistencia LDR** | `AO` / Divisor | `GPIO 5` (`ADC1_CH4`) | Detecta apertura de puerta por luz (`ldrVal > LDR_DOOR_OPEN_THRESHOLD`, actualmente `825`; invertir con `LDR_INVERT_LOGIC 1` si aplica). |
| **Alarma local** (LED / Buzzer) | Ánodo / `+` | `GPIO 6` (`PIN_ALARM`) | Salida digital activa en `HIGH` (usar resistencia de 220 Ω en serie con LED). |

### Modo Simulador Wokwi (`USE_WOKWI_SIM = 1`, `firmware/diagram.json`)

| Componente Wokwi | GPIO ESP32-S3 | Rol simulado |
| :--- | :---: | :--- |
| `wokwi-potentiometer` (`pot_voc`) | `GPIO 4` (`ADC1_CH3`) | Simula `voc_index` en rango `50..500` |
| `wokwi-dht22` (`dht1`) | `GPIO 5` | Simula temperatura (°C) y humedad (%) |
| `wokwi-led` + 220 Ω (`led_alarm`) | `GPIO 6` (`PIN_ALARM`) | Indicador visual de alarma local |
| `wokwi-pushbutton` (`btn_door`) | `GPIO 7` (`INPUT_PULLUP`) | Simula puerta abierta al presionarse (`LOW`) |

---

## Motor de Edge AI (`edge_ml`)

1. **Extracción de características**:
   - Derivada térmica `dT/dt` (°C/min) y derivada de gas `dGas/dt` suavizadas con filtro exponencial (`EMA`, α = 0.45).
   - Vector de 5 características normalizadas con estandarización **Z-score** acotada a `[-5.0, 5.0]`:
     `[temperature_c, humidity_pct, voc_index, dt_dt_c_per_min, door_feature]`.
2. **Clasificación multiclase (Softmax)**:
   - `0` — `NORMAL`
   - `1` — `THERMAL_EXCURSION` (temperatura fuera de `[temp_low_c, temp_high_c]` o `|dT/dt| > dt_dt_threshold`)
   - `2` — `VOC_CONTAMINATION` (`voc_index > voc_high_index`, por defecto `220.0`)
   - `3` — `DOOR_OPEN_ANOMALY` (`door_open` sostenida ≥ `door_alarm_sec` o acompañada de deriva térmica)
   - `4` — `CRITICAL_COMBINED` (coincidencia de múltiples anomalías)
3. **Migración a TensorFlow Lite Micro**:
   - `edge_ml.cpp` incluye el esqueleto completo para `tflite::MicroInterpreter` (`INT8` y `FP32`). Basta exportar el modelo entrenado en `firmware/model_data.h` (`g_edge_model_tflite`) y compilar con `-DUSE_TFLITE_MICRO=1`.

---

## Protocolo de Comunicación (`desktop_app/`)

El firmware utiliza el **mismo esquema JSON** tanto sobre **HTTP REST** como sobre **USB Serial (115200 baud, NDJSON)**.

### 1. Telemetría saliente (ESP32-S3 → PC)
- **HTTP**: `POST /api/v1/telemetry` con encabezados `Content-Type: application/json`, `X-Device-Id` y `X-Fw-Version`.
- **USB Serial**: una línea JSON compacta por muestra (`SERIAL_TELEMETRY_ALWAYS = 1`). Los mensajes de diagnóstico inician con `[FW]`, `[I2C]` o `[HAL]`, por lo que `desktop_app/` puede filtrar fácilmente las tramas de telemetría verificando `line.startswith('{')`.

```json
{
  "device_id": "esp32s3-bme280-01",
  "fw_version": "1.1.0",
  "seq": 42,
  "timestamp_ms": 84120,
  "simulated": false,
  "sensors": {
    "temperature_c": 24.35,
    "humidity_pct": 55.0,
    "pressure_hpa": 1012.8,
    "voc_index": 104.5,
    "gas_resistance_kohm": 264.28,
    "voc_adc_raw": 612,
    "ldr_adc_raw": 320,
    "mq_calibrated": true,
    "door_open": false,
    "door_open_sec": 0,
    "valid": true
  },
  "edge_ml": {
    "dt_dt_c_per_min": 0.085,
    "dgas_dt_kohm_per_min": -0.42,
    "anomaly_score": 0.062,
    "confidence": 0.938,
    "class_id": 0,
    "class_name": "NORMAL",
    "alarm": false,
    "inference_us": 38
  },
  "status": {
    "led_active": false,
    "wifi_connected": true,
    "wifi_rssi": -58,
    "free_heap": 247920,
    "config_version": 1
  }
}
```

### 2. Control bidireccional entrante (PC → ESP32-S3)
El dispositivo aplica actualizaciones dinámicas tanto desde el cuerpo JSON de una respuesta HTTP `200 OK` como desde cualquier línea JSON enviada por USB Serial (acepta objeto plano o anidado bajo `"control"`):

```json
{
  "control": {
    "led": "auto",
    "alarm_muted": false,
    "sample_interval_ms": 2000,
    "temp_high_c": 28.0,
    "temp_low_c": 2.0,
    "voc_high_index": 220.0,
    "dt_dt_threshold": 1.5,
    "door_alarm_sec": 20,
    "reset_ml": false
  }
}
```

| Campo | Tipo / Valores | Efecto en el ESP32-S3 |
| :--- | :--- | :--- |
| `led` | `"on"` \| `"off"` \| `"auto"` | Fuerza `PIN_ALARM` manualmente o devuelve el control al motor Edge ML. |
| `led_override` / `led_state` | `bool` | Control explícito equivalente a `led`. |
| `alarm_muted` | `bool` | Silencia el disparo automático de la alarma local. |
| `sample_interval_ms` | `uint32` (`1000..60000`) | Ajusta dinámicamente el periodo de muestreo de `TaskSensors`. |
| `temp_high_c` / `temp_low_c` | `float` (`-40..85`) | Actualiza umbrales térmicos de `edge_ml`. |
| `voc_high_index` | `float` (`50..500`) | Actualiza umbral de alerta VOC del MQ-135. |
| `dt_dt_threshold` | `float` (`0.1..20.0`) | Actualiza umbral de pendiente térmica `|dT/dt|` (°C/min). |
| `door_alarm_sec` | `uint32` (`1..3600`) | Segundos máximos de puerta abierta antes de alerta. |
| `reset_ml` | `bool` | Reinicia el historial de derivadas del motor Edge ML vía `EVT_ML_RESET_REQ`. |

---

## Compilación, Carga y Simulación

### 1. Instalar core y librerías (primera vez)
```powershell
.\firmware\build.ps1 -InstallDeps -Mode hardware
```

### 2. Compilar para hardware físico ESP32-S3 (N16R8)
Comando directo con salida serial por `CDCOnBoot=default`:
```powershell
arduino-cli compile -v --fqbn esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=default --output-dir .\firmware\build .\firmware
```
O mediante el script de compilación:
```powershell
.\firmware\build.ps1 -Mode hardware
```

### 3. Cargar a la placa física ESP32-S3
Sustituye `COM11` por el puerto asignado en tu PC (si usas el puerto USB nativo y no entra en bootloader automáticamente, mantén presionado **BOOT**, pulsa **RST** y suelta **BOOT**):
```powershell
arduino-cli upload -p COM11 --fqbn esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=default --input-dir .\firmware\build
```

### 4. Simular en Wokwi (VS Code)
```powershell
.\firmware\build.ps1 -Mode wokwi
```
Luego abre la carpeta `firmware/` en VS Code y ejecuta `F1` → **`Wokwi: Start Simulator`**. Si quieres enviar HTTP POST a `desktop_app/` corriendo en tu PC, habilita `F1` → **`Wokwi: Enable Private IoT Gateway`**.

---

## Notas de Seguridad para Git

- La carpeta `firmware/build/` y los binarios compilados (`.bin`, `.elf`, `.map`) están excluidos en `.gitignore`.
- **Credenciales Wi-Fi**: antes de hacer `git push` a un repositorio público, evita subir contraseñas reales dentro de `firmware/config.h`. Puedes mantener valores placeholder en `config.h` y pasar tus credenciales en tiempo de compilación con `build.ps1`:
  ```powershell
  .\firmware\build.ps1 -Mode hardware -WifiSsid "TU_SSID" -WifiPass "TU_PASSWORD" -ServerUrl "http://192.168.1.10:8000/api/v1/telemetry"
  ```
