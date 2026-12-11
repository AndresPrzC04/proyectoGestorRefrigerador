<#
.SYNOPSIS
    Compila el firmware modular ESP32-S3 (N16R8) con arduino-cli para Wokwi o hardware físico.

.EXAMPLE
    .\build.ps1 -InstallDeps -Mode wokwi
    Instala el core esp32:esp32, las librerías necesarias y compila firmware/build/*.bin para Wokwi.

.EXAMPLE
    .\build.ps1 -Mode hardware -Upload -Port COM5 -ServerUrl "http://192.168.1.50:8000/api/v1/telemetry"
    Compila para ESP32-S3 N16R8 con Bosch BME280 (I2C) + MQ-135 + LDR y flashea la placa en COM5.
#>

[CmdletBinding()]
param(
    [ValidateSet("wokwi", "hardware")]
    [string]$Mode = "wokwi",

    [switch]$InstallDeps,

    [switch]$Upload,

    [string]$Port = "COM3",

    [string]$ServerUrl = "",

    [string]$WifiSsid = "",

    [string]$WifiPass = ""
)

$ErrorActionPreference = "Stop"

$FirmwareDir = $PSScriptRoot
$BuildDir    = Join-Path $FirmwareDir "build"

# ----------------------------------------------------------------------------
# 1. Localizar arduino-cli
# ----------------------------------------------------------------------------
function Resolve-ArduinoCli {
    $cmd = Get-Command "arduino-cli" -ErrorAction SilentlyContinue
    if ($cmd) {
        return $cmd.Source
    }

    $candidates = @(
        (Join-Path $env:USERPROFILE "Arduino CLI\arduino-cli.exe"),
        (Join-Path $env:LOCALAPPDATA "Programs\Arduino CLI\arduino-cli.exe"),
        "C:\Program Files\Arduino CLI\arduino-cli.exe"
    )
    foreach ($candidate in $candidates) {
        if (Test-Path $candidate) {
            return $candidate
        }
    }

    throw "No se encontró 'arduino-cli'. Instálalo con 'winget install ArduinoSA.CLI' o agrégalo al PATH."
}

$ArduinoCli = Resolve-ArduinoCli
Write-Host "[BUILD] Usando arduino-cli: $ArduinoCli" -ForegroundColor Cyan

# ----------------------------------------------------------------------------
# 2. Instalación opcional de core ESP32 y librerías requeridas
# ----------------------------------------------------------------------------
if ($InstallDeps) {
    Write-Host "[BUILD] Configurando URL del gestor de placas Espressif..." -ForegroundColor Cyan
    $Esp32Url = "https://espressif.github.io/arduino-esp32/package_esp32_index.json"

    & $ArduinoCli config dump 2>$null | Out-Null
    if ($LASTEXITCODE -ne 0) {
        & $ArduinoCli config init | Out-Null
    }
    & $ArduinoCli config add board_manager.additional_urls $Esp32Url
    if ($LASTEXITCODE -ne 0) { throw "Error configurando board_manager.additional_urls" }

    Write-Host "[BUILD] Actualizando índice e instalando core esp32:esp32..." -ForegroundColor Cyan
    & $ArduinoCli core update-index
    if ($LASTEXITCODE -ne 0) { throw "Error en core update-index" }

    & $ArduinoCli core install esp32:esp32
    if ($LASTEXITCODE -ne 0) { throw "Error instalando core esp32:esp32" }

    $Libraries = @(
        "ArduinoJson",
        "DHT sensor library",
        "Adafruit Unified Sensor",
        "Adafruit BME280 Library",
        "Adafruit BMP280 Library",
        "Adafruit BusIO"
    )

    Write-Host "[BUILD] Instalando librerías requeridas..." -ForegroundColor Cyan
    & $ArduinoCli lib update-index
    foreach ($lib in $Libraries) {
        Write-Host "  -> Instalando '$lib'..."
        & $ArduinoCli lib install $lib
        if ($LASTEXITCODE -ne 0) { throw "Error instalando librería '$lib'" }
    }
}

# ----------------------------------------------------------------------------
# 3. Selección de FQBN y banderas de compilación según modo
# ----------------------------------------------------------------------------
$ExtraFlags = @()

if ($Mode -eq "wokwi") {
    # FQBN estándar compatible con board-esp32-s3-devkitc-1 en Wokwi Simulator
    $Fqbn = "esp32:esp32:esp32s3"
    $ExtraFlags += "-DUSE_WOKWI_SIM=1"
} else {
    # FQBN definitivo para hardware físico ESP32-S3 N16R8 (8MB OPI PSRAM + 16MB Flash + Serial UART/default)
    $Fqbn = "esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=default"
    $ExtraFlags += "-DUSE_WOKWI_SIM=0"
}

if (-not [string]::IsNullOrWhiteSpace($ServerUrl)) {
    $ExtraFlags += "-DSERVER_TELEMETRY_URL=\`"$ServerUrl\`""
}
if (-not [string]::IsNullOrWhiteSpace($WifiSsid)) {
    $ExtraFlags += "-DWIFI_SSID=\`"$WifiSsid\`""
}
if (-not [string]::IsNullOrWhiteSpace($WifiPass)) {
    $ExtraFlags += "-DWIFI_PASS=\`"$WifiPass\`""
}

if (-not (Test-Path $BuildDir)) {
    New-Item -ItemType Directory -Path $BuildDir | Out-Null
}

$FlagsJoined = $ExtraFlags -join " "

Write-Host "[BUILD] Modo       : $Mode" -ForegroundColor Green
Write-Host "[BUILD] FQBN       : $Fqbn" -ForegroundColor Green
Write-Host "[BUILD] ExtraFlags : $FlagsJoined" -ForegroundColor Green
Write-Host "[BUILD] Output Dir : $BuildDir" -ForegroundColor Green

# ----------------------------------------------------------------------------
# 4. Compilación a build/*.bin y build/*.elf
# ----------------------------------------------------------------------------
$CompileArgs = @(
    "compile",
    "--fqbn", $Fqbn,
    "--output-dir", $BuildDir,
    "--warnings", "default",
    "--build-property", "compiler.cpp.extra_flags=$FlagsJoined",
    $FirmwareDir
)

& $ArduinoCli @CompileArgs
if ($LASTEXITCODE -ne 0) {
    throw "La compilación falló (exit code $LASTEXITCODE). Si faltan dependencias, ejecuta: .\build.ps1 -InstallDeps -Mode $Mode"
}

# Verificar artefactos generados
Write-Host "`n[BUILD] Artefactos generados en ${BuildDir}:" -ForegroundColor Cyan
Get-ChildItem -Path $BuildDir -Filter "firmware.ino.*" | ForEach-Object {
    $kb = [math]::Round($_.Length / 1KB, 1)
    Write-Host ("  - {0,-34} {1,8} KB" -f $_.Name, $kb)
}

$MergedBin = Join-Path $BuildDir "firmware.ino.merged.bin"
$AppBin    = Join-Path $BuildDir "firmware.ino.bin"
if (($Mode -eq "wokwi") -and (-not (Test-Path $MergedBin)) -and (Test-Path $AppBin)) {
    Write-Warning "No se generó firmware.ino.merged.bin; asegúrate de actualizar wokwi.toml si usas un core antiguo."
}

# ----------------------------------------------------------------------------
# 5. Flasheo opcional a placa física ESP32-S3
# ----------------------------------------------------------------------------
if ($Upload) {
    Write-Host "`n[BUILD] Flasheando ESP32-S3 en puerto $Port..." -ForegroundColor Yellow
    & $ArduinoCli upload -p $Port --fqbn $Fqbn --input-dir $BuildDir
    if ($LASTEXITCODE -ne 0) {
        throw "Error subiendo firmware al puerto $Port"
    }
    Write-Host "[BUILD] Firmware cargado correctamente en $Port." -ForegroundColor Green
}

Write-Host "`n[BUILD] Listo." -ForegroundColor Green
