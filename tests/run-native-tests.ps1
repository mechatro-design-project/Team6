$ErrorActionPreference = 'Stop'
if (-not (Get-Command cl.exe -ErrorAction SilentlyContinue)) {
  throw 'Run this script from Visual Studio Developer PowerShell (MSVC cl.exe required).'
}
$repoRoot = Split-Path -Parent $PSScriptRoot
Push-Location -LiteralPath $repoRoot
try {
  New-Item -ItemType Directory -Path .build/test -Force | Out-Null
  foreach ($testName in @('sensor_policy_test', 'sensor_acquisition_test', 'sync_protocol_test', 'main_safety_test')) {
    $compilerArgs = @('/nologo', '/EHsc', '/W4', '/std:c++14', '/utf-8')
    if ($testName -eq 'sensor_acquisition_test') { $compilerArgs += @('/DARDUINO_ARCH_ESP32', '/Itests/fakes') }
    if ($testName -eq 'main_safety_test') {
      $compilerArgs += @('/DARDUINO_ARCH_ESP32', '/Itests/fakes', '/Ilibraries/Team6Sensors/src')
    }
    $compilerArgs += @("tests/$testName.cpp", "/Fe:.build/test/$testName.exe", "/Fo:.build/test/$testName.obj")
    & cl.exe @compilerArgs
    if ($LASTEXITCODE -ne 0) { throw "Build failed: $testName" }
    if ($testName -eq 'main_safety_test') {
      foreach ($scenario in @('gyro', 'timeout', 'blind', 'stop', 'turn', 'forward', 'reverse', 'initialization-failure', 'calibration-failure', 'manual-stop-during-calibration')) {
        & ".build/test/$testName.exe" $scenario
        if ($LASTEXITCODE -ne 0) { throw "Test failed: $testName ($scenario)" }
      }
    } else {
      & ".build/test/$testName.exe"
      if ($LASTEXITCODE -ne 0) { throw "Test failed: $testName" }
    }
  }
} finally { Pop-Location }
