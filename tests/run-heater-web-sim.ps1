param([string]$Compiler = 'g++')

$ErrorActionPreference = 'Stop'
$directory = Join-Path ([System.IO.Path]::GetTempPath()) ("heater-web-sim-" + [guid]::NewGuid())
New-Item -ItemType Directory -Path $directory | Out-Null
try {
  foreach ($header in @('Arduino.h', 'Preferences.h', 'SPI.h', 'WebServer.h', 'WiFi.h', 'mcp2515.h')) {
    New-Item -ItemType File -Path (Join-Path $directory $header) | Out-Null
  }
  $source = Join-Path $PSScriptRoot 'heater_web_sim.cpp'
  $executable = Join-Path $directory 'heater_web_sim.exe'
  & $Compiler -std=c++17 -Wall -Wextra -Wno-unused-parameter -I $directory $source -o $executable
  if ($LASTEXITCODE -ne 0) { throw 'Simulator compilation failed.' }
  & $executable
  if ($LASTEXITCODE -ne 0) { throw 'Simulator failed.' }
} finally {
  Remove-Item -LiteralPath $directory -Recurse -Force
}
