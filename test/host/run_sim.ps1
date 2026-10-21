# Builds the unmodified firmware sources against host stubs + plant model and
# runs the simulation scenario. Works from any current directory.
# Usage:  powershell -ExecutionPolicy Bypass -File "<project>\test\host\run_sim.ps1" [-v]
param([switch]$v)

$ErrorActionPreference = 'Stop'
$here = $PSScriptRoot
$fw   = Join-Path $here '..\..\RobotArm5Axis' | Resolve-Path
$out  = Join-Path $env:TEMP 'robot5_sim'
New-Item -ItemType Directory -Force $out | Out-Null
$exe  = Join-Path $out 'sim.exe'

$cxx = (Get-Command g++ -ErrorAction SilentlyContinue).Source
if (-not $cxx) { $cxx = 'C:\msys64\clang64\bin\g++.exe' }
if (-not (Test-Path $cxx)) { throw "g++ not found (install MSYS2 clang64 or add g++ to PATH)" }

$sources = @(Get-ChildItem (Join-Path $fw '*.cpp') | ForEach-Object { $_.FullName }) +
           (Join-Path $here 'sim_core.cpp'), (Join-Path $here 'sim_plant.cpp'), (Join-Path $here 'sim_main.cpp')

Write-Host "Compiling with $cxx ..."
& $cxx -std=gnu++14 -O2 -Wall -Wextra -Wno-unused-parameter `
    "-I$(Join-Path $here 'stubs')" "-I$fw" @sources -o $exe
if ($LASTEXITCODE -ne 0) { throw "compilation failed" }

if ($v) { & $exe -v } else { & $exe }
exit $LASTEXITCODE
