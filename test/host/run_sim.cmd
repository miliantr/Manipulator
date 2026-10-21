@echo off
rem Builds the unmodified firmware sources against host stubs + plant model and
rem runs the simulation. Works from any directory, no PowerShell/bash needed.
rem Usage: run_sim.cmd [-v]
setlocal EnableDelayedExpansion
set "HERE=%~dp0"
set "FW=%HERE%..\..\RobotArm5Axis"
set "PATH=C:\msys64\clang64\bin;%PATH%"
set "OUT=%TEMP%\robot5_sim"
if not exist "%OUT%" mkdir "%OUT%"

set "SRCS="
for %%f in ("%FW%\*.cpp") do set SRCS=!SRCS! "%%~ff"

echo Compiling...
g++ -std=gnu++14 -O2 -Wall -Wextra -Wno-unused-parameter -I"%HERE%stubs" -I"%FW%" %SRCS% "%HERE%sim_core.cpp" "%HERE%sim_plant.cpp" "%HERE%sim_main.cpp" -o "%OUT%\sim.exe"
if errorlevel 1 (
  echo Compilation failed.
  exit /b 1
)
"%OUT%\sim.exe" %*
exit /b %errorlevel%
