@echo off
rem Builds every hardware test sketch (hardware_tests\T0x_*) unchanged
rem against the host stubs + plant model and runs its scripted scenario.
rem Usage: run_sketch_tests.cmd [-v]
setlocal EnableDelayedExpansion
set "HERE=%~dp0"
set "SK=%HERE%..\..\hardware_tests"
set "PATH=C:\msys64\clang64\bin;%PATH%"
set "OUT=%TEMP%\robot5_sketch_sim"
if not exist "%OUT%" mkdir "%OUT%"
set FAILED=0

for /d %%d in ("%SK%\T0*") do (
  set "N=%%~nxd"
  set "ID=!N:~0,3!"
  g++ -std=gnu++14 -O2 -w -D SKETCH_!ID! -I"%HERE%stubs" -I"%HERE%." ^
      -x c++ -include Arduino.h "%%d\!N!.ino" -x none ^
      "%HERE%sim_sketches.cpp" "%HERE%sim_core.cpp" "%HERE%sim_plant.cpp" -o "%OUT%\!N!.exe"
  if errorlevel 1 (
    echo !N!: COMPILATION FAILED
    set FAILED=1
  ) else (
    "%OUT%\!N!.exe" %*
    if errorlevel 1 set FAILED=1
  )
)
if !FAILED!==1 (echo SOME SKETCH TESTS FAILED) else (echo ALL SKETCH TESTS PASSED)
exit /b !FAILED!
