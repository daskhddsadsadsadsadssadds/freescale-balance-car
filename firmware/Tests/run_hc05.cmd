@echo off
setlocal
cd /d "%~dp0.."
if not exist build\host mkdir build\host
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSROOT=%%i"
call "%VSROOT%\VC\Auxiliary\Build\vcvars64.bat" >nul
pushd build\host
cl /nologo /utf-8 /std:c11 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /I../../Tests /I../../User/App /I../../User/Board /I../../User/Control /I../../User/Config ../../Tests/test_hc05.c ../../User/Control/control.c ../../User/Control/command.c ../../User/Control/wheel_sync.c ../../User/Control/yaw_hold.c ../../User/Control/loops.c ../../User/Control/pid.c ../../User/Control/wheel_speed.c ../../User/Control/deadzone.c ../../User/App/tune.c ../../User/App/recal.c ../../User/Control/attitude.c ../../User/Control/gains.c /Fe:test_hc05.exe
if errorlevel 1 exit /b 1
test_hc05.exe



