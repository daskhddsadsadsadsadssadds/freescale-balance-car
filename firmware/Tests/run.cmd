@echo off
setlocal
cd /d "%~dp0.."
if not exist build\host mkdir build\host
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSROOT=%%i"
if not defined VSROOT exit /b 1
call "%VSROOT%\VC\Auxiliary\Build\vcvars64.bat" >nul
if not "%errorlevel%"=="0" exit /b 1
pushd build\host
cl /nologo /utf-8 /std:c11 /W4 /WX /I..\..\User\Control /I..\..\User\Config ..\..\Tests\test_control.c ^
    ..\..\User\Control\attitude.c ^
    ..\..\User\Control\bench.c ^
    ..\..\User\Control\sweep.c ^
    ..\..\User\Control\ground.c ^
    ..\..\User\Control\deadzone.c ^
    ..\..\User\Control\command.c ^
    ..\..\User\Control\control.c ^
    ..\..\User\Control\loops.c ^
    ..\..\User\Control\pid.c ^
    ..\..\User\Control\wheel_speed.c /Fe:test_control.exe
if not "%errorlevel%"=="0" exit /b 1
test_control.exe
if not "%errorlevel%"=="0" exit /b 1
cl /nologo /utf-8 /std:c11 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /I..\..\User\Control /I..\..\User\Config ..\..\Tests\replay_trim.c loops.obj pid.obj deadzone.obj /Fe:replay_trim.exe
if not "%errorlevel%"=="0" exit /b 1
replay_trim.exe
exit /b %errorlevel%
