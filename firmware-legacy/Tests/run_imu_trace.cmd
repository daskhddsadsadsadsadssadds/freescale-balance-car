@echo off
setlocal
cd /d "%~dp0.."
if not exist build\host mkdir build\host
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSROOT=%%i"
if not defined VSROOT exit /b 1
call "%VSROOT%\VC\Auxiliary\Build\vcvars64.bat" >nul
if not "%errorlevel%"=="0" exit /b 1
pushd build\host
cl /nologo /utf-8 /std:c11 /W4 /WX /I..\..\User\Control ..\..\Tests\test_imu_trace.c /Fe:test_imu_trace.exe
if errorlevel 1 exit /b 1
test_imu_trace.exe
exit /b %errorlevel%
