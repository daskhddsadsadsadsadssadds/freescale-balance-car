@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSROOT=%%i"
call "%VSROOT%\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
set "U=..\01-STM32完整工程\BalanceLab-RemoteMedian\User"
set "C=%U%\Control"
cl /nologo /utf-8 /std:c11 /W4 /WX /I"%U%\Config" /I"%C%" trace.c %C%\control.c %C%\loops.c %C%\pid.c %C%\command.c %C%\wheel_speed.c %C%\deadzone.c %C%\gains.c %C%\wheel_sync.c %C%\yaw_hold.c /Fe:trace.exe
if errorlevel 1 exit /b 1
trace.exe > trace.csv
exit /b %errorlevel%