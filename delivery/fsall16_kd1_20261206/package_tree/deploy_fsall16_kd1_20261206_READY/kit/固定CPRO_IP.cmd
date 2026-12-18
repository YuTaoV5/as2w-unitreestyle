@echo off
rem =====================================================================
rem Pin the CPRO WiFi address (HarmonyOS wifi config: static IP).
rem ASCII only on purpose: keep this file ANSI(GBK)+CRLF, do not re-save
rem as UTF-8 or LF-only.
rem
rem   double-click                  = show current IP / static config (read-only)
rem   ... -apply                   = pin 192.168.10.180 (asks YES, then reboot)
rem   ... -apply -Ip 192.168.10.200 = pin another address
rem   ... -revert                   = restore the last backup, then reboot
rem   ... -verify                   = after reboot: check wlan0 + TCP 8710
rem
rem Danger: a static 192.168.10.x address only works on a 192.168.10.x network.
rem On a different router subnet use -revert, or rely on wifi_entry.ps1 which
rem finds the CPRO automatically (cache / USB / LAN scan of TCP 8710).
rem This file NEVER touches the hdc server: no kill, no start, no tmode.
rem =====================================================================
setlocal enabledelayedexpansion
set "HERE=%~dp0"

if not exist "%HERE%hdc\hdc.exe" (
    echo [static-ip] missing hdc\hdc.exe in this folder.
    pause & exit /b 1
)
if not exist "%HERE%set_cpro_static_ip.ps1" (
    echo [static-ip] missing set_cpro_static_ip.ps1 in this folder.
    pause & exit /b 1
)

set "ARGS=%*"
if "%ARGS%"=="" set "ARGS=-Status"

powershell -NoProfile -ExecutionPolicy Bypass -File "%HERE%set_cpro_static_ip.ps1" %ARGS%
set "RC=%ERRORLEVEL%"
echo.
if not "%RC%"=="0" echo [static-ip] exit code %RC% - read the messages above.
pause
endlocal & exit /b %RC%
