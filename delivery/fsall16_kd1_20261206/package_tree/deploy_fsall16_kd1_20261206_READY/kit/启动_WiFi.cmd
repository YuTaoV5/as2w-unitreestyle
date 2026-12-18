@echo off
rem =====================================================================
rem HS6100 WiFi entry: laptop -> CPRO over TCP 8710 (no USB cable needed).
rem ASCII only on purpose: keep this file ANSI(GBK)+CRLF, do not re-save
rem as UTF-8 or LF-only.
rem
rem   double-click                = read-only DryRun over WiFi (NO motion)
rem   this cmd -go  = motion session, 900 s monitoring
rem   ... -go -monitorseconds 120 = motion session, 120 s monitoring
rem   ... -ip 192.168.10.180      = explicit CPRO WiFi IP (usually not needed)
rem   ... -scanonly               = only find and print the IP (no connect)
rem   ... -listdeploys            = only list deploy names on the CPRO
rem
rem Address discovery (2026-11-28): CPRO wlan0 is pinned to 192.168.10.180
rem (static, survives power cycles); wifi_entry.ps1 still finds it by:
rem cached last IP -> read wlan0 over USB -> scan the local /24 for TCP 8710.
rem No IP typing needed, -ip still overrides.
rem Caveat: a static 192.168.10.x address only works on a 192.168.10.x net.
rem On a different router subnet run set_cpro_static_ip.ps1 -Revert over USB.
rem
rem This file NEVER touches the hdc server: no kill, no start, no tmode.
rem Stop motion ONLY with X on the stock remote or the physical e-stop.
rem Ctrl+C is NOT a motion e-stop.
rem =====================================================================
setlocal enabledelayedexpansion
set "HERE=%~dp0"

if not exist "%HERE%hdc\hdc.exe" (
    echo [WiFi] missing hdc\hdc.exe in this folder - use the delivery copy folder.
    pause & exit /b 1
)
if not exist "%HERE%wifi_entry.ps1" (
    echo [WiFi] missing wifi_entry.ps1 in this folder.
    pause & exit /b 1
)

set "GO="
set "ARGS="
if not "%~1"=="" (
    for %%A in (%*) do (
        if /i "%%~A"=="-go" (
            set "GO=-Go"
        ) else (
            set ARGS=!ARGS! "%%~A"
        )
    )
)

echo [WiFi] CPRO over WiFi port 8710 - read-only DryRun unless -go.
echo        Both the laptop and the CPRO must be on the SAME router.
echo        CPRO wlan0 is pinned to 192.168.10.180 (auto-discovered anyway).
echo        Deploy name is read from line 1 of deploy.txt.
echo.
powershell -NoProfile -ExecutionPolicy Bypass -File "%HERE%wifi_entry.ps1" !GO! !ARGS!
set "RC=%ERRORLEVEL%"
echo.
if not "%RC%"=="0" echo [WiFi] exit code %RC% - read the messages above.
pause
endlocal & exit /b %RC%
