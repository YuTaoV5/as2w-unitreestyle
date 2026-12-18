@echo off
rem ================================================================
rem quiet_acq_r one-click entry (independent deploy, does NOT touch
rem fsall16_kd1 or /root/as2w_deploy).
rem
rem   double-click        = PREFLIGHT only: offline audit + read-only
rem                         DDS/state checks. No ReleaseMode, no LowCmd.
rem   this file -go       = MOTION session: ReleaseMode -> publisher ->
rem                         stock remote A / B / sticks / Y / X.
rem
rem MOTION IS NOT SAFE BY DEFAULT: weight is DRY_RUN_ONLY, never run on
rem a real robot. Keep the physical e-stop in hand; X on the stock
rem remote is the only motion stop (Ctrl+C is not).
rem ================================================================
setlocal
set "HERE=%~dp0"
if /i "%~1"=="-go" (
    echo [quiet_acq_r] MOTION session requested - keep the physical e-stop in hand.
    powershell -NoProfile -ExecutionPolicy Bypass -File "%HERE%launch_quiet_acq_r.ps1" -Go -ConfirmMotion %2 %3 %4 %5
) else (
    echo [quiet_acq_r] PREFLIGHT only - no motion, no LowCmd.
    powershell -NoProfile -ExecutionPolicy Bypass -File "%HERE%launch_quiet_acq_r.ps1" %*
)
set "RC=%ERRORLEVEL%"
echo.
echo [quiet_acq_r] exit code %RC%
pause
endlocal & exit /b %RC%
