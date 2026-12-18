@echo off
rem ================================================================
rem HS6100  USB entry  -  AS2-W bank_6100 high-speed rolling (+ delivered
rem HS control layer, "half-lock legs").  policy id as2w-bank6100-hsctl-d-20261130
rem
rem THIS FOLDER HAS EXACTLY TWO LAUNCH ENTRIES (2026-11-30 operator rule):
rem   ??_USB.cmd    <-- this file: CPRO over the USB cable
rem   ??_WiFi.cmd   <-- CPRO over WiFi port 8710
rem Everything else here is a helper (run_outdoor_session.ps1 / wifi_entry.ps1 /
rem ????.ps1 / ????.ps1 / ??CPRO_IP.cmd = network tool, not a launcher).
rem
rem   double-click       = read-only DryRun preflight (NO motion, ~20-40 s)
rem   double-click -go   = motion session, 180 s monitoring
rem   optional narrowing (first sessions!):  -go -HsVxLimit 0.30 -HsWzLimit 0
rem
rem Deploy name = line 1 of deploy.txt (currently hs6100). Switching the backend
rem policy = edit that one line; this file never changes.
rem
rem KEY CHAIN (single policy, standalone test - NOT an FSM chain):
rem   A = factorystand rise (measured ai_stand_up tape, legs 200/4 HELD)
rem   B = gate-checked same-frame takeover; the delivered layer starts in HOLD
rem       (leg targets ramp from the measured pose to the stance in 0.2 s, wheel
rem       speed target is exactly 0) so the robot does NOT move until a stick moves.
rem       LY = vx (both signs), RX = wz; vy is contract-locked at 0.
rem   Y = FixSquat (prone)      A in walk = brake -> FixedStand      X = Passive
rem   90 s policy-walk cap -> auto brake -> fixed stand (backstop only)
rem
rem RISK: real-robot count = 0. The delivery is MuJoCo-only; turning is NOT
rem claimed; vx validated up to 1.98 m/s only; vx estimate is wheel odometry.
rem Keep >=5 m clear straight run-out, >=1 m to each side, hold Y + the physical
rem e-stop for the whole run. Stop motion ONLY with X / physical e-stop.
rem
rem 2026-11-26 FIELD RULE: this file does NOT touch the hdc server. If the laptop
rem cannot see the CPRO, run by hand:
rem     .\hdc\hdc.exe kill -r   .\hdc\hdc.exe start -r   .\hdc\hdc.exe list targets -v
rem then run this entry again.
rem Keep this file ANSI(GBK) + CRLF; do not re-save as UTF-8 or LF-only.
rem ================================================================
setlocal
if /i "%~1"=="-go" (
    echo [HS6100/USB] motion session (deploy = deploy.txt line 1), 180 s monitoring.
    echo [HS6100/USB] A = rise ^| B = takeover+layer HOLD ^| LY=vx RX=wz ^| Y = squat ^| X = emergency.
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0run_outdoor_session.ps1" -ConfirmMotion -MonitorSeconds 180 -DeployName auto %2 %3 %4 %5 %6 %7 %8 %9
) else (
    echo [HS6100/USB] read-only DryRun preflight (deploy = deploy.txt line 1), about 20-40 s, NO motion...
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0run_outdoor_session.ps1" -DryRun -MonitorSeconds 20 -DeployName auto %2 %3 %4 %5 %6 %7 %8 %9
    echo.
    echo [HS6100/USB] when the output shows FIELD_RC=0 and no FATAL, start motion with:
    echo     %~nx0 -go
    echo [HS6100/USB] first sessions should narrow the envelope:
    echo     %~nx0 -go -HsVxLimit 0.30 -HsWzLimit 0
)
pause
endlocal

rem NOTE: keep this file ANSI(GBK) + CRLF; LF-only line endings break cmd.exe parsing (2026-11-24).