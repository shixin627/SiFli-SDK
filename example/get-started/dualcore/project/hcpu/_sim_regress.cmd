@echo off
REM Thin wrapper for _sim_regress.ps1 (bypasses the .ps1 execution policy).
REM   _sim_regress.cmd            build the PC sim, then run the regression check
REM   _sim_regress.cmd -nobuild   check the existing build
REM Exit code 0 = pass, 1 = fail.
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0_sim_regress.ps1" %*
exit /b %ERRORLEVEL%
