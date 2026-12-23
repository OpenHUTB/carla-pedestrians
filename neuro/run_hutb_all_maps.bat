@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"

rem Prefer Python 3.12 via py launcher, fallback to python on PATH (no absolute paths).
where py >nul 2>nul
if not errorlevel 1 (
  py -3.12 -u "%~dp0run_hutb_all_maps.py" %*
) else (
  python -u "%~dp0run_hutb_all_maps.py" %*
)
set "RC=%ERRORLEVEL%"

rem Keep window open when double-clicked (no args); do not pause when called with args.
if "%~1"=="" pause
exit /b %RC%