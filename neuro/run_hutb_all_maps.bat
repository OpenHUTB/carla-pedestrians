@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"

set "PY=C:\Users\82540\AppData\Local\Programs\Python\Python312\python.exe"
if not exist "%PY%" set "PY=python"

"%PY%" -u "%~dp0run_hutb_all_maps.py" %*
set "RC=%ERRORLEVEL%"

rem 双击运行时保留窗口查看结果；命令行带参数调用时不暂停
if "%~1"=="" pause
exit /b %RC%