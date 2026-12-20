@echo off
setlocal
chcp 65001 >nul
pushd "%~dp0..\" || exit /b 1
python.exe -B -X utf8 "%~dp0..\akars\scripts\p0_speed.py" %*
set "result=%errorlevel%"
popd
if "%~1"=="" pause
exit /b %result%
