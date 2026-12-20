@echo off
setlocal
wsl.exe -d Ubuntu --cd "%~dp0.." --exec bash race/build.sh p3
set "rc=%errorlevel%"
if not "%rc%"=="0" echo Build or tests FAILED. Do not flash.
pause
exit /b %rc%
