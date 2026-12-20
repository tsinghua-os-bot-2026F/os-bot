@echo off
setlocal
chcp 65001 >nul
pushd "%~dp0..\" || exit /b 1
python.exe -B -X utf8 "%~dp0..\akars\scripts\p0_field.py" %*
set "result=%errorlevel%"
popd
pause
exit /b %result%
