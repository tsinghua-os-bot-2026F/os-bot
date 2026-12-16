@echo off
setlocal
if /i "%~1"=="-CheckOnly" goto check
if not "%~1"=="" exit /b 2
pwsh.exe -NoLogo -NoProfile -File "%~dp0Card.ps1" write
set "rc=%errorlevel%"
pause
exit /b %rc%
:check
pwsh.exe -NoLogo -NoProfile -File "%~dp0Card.ps1" write -CheckOnly
exit /b %errorlevel%
