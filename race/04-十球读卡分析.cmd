@echo off
setlocal
pwsh.exe -NoLogo -NoProfile -File "%~dp0FinalsRead.ps1" %*
set "rc=%errorlevel%"
if "%~1"=="" pause
exit /b %rc%
