@echo off
setlocal
chcp 65001 >nul
set "shell=%ProgramFiles%\PowerShell\7\pwsh.exe"
if not exist "%shell%" set "shell=pwsh.exe"
"%shell%" -NoLogo -NoProfile -File "%~dp0..\akars\scripts\p01-deploy.ps1" %*
set "result=%errorlevel%"
if "%~1"=="" pause
exit /b %result%
