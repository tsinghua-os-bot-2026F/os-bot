@echo off
setlocal
chcp 65001 >nul
set "shell=%ProgramFiles%\PowerShell\7\pwsh.exe"
if not exist "%shell%" set "shell=pwsh.exe"
"%shell%" -NoProfile -NoLogo -File "%~dp0..\akars\scripts\camera-board.ps1" %*
set "result=%errorlevel%"
if not "%result%"=="0" if "%~1"=="" pause
exit /b %result%
