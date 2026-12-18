@echo off
setlocal
chcp 65001 >nul
set "shell=%ProgramFiles%\PowerShell\7\pwsh.exe"
if not exist "%shell%" set "shell=pwsh.exe"
"%shell%" -NoLogo -NoProfile -File "%~dp0upload-profile.ps1" %*
set "result=%errorlevel%"
if "%~2"=="" pause
exit /b %result%
