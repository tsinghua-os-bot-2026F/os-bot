@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0..\"
set "shell=%ProgramFiles%\PowerShell\7\pwsh.exe"
if not exist "%shell%" set "shell=pwsh.exe"
"%shell%" -NoLogo -NoProfile -File "%~dp0..\akars\scripts\p01-deploy.ps1"
if errorlevel 1 goto failed
if exist "C:\Python314\python.exe" (
  "C:\Python314\python.exe" -B -X utf8 "%~dp0..\akars\scripts\p01-grip.py" %*
) else (
  py -3 -B -X utf8 "%~dp0..\akars\scripts\p01-grip.py" %*
)
if errorlevel 1 goto failed
exit /b 0
:failed
echo 标定中止，请检查上方提示。已传回电脑的数据会保留。
if "%~1"=="" pause
exit /b 1
