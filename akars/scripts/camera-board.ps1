[CmdletBinding()]
param([switch]$CheckOnly, [switch]$CheckCamera)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/..").Path
$venv = Join-Path $env:LOCALAPPDATA 'AKA00\camera-py311'
$python = Join-Path $venv 'Scripts\python.exe'
if (!(Test-Path -LiteralPath $python)) {
    $launcher = Join-Path $env:USERPROFILE 'miniconda3\python.exe'
    if (!(Test-Path -LiteralPath $launcher)) { $launcher = 'python.exe' }
    & $launcher -m venv $venv
    if ($LASTEXITCODE -ne 0) { throw '需要带 tkinter 的 Python 3.11 或更高版本。' }
}
& $python -I -B -c 'import tkinter, tomllib, numpy, cv2; assert hasattr(cv2, "findChessboardCornersSB")'
if ($LASTEXITCODE -ne 0) {
    Write-Host '首次运行需要联网安装图像处理库，已安装后可离线使用。'
    & $python -m pip install --only-binary=:all: --disable-pip-version-check 'numpy==2.2.6' 'opencv-python-headless==4.14.0.94'
    if ($LASTEXITCODE -ne 0) { throw '图像处理库安装失败。' }
}
$board = Join-Path $root 'target/camera-board/board_view'
if (!(Test-Path -LiteralPath $board) -or !(Test-Path -LiteralPath "$board.sha256") -or
    (Get-Item -LiteralPath "$root/examples/board_view.rs").LastWriteTimeUtc -gt (Get-Item -LiteralPath $board).LastWriteTimeUtc) {
    Write-Host '正在构建只读取摄像头的采集程序。'
    & wsl.exe -d Ubuntu --cd $root --exec bash -lc 'bash scripts/build-camera-board.sh'
    if ($LASTEXITCODE -ne 0) { throw '相机采集程序构建失败。' }
}
if ((Get-Content -LiteralPath "$board.sha256" -Raw).Trim() -cne "$((Get-FileHash -LiteralPath $board).Hash.ToLowerInvariant())  board_view") {
    throw '相机程序校验失败。'
}
if ($CheckOnly) {
    & $python -B -X utf8 "$root/tests/test_camera_board.py"
} elseif ($CheckCamera) {
    & $python -B -X utf8 "$PSScriptRoot/camera_board.py" --check
} else {
    & $python -B -X utf8 "$PSScriptRoot/camera_board.py"
}
exit $LASTEXITCODE
