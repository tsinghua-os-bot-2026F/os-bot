[CmdletBinding()]
param(
    [ValidatePattern('^/tmp/akars-p01-[A-Za-z0-9]{6}\z')]
    [string]$Remote,
    [switch]$Drive,
    [switch]$Apply,
    [string]$OutputRoot = (Join-Path $PSScriptRoot '../calibration/field-data')
)
$ErrorActionPreference = 'Stop'
if ($PSVersionTable.PSVersion.Major -lt 7) { throw 'Use PowerShell 7 or newer.' }
if ($Apply -and !$Drive) { throw '仅静止检查不会修改配置。' }
. (Join-Path $PSScriptRoot 'p01-lag-flow.ps1')
$python = (Get-Command python.exe -CommandType Application | Select-Object -First 1).Source
& $python -X utf8 -B -c 'import numpy, tomllib'
if ($LASTEXITCODE -ne 0) { throw '需要 Python 3.11 或更新版本并安装 NumPy。' }
$solver = Join-Path $PSScriptRoot 'lag_calibrate.py'
$sshConfig = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../../card-tools/wired/ssh_config')).Path
$package = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../target/round6/p0-p1')).Path
$manifest = (Get-FileHash -LiteralPath "$package/SHA256SUMS").Hash.ToLowerInvariant()
foreach ($file in 'profiles/06-p0.toml', 'profiles/07-p1.toml', 'profiles/08-p2.toml', 'scripts/p01-field.sh') {
    $local = Get-FileHash -LiteralPath (Join-Path "$PSScriptRoot/.." $file)
    $built = Get-FileHash -LiteralPath (Join-Path $package (Split-Path -Leaf $file))
    if ($local.Hash -ne $built.Hash) { throw '构建包已过期，请先运行 scripts/race-p0-p1.sh。' }
}

function Invoke-LagCapture {
    param([ValidateSet('lag-link','observe-p0','observe-p1','lag-left','lag-right','lag-verify')] [string]$Mode)
    $motion = $Mode -in 'lag-left','lag-right','lag-verify'
    if ($motion -and !$Drive) { throw '未指定 -Drive，拒绝驱动底盘。' }
    $arg = if ($motion) { ' --drive' } else { '' }
    $prefix = if ($motion) { 'AKARS_LAG_MANUAL_RESET=1 ' } else { '' }
    $command = "cd $Remote && echo '$manifest  SHA256SUMS' | sha256sum -c - && $($prefix)sh p01-field.sh $Mode$arg"
    $info = [Diagnostics.ProcessStartInfo]::new()
    $info.FileName = (Get-Command ssh.exe -CommandType Application | Select-Object -First 1).Source
    $info.UseShellExecute = $false
    $info.CreateNoWindow = $true
    $info.RedirectStandardInput = $true
    $info.RedirectStandardOutput = $true
    $info.StandardOutputEncoding = [Text.Encoding]::UTF8
    foreach ($item in ('-T','-o','ConnectTimeout=6','-o','BatchMode=yes','-F',$sshConfig,'aka00-wired',$command)) {
        $info.ArgumentList.Add($item)
    }
    $client = [Diagnostics.Process]::new()
    $client.StartInfo = $info
    $clock = [Diagnostics.Stopwatch]::StartNew()
    $started = $false
    try {
        $started = $client.Start()
        if (!$started) { throw '无法启动有线连接。' }
        $read = $client.StandardOutput.ReadToEndAsync()
        $inputPipe = $client.StandardInput.BaseStream
        while (!$client.HasExited) {
            if ($clock.Elapsed.TotalSeconds -gt 48) { throw '车端任务超时，检查车辆是否停稳。' }
            try {
                $inputPipe.WriteByte(43)
                $inputPipe.Flush()
            } catch [IO.IOException] {
                if (!$client.WaitForExit(1500)) { throw }
                break
            }
            if ($client.WaitForExit(70)) { break }
        }
        if (!$read.Wait(3000)) { throw '未收到完整报告。' }
        $text = $read.Result
        $status = $client.ExitCode
        Write-Host $text.TrimEnd()
    } finally {
        if ($started -and !$client.HasExited) {
            try { $client.StandardInput.Close() } catch { Write-Warning '连接已断开。' }
            if (!$client.WaitForExit(2000)) { $client.Kill($true) }
        }
        $client.Dispose()
    }
    if ($Mode -eq 'lag-link') {
        if ($status -ne 0 -or !$text.Contains('[lag] supervisor ready')) { throw '有线心跳或设备独占检查失败。' }
        return
    }
    $dirs = [regex]::Matches($text,'/tmp/akars-field-[A-Za-z0-9]{6}\b')
    if ($dirs.Count -ne 1) { throw "未确认日志目录，SSH 退出码 $status。请检查车辆。" }
    $path = $dirs[0].Value
    Write-Host "正在取回 $path"
    $folder = & (Join-Path $PSScriptRoot 'p01-export.ps1') -Remote $path -OutputRoot $batch -AllowPartial:($status -ne 0)
    Write-Host "已保存 $folder"
    if ($status -ne 0) { throw "采样失败，已停止后续轮次，请核对 $folder/run.log 和实际停车状态。" }
    if ($motion) {
        $record = Get-Content -LiteralPath (Join-Path $folder 'run.log')
        $direction = $Mode.Substring(4)
        if ($record -notcontains "[lag] complete sweep=$direction segments=11" -or
            $record -notcontains '[lag] stationary, BRAKE and STOP sent' -or
            $record -notcontains '[field] exit_code=0' -or $record -match '^\[lag\] (motor )?abort') {
            throw '车端未确认本轮方向、完成及停稳。请检查现场，后续动作已取消。'
        }
    }
    return $folder
}

function Invoke-LagSolver {
    param([string]$Step, [string[]]$Paths)
    $options = if ($Step -eq 'apply') { @('--output', "$batch/before") } else { @() }
    & $python -X utf8 -B $solver $Step @Paths @options | Out-Host
    return ($LASTEXITCODE -eq 0)
}

if (!$Remote) { $Remote = & (Join-Path $PSScriptRoot 'p01-stage.ps1') }
if ($Remote -cnotmatch '^/tmp/akars-p01-[A-Za-z0-9]{6}\z') { throw '无效的临时部署目录。' }
$batch = (New-Item -ItemType Directory -Path (Join-Path $OutputRoot ("lag-" + (Get-Date -Format 'yyyyMMdd-HHmmss-fff')))).FullName
Write-Host "本次采集目录 $batch"
Copy-Item -LiteralPath "$package/SHA256SUMS" -Destination $batch
if (!$Drive) {
    Invoke-LagCapture lag-link
    $stationary = Invoke-LagCapture observe-p0
    if (!(Invoke-LagSolver static @($stationary))) { throw '静止检查失败，底盘未启动。' }
    Write-Host '静止检查通过，未驱动底盘或机械臂。'
    return
}
if (!(Invoke-LagSequence -UpdateProfiles:$Apply)) {
    Write-Host "已取消后续动作。保留本轮日志和现有配置，目录为 $batch"
    return
}
if ($Apply) {
    Write-Host "已验证并更新本地 P0、P1、P2。原配置与复核结果在 $batch/before。请重新构建并部署。"
} else {
    Write-Host "三轮验证通过。配置保持不变，记录在 $batch。"
}
