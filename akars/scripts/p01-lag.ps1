[CmdletBinding()]
param(
    [ValidatePattern('^/tmp/akars-p01-[A-Za-z0-9]{6}\z')]
    [string]$Remote
)

$ErrorActionPreference = 'Stop'
if ($PSVersionTable.PSVersion.Major -lt 7) { throw 'Use PowerShell 7 or newer.' }
. (Join-Path $PSScriptRoot 'p01-wired.ps1')
$python = (Get-Command python.exe -CommandType Application | Select-Object -First 1).Source
& $python -B -c 'import tomllib, numpy'
if ($LASTEXITCODE -ne 0) { throw 'Python 3.11 or newer and NumPy are required.' }
$solver = Join-Path $PSScriptRoot 'lag_calibrate.py'
if (!$Remote) { $Remote = & (Join-Path $PSScriptRoot 'p01-stage.ps1') }
$configPath = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../../card-tools/wired/ssh_config')).Path
$settings = @('-nT', '-o', 'ConnectTimeout=6', '-o', 'BatchMode=yes', '-F', $configPath, 'aka00-wired')
$captures = @()
Write-Host '只读取相机和编码器。请固定单个红桶，保持在车前约 1 米，两轮接地且能自由滚动，网线留足余量。'
foreach ($round in 1, 2) {
    $answer = Read-Host "第 $round 轮，不限时。摆好小车并对准红桶后输入 OK，其他输入结束"
    if ($answer -ne 'OK') { Write-Host '已结束手动采集。'; return }
    Invoke-AkarsTransfer ssh.exe ($settings + "cd $Remote && sh p01-field.sh check") | Out-Host
    Write-Host "第 $round 轮，5 秒后开始。两轮接地、等量反向滚动，让车身绕轮轴中点左右各转约 15°。不用精确量角，保持桶完整可见。"
    Start-Sleep -Seconds 5
    Write-Host '开始往返转动，从一侧到另一侧约 1 秒，持续到停止提示。'
    try {
        $report = Invoke-AkarsTransfer ssh.exe ($settings + "cd $Remote && sh p01-field.sh lag") -TimeoutSeconds 60
    } finally {
        Write-Host '停止转动，将车头对准桶。'
    }
    $report | Out-Host
    $paths = [regex]::Matches(($report -join "`n"), '/tmp/akars-field-[A-Za-z0-9]{6}\b')
    if ($paths.Count -ne 1) { throw 'Cannot identify the recording directory.' }
    $folder = & (Join-Path $PSScriptRoot 'p01-export.ps1') -Remote $paths[0].Value
    Write-Host "已保存 $folder"
    $captures += $folder
    & $python -X utf8 -B $solver fit $folder
    if ($LASTEXITCODE -ne 0) { throw "第 $round 轮未通过，具体原因见上方。记录已保留在 $folder" }
    if ($round -eq 1) { Write-Host '首轮通过，需与第二轮一致才能给出建议值。' }
}
$first, $second = $captures
if ((Get-FileHash -LiteralPath "$first/profile.toml").Hash -ne (Get-FileHash -LiteralPath "$second/profile.toml").Hash) {
    throw '两轮配置不同，舍弃合并结果。'
}
& $python -X utf8 -B $solver pair $first $second
if ($LASTEXITCODE -ne 0) { throw '无法得到一致的相机时差，已保留两组记录。' }
Write-Host '手动测量结果仅供诊断，未更改配置。正式写入需通过自动标定和独立复测。'
