#requires -Version 7.2
[CmdletBinding(DefaultParameterSetName='Read')]
param(
    [Parameter(ParameterSetName='Check')][switch]$CheckOnly,
    [Parameter(ParameterSetName='Check')][ValidateSet(1,10)][int]$CheckGoal = 10,
    [Parameter(ParameterSetName='Offline',Mandatory)][string]$Image,
    [Parameter(ParameterSetName='Device',Mandatory)][ValidatePattern('^\d{8}-\d{6}-\d{3}$')][string]$Stamp,
    [Parameter(ParameterSetName='Device',Mandatory)][ValidatePattern('^[A-F0-9]{64}$')][string]$Key
)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
. "$root\card-tools\Card.ps1"
if ($PSCmdlet.ParameterSetName -eq 'Device') {
    $dir = "$PSScriptRoot\readback\$Stamp"
    if ((Get-Item -LiteralPath $dir).Attributes -band [IO.FileAttributes]::ReparsePoint) { throw 'Invalid output directory' }
    $log = [IO.StreamWriter]::new([IO.File]::Open("$dir\device.log",'CreateNew','Write','Read'))
    try {
        Add-Type -Path "$root\card-tools\CardIO.cs"
        $card = Get-RobotCard
        if ($card.Key -ne $Key) { throw '读卡设备已改变' }
        $disk = [CardIO]::OpenDisk($card.Number,$card.Size,$false)
        try {
            $bytes = [byte[]]::new(161MB)
            [CardIO]::Read($disk,$bytes)
            [CardIO]::Validate($bytes)
        } finally { $disk.Dispose() }
        $file = [IO.File]::Open("$dir\before.img",'CreateNew','Write','None')
        try { $file.Write($bytes) } finally { $file.Dispose() }
        $hash = [CardIO]::Hash($bytes)
        if ((Get-FileHash -LiteralPath "$dir\before.img").Hash -ne $hash) { throw '本地副本校验失败' }
        $log.WriteLine("SHA256 $hash VERIFIED")
    } catch { $log.WriteLine($_.Exception.Message); exit 1 } finally { $log.Dispose() }
    return
}
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$dir = "$PSScriptRoot\readback\$stamp"
if ($CheckOnly) {
    $name = if ($CheckGoal -eq 1) { 'aka00-performance-1ball-300s-log' } else { 'aka00-finals-10ball-300s-log' }
    $Image = "$root\delivery\$name\$name.img"
}
if (!$Image) {
    $card = Get-RobotCard
    Write-Host "只读提取磁盘 $($card.Number) $($card.Drive) $($card.Name) 前 161 MiB 到 $dir"
    if ((Read-Host '输入 READ 继续，其他输入取消') -cne 'READ') { return }
    New-Item -ItemType Directory -Path $dir | Out-Null
    $params = @('-NoLogo','-NoProfile','-NonInteractive','-File',('"' + $PSCommandPath + '"'),'-Stamp',$stamp,'-Key',$card.Key)
    $proc = Start-Process -FilePath "$PSHOME\pwsh.exe" -ArgumentList $params -WorkingDirectory $root -Verb RunAs -WindowStyle Hidden -PassThru -Wait
    $result = Get-Content -LiteralPath "$dir\device.log" -Raw
    if ($proc.ExitCode -ne 0 -or $result -notmatch ' VERIFIED') { throw "读卡未通过校验 $result" }
    $Image = "$dir\before.img"
}
$sourcePath = (Resolve-Path -LiteralPath $Image).Path
$src = & wsl.exe -d Debian --exec wslpath -u $sourcePath
if ($LASTEXITCODE -ne 0) { throw '无法解析镜像路径' }
& wsl.exe -d Debian --cd $root --exec python3 -IBu race/finals.py $src "race/readback/$stamp"
if ($LASTEXITCODE -ne 0) { throw "分析失败，请保留 $dir 内的原始文件" }
Write-Host "报告路径 $dir\report.md"
