#requires -Version 7.2
#requires -RunAsAdministrator
param(
    [Parameter(Mandatory)][ValidateSet('Read','Backup','Write')][string]$Task,
    [Parameter(Mandatory)][ValidatePattern('^\d{8}-\d{6}-\d{3}$')][string]$Stamp,
    [Parameter(Mandatory)][ValidatePattern('^[A-F0-9]{64}$')][string]$Key,
    [ValidatePattern('^[A-F0-9]{64}$')][string]$BeforeHash,
    [ValidatePattern('^[A-F0-9]{64}$')][string]$ReadyHash
)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
. "$PSScriptRoot\Card.ps1"
$store = Get-CardBackupStore
$jobDir = Join-Path $store $Stamp
if ((Get-Item -LiteralPath $jobDir).Attributes -band [IO.FileAttributes]::ReparsePoint) { throw 'Invalid backup directory.' }
$backup = Join-Path $jobDir 'before.img'
$writing = $Task -eq 'Write'
$diskHandle = $null
$volumeHandle = $null
$log = [IO.StreamWriter]::new([IO.File]::Open((Join-Path $jobDir "$Task.log"),'CreateNew','Write','Read'))
$log.AutoFlush = $true
function Report([string]$Message) {
    $log.WriteLine("$(Get-Date -Format 'HH:mm:ss') $Message")
}

try {
    Add-Type -Path "$PSScriptRoot\CardIO.cs"
    if ($writing) {
        if (!$BeforeHash -or !$ReadyHash -or (Get-FileHash -LiteralPath $backup).Hash -ne $BeforeHash) {
            throw '原卡备份缺失或摘要不一致。'
        }
        $image = [IO.File]::ReadAllBytes((Join-Path $jobDir 'ready.img'))
        [CardIO]::Validate($image)
        if ([CardIO]::Hash($image) -ne $ReadyHash) { throw '待写入镜像在确认后发生了变化。' }
    }
    $card = Get-RobotCard
    if ($Key -ne $card.Key -or ($writing -and $card.ReadOnly)) { throw '设备信息发生变化或卡已写保护。' }
    Report "磁盘 $($card.Number) $($card.Drive) $($card.Name) $($card.Size) bytes"
    if ($Task -ne 'Read') { $volumeHandle = [CardIO]::Lock($card.Number,$card.Drive) }
    $diskHandle = [CardIO]::OpenDisk($card.Number,$card.Size,$writing)
    $original = [byte[]]::new(161MB)
    [CardIO]::Read($diskHandle,$original)
    [CardIO]::Validate($original)
    $actual = [CardIO]::Hash($original)
    Report "读卡 SHA-256: $actual"
    if (!$writing) {
        $file = [IO.File]::Open($backup,'CreateNew','Write','None')
        try {
            $file.Write($original,0,$original.Length)
            $file.Flush($true)
        } finally { $file.Dispose() }
        if ((Get-FileHash -LiteralPath $backup).Hash -ne $actual) { throw '备份回读不一致。' }
    } else {
        if ($actual -ne $BeforeHash) { throw '卡上内容已改变，未写入。请关闭资源管理器和其他读卡程序后重试。' }
        [CardIO]::CheckPrefix($original,$image)
        Report '开始刷写：仅根分区和有更改的 BOOT 分区。'
        [CardIO]::WriteChanges($diskHandle,$original,$image)
        Report '刷盘完成，开始回读。'
        [CardIO]::Read($diskHandle,$original)
        $actual = [CardIO]::Hash($original)
        Report "回读 SHA-256: $actual"
        if ($actual -ne $ReadyHash) { throw '回读不一致！请保留备份，勿使用此卡上车。' }
    }
    Report 'VERIFIED'
} catch {
    Report "ERROR $($_.Exception.GetBaseException().Message) $($_.ScriptStackTrace)"
    exit 1
} finally {
    if ($null -ne $diskHandle) { $diskHandle.Dispose() }
    if ($null -ne $volumeHandle) { $volumeHandle.Dispose() }
    $log.Dispose()
}
