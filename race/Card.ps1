#requires -Version 7.2
param(
    [Parameter(Mandatory)][ValidateSet('read','write','restore')][string]$Action,
    [ValidateSet("p2","p3")][string]$Variant = "p2",
    [string]$WriteConfirmation,
    [switch]$CheckOnly
)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
$root = Split-Path -Parent $PSScriptRoot
. "$root\card-tools\Card.ps1"
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$guard = $null

function Invoke-RaceStage([string]$Mode, [string]$SourceStamp) {
    $params = @($Mode, $stamp)
    if ($SourceStamp) { $params += $SourceStamp }
    & wsl.exe -d Ubuntu --cd $root --exec env "AKA_RACE_MODE=$($Variant.ToLowerInvariant())" python3 -IBu race/card.py @params
    if ($LASTEXITCODE -ne 0) { throw "处理镜像失败 $Mode，已停止后续操作。" }
}

function Invoke-RaceDevice([string]$Task) {
    $params = @('-NoLogo','-NoProfile','-NonInteractive','-File',"`"$root\card-tools\Device.ps1`"",$Task,$stamp,$card.Key)
    if ($Task -eq 'Write') { $params += @($beforeHash,$readyHash) }
    $record = Join-Path $jobDir "$Task.log"
    Write-Host '即将请求物理磁盘权限，请在 Windows 授权窗口核对 PowerShell。'
    $process = Start-Process -FilePath "$PSHOME\pwsh.exe" -ArgumentList $params -WorkingDirectory $root `
        -Verb RunAs -WindowStyle Hidden -PassThru -Wait
    if (Test-Path -LiteralPath $record) { Get-Content -LiteralPath $record | Out-Host }
    if ($process.ExitCode -ne 0 -or !(Test-Path -LiteralPath $record) -or
        (Get-Content -LiteralPath $record -Tail 1) -notmatch ' VERIFIED$') {
        throw "磁盘操作 $Task 未通过校验，请查看 $record。如已开始写入，请勿上车。"
    }
}

try {
    $Action = $Action.ToLowerInvariant()
    if ($Action -eq "write") { Write-Host "已选择 $($Variant.ToUpperInvariant())-race，双桶十球，上电启动，无整轮时限。" }
    $store = Get-CardBackupStore
    Invoke-RaceStage "check-$Action"
    if ($CheckOnly) { Write-Host "比赛版 $Action 本地预检通过，未访问物理磁盘。"; return }
    if ([Console]::IsInputRedirected -and !$WriteConfirmation) {
        throw '请直接双击脚本并手动确认，或传入与磁盘号和 P2-race 版本匹配的写卡确认串。'
    }
    $card = Get-RobotCard
    Write-Host "目标磁盘 $($card.Number)  $($card.Name)  $($card.Drive) BOOT  $($card.Size) 字节"
    if ($Action -ne 'read' -and $card.ReadOnly) { throw '卡被写保护。' }
    $sourceStamp = ''
    if ($Action -eq 'read') {
        Write-Host "读取原卡和比赛日志到 $PSScriptRoot\readback\$stamp，保留本地开发文件。"
        if ((Read-Host '输入 READ 继续，其他输入取消') -cne 'READ') { Write-Host '已取消。'; return }
    } elseif ($Action -eq 'write') {
        Write-Host '将备份原卡，随后替换 BOOT 启动文件及整个根分区。比赛版上电即可能运动，无 SSH。' -ForegroundColor Yellow
    } else {
        $choices = @(Get-ChildItem -LiteralPath $store -Directory | Where-Object {
            $_.Name -match '^[0-9]{8}-[0-9]{6}-[0-9]{3}$' -and
            (Test-Path -LiteralPath (Join-Path $_.FullName 'race-original.sha256') -PathType Leaf)
        } | Sort-Object -Property Name -Descending)
        if (!$choices.Count) { throw "未在 $store 找到比赛写卡前的备份。" }
        Write-Host "请从 $store 选择写入比赛版之前的备份。最近 10 个编号如下。"
        $choices | Select-Object -First 10 -ExpandProperty Name | Out-Host
        $sourceStamp = Read-Host '输入要恢复的备份编号，按回车取消'
        if (!$sourceStamp) { Write-Host '已取消。'; return }
        if ($sourceStamp -cnotin $choices.Name) { throw '备份编号无效。' }
        Write-Host "将恢复 $sourceStamp 写入前的系统、配置、日志和原来的启动行为。"
    }
    $guard = [IO.File]::Open((Join-Path $store 'sync.lock'),'OpenOrCreate','ReadWrite','None')
    $jobDir = Join-Path $store $stamp
    if (Test-Path -LiteralPath $jobDir) { throw '本次备份目录已存在，请重新运行。' }
    [void][IO.Directory]::CreateDirectory($jobDir)
    Write-Host "备份存放在 $jobDir。过程中请勿拔卡或打开盘符。"
    if ($Action -eq 'read') {
        Invoke-RaceDevice 'Read'
        Invoke-RaceStage 'read'
        Write-Host "比赛数据已保存到 $PSScriptRoot\readback\$stamp"
    } else {
        Invoke-RaceDevice 'Backup'
        $beforeHash = (Get-FileHash -LiteralPath (Join-Path $jobDir 'before.img')).Hash
        Invoke-RaceStage $Action $sourceStamp
        $readyHash = (Get-FileHash -LiteralPath (Join-Path $jobDir 'ready.img')).Hash
        if ($readyHash -eq $beforeHash) { Write-Host '内容完全一致，无需写入。'; return }
        Write-Host "待写入 SHA-256 为 $readyHash"
        Write-Host "将覆盖磁盘 $($card.Number) $($card.Drive) 的启动文件和根分区。首次上电架空车轮，避开机械臂。" -ForegroundColor Yellow
        $token = "WRITE $($card.Number)"
        if ($Action -eq 'write' -and $Variant -eq 'p2') {
            $token = "WRITE $($card.Number) P2-RACE"
            $confirmation = if ($WriteConfirmation) { $WriteConfirmation } else {
                Read-Host "输入 $token 确认磁盘号与比赛版本，其他输入取消"
            }
            if ($confirmation -cne $token) {
                throw '确认串不匹配，未写卡。'
            }
        } elseif ((Read-Host "输入 $token 才写卡，其他输入取消") -cne $token) {
            Write-Host '已取消，卡未写入。'; return
        }
        Invoke-RaceDevice 'Write'
        Write-Host '写卡完成，回读校验通过。'
        if ($Action -eq 'write') { Write-Host "如需恢复本次写入前的系统，请保留备份编号 $stamp。" }
    }
    Write-Host '请在 Windows 中安全弹出读卡器。'
} catch {
    Write-Host "未完成。$($_.Exception.Message)" -ForegroundColor Red
    exit 1
} finally {
    if ($null -ne $guard) { $guard.Dispose() }
}
