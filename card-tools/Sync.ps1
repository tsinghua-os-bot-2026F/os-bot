#requires -Version 7.2
param(
    [Parameter(Mandatory)][ValidateSet('Pull','Push','Wired')][string]$Direction,
    [switch]$CheckOnly,
    [switch]$R3,
    [switch]$Hybrid,
    [switch]$Feedback,
    [switch]$P0Profile,
    [switch]$P3Profile,
    [switch]$P2Profile,
    [switch]$RebuildRoot,
    [switch]$SelectMode,
    [ValidatePattern('^WRITE \d+$')][string]$WriteConfirmation
)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
. "$PSScriptRoot\Card.ps1"
$root = Split-Path -Parent $PSScriptRoot
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$guard = $null

function Invoke-Stage([string]$Stage) {
    $program = if ($Direction -eq 'Wired') { 'card-tools/wired.py' } else { 'card-tools/stage.py' }
    if ($R3) { $Stage += '-r3' }
    if ($Hybrid) { $Stage += '-hybrid' }
    if ($RebuildRoot) { $Stage += '-rebuild' }
    if ($Feedback) { $Stage += '-feedback' }
    if ($P0Profile) { $Stage += '-profile' }
    if ($P3Profile) { $Stage += '-p3-profile' }
    if ($P2Profile) { $Stage += '-p2-profile' }
    & wsl.exe -d Ubuntu --cd $root --exec python3 -I -B -u $program $Stage $stamp
    if ($LASTEXITCODE -ne 0) { throw "处理镜像失败：$Stage。未继续执行后续步骤。" }
}

function Invoke-Device([string]$Task) {
    $arguments = @('-NoLogo','-NoProfile','-NonInteractive','-File',"`"$PSScriptRoot\Device.ps1`"",$Task,$stamp,$card.Key)
    if ($Task -eq 'Write') {
        $arguments += @($beforeHash,$readyHash)
    }
    $record = Join-Path $jobDir "$Task.log"
    Write-Host '需要物理磁盘访问权限，请在 Windows 授权窗口中核对 PowerShell。'
    $process = Start-Process -FilePath "$PSHOME\pwsh.exe" -ArgumentList $arguments -WorkingDirectory $root `
        -Verb RunAs -WindowStyle Hidden -PassThru -Wait
    if (Test-Path -LiteralPath $record) { Get-Content -LiteralPath $record | Out-Host }
    if ($process.ExitCode -ne 0 -or !(Test-Path -LiteralPath $record) -or
        (Get-Content -LiteralPath $record -Tail 1) -notmatch ' VERIFIED$') {
        throw "磁盘操作 $Task 未通过校验。请查看 $record；如已开始写入，请勿上车。"
    }
}

try {
    if ($SelectMode) {
        if ($Direction -ne 'Wired' -or !$Feedback -or $CheckOnly -or $RebuildRoot -or $P0Profile -or $P3Profile -or $P2Profile -or $Hybrid -or $R3) {
            throw '请选择有线向量版交互写卡入口。'
        }
        Write-Host 'SG2002 向量修复版，网线调试，上电待机。'
        Write-Host '1  更新内核和 AKARS，保留卡内配置和日志。'
        Write-Host '2  更新内核、AKARS 和最新 P0 配置，保留模型及日志；替换卡内 akars.toml。' -ForegroundColor Yellow
        Write-Host '3  重建整个根分区，使用本地 P0 和 384 模型；原配置和日志只留在刷前备份中。' -ForegroundColor Yellow
        Write-Host '0  退出'
        $modeChoice = Read-Host '请选择 1、2、3 或 0，按回车确认'
        if ($modeChoice -notin @('1','2','3')) { Write-Host '已取消。'; return }
        $P0Profile = $modeChoice -eq '2'
        $RebuildRoot = $modeChoice -eq '3'
    }
    if ($RebuildRoot -and !$Feedback) { throw '-RebuildRoot 仅适用于有线向量修复版。' }
    if ($Feedback -and ($Direction -ne 'Wired' -or $Hybrid -or $R3)) { throw '-Feedback 仅适用于 Wired，单独选择即可。' }
    if ($P0Profile -and (!$Feedback -or $Direction -ne 'Wired' -or $RebuildRoot -or $Hybrid -or $R3)) {
        throw '-P0Profile 仅适用于有线向量版保留更新。'
    }
    if ($P3Profile -and (!$Feedback -or $Direction -ne 'Wired' -or $RebuildRoot -or $P0Profile -or $Hybrid -or $R3)) {
        throw '-P3Profile 仅适用于有线向量版保留更新。'
    }
    if ($P2Profile -and (!$Feedback -or $Direction -ne 'Wired' -or $RebuildRoot -or $P0Profile -or $P3Profile -or $Hybrid -or $R3)) {
        throw '-P2Profile 仅适用于有线向量版保留更新。'
    }
    if ($Feedback) { Write-Host '已选择有线向量修复版，写入含 1 ms 调度、相机曝光和向量上下文的内核及配套 AKARS。' }
    if ($R3 -and $Direction -ne 'Wired') { throw '-R3 仅适用于 Wired。' }
    if ($Hybrid -and ($Direction -ne 'Wired' -or $R3)) { throw '-Hybrid 仅适用于 Wired，已含 R3，请勿同时指定 -R3。' }
    if ($Hybrid) { Write-Host '已选择 wired-hybrid，更新待机入口和模型选择脚本。保留有线 SSH，抓球仅手动启动，关闭自动预热。' }
    if ($R3) { Write-Host '已选择 wired-r3 合并测试版，尚待实车验证。' }
    $store = Get-CardBackupStore
    $jobDir = Join-Path $store $stamp
    if ($Direction -eq 'Wired' -and $CheckOnly) {
        Invoke-Stage 'check'
        Write-Host '有线版本地预检通过，未访问物理磁盘。'
        return
    }
    $card = Get-RobotCard
    Write-Host "目标：磁盘 $($card.Number)  $($card.Name)  $($card.Drive) BOOT  $($card.Size) 字节"
    if ($Direction -ne 'Pull' -and $card.ReadOnly) { throw '卡被写保护，请检查读卡器锁定开关。' }
    if ($Direction -eq 'Pull') { Invoke-Stage 'check-pull' } else { Invoke-Stage 'check' }
    if ($CheckOnly) { Write-Host '只读预检通过，未执行同步。'; return }
    if ([Console]::IsInputRedirected -and !$WriteConfirmation) {
        throw '请直接双击脚本并手动确认，或传入与目标磁盘号匹配的 -WriteConfirmation "WRITE <磁盘号>"。'
    }
    if ($Direction -eq 'Pull') {
        Write-Host "从小车卡读到 $root。备份后更新本地启动文件、根分区、card-tools\local\root 和日志。保留源码。"
        Write-Host '识别到有线调试版时只保存原卡备份和日志，保留本地离线系统。'
        if ((Read-Host '输入 READ 继续，其他输入取消') -cne 'READ') { Write-Host '已取消。'; return }
    } elseif ($Direction -eq 'Wired') {
        $mode = 'wired'
        Write-Host 'SG2002 有线调试版。上电待机，启动 SSH 和单机 DHCP，仅限网线直连电脑。'
        if ($RebuildRoot) {
            Write-Host '重建整个 100 MiB 根分区，使用本地 P0 和 384 模型。原有程序、配置和日志只留在备份中。' -ForegroundColor Yellow
        } elseif ($P0Profile) {
            Write-Host '更新 /root/akars、内核和 /root/akars.toml 为最新 06-P0 实测配置；保留模型、日志及其他卡内文件。旧配置已包含在刷前备份中。' -ForegroundColor Yellow
        } elseif ($P3Profile) {
            Write-Host '更新有线内核、AKARS 和 P3 配置，保留卡内模型和日志。上电待机，通过 SSH 手动启动测试。' -ForegroundColor Yellow
        } elseif ($P2Profile) {
            Write-Host '更新为有线向量内核，并安装当前源码编译的 P2 AKARS 与 08-p2.toml；保留模型和日志。' -ForegroundColor Yellow
        } elseif ($Feedback) {
            Write-Host '更新 /root/akars 和有线待机系统，沿用卡内配置、标定和模型。'
        } else {
            Write-Host '以本次卡内系统为基础，保留小车应用、配置和模型，安装有线内核及调试工具。'
        }
        Write-Host '备份和候选镜像含小车主机密钥，请保存在本机。写入前还要核对目标磁盘。'
    } else {
        Write-Host '从本地 OS 写回小车卡。将完整替换 100 MiB 根分区，并同步启动文件。'
        Write-Host '1  重新编译 akars，使用 profiles/01-safe-baseline.toml 和 v4 模型，上电待机。'
        Write-Host '2  写回本地镜像和 card-tools\local\root 中的修改，保留本地启动方式。'
        $choice = Read-Host '输入 1 或 2，其他输入取消'
        if ($choice -notin @('1','2')) { Write-Host '已取消。'; return }
        $mode = if ($choice -eq '1') { 'build' } else { 'snapshot' }
        if ($mode -eq 'snapshot' -and ![IO.File]::Exists((Join-Path $root 'card-tools\local\root\original.json'))) {
            throw '请先运行 01-卡到OS，获得可编辑的 card-tools\local\root 副本。'
        }
    }
    $guard = [IO.File]::Open((Join-Path $store 'sync.lock'),'OpenOrCreate','ReadWrite','None')
    if (Test-Path -LiteralPath $jobDir) { throw '本次备份目录已存在，请重新运行。' }
    [void][IO.Directory]::CreateDirectory($jobDir)
    Write-Host "本次备份保存在 $jobDir"
    Write-Host '正在保存卡上原有系统，请勿拔卡或打开盘符。'
    if ($Direction -eq 'Pull') {
        Invoke-Device 'Read'
        Invoke-Stage 'pull'
        if (Test-Path -LiteralPath (Join-Path $jobDir 'race-only')) {
            Write-Host "比赛版读卡完成。原卡和日志保存在 $jobDir 和 $jobDir\logs。本地离线系统未改动。"
        } elseif (Test-Path -LiteralPath (Join-Path $jobDir 'wired-only')) {
            Write-Host "有线版读卡完成。原卡系统及本次日志保存在 $jobDir 和 $jobDir\logs。本地离线系统未改动。"
        } else {
            Write-Host "读卡完成。程序与配置在 $root\card-tools\local\root\root，日志在 $root\card-tools\local\logs。"
        }
    } else {
        Invoke-Device 'Backup'
        $beforeHash = (Get-FileHash -LiteralPath (Join-Path $jobDir 'before.img')).Hash
        Invoke-Stage $mode
        $readyHash = (Get-FileHash -LiteralPath (Join-Path $jobDir 'ready.img')).Hash
        if ($readyHash -eq $beforeHash) { Write-Host '内容完全一致，无需写入。'; return }
        Write-Host "将覆盖磁盘 $($card.Number) $($card.Drive) 的小车系统。请确认启动方式，首次上电请架空车轮，避开机械臂。" -ForegroundColor Yellow
        if ($RebuildRoot) {
            Write-Host '重建模式会替换整份根分区。请核对备份目录，确认接受本地 P0 配置。' -ForegroundColor Yellow
        } elseif ($P0Profile) {
            Write-Host '本次会替换卡内 /root/akars.toml。请确认刷前备份已保存并接受 06-P0 配置。' -ForegroundColor Yellow
        } elseif ($P3Profile) {
            Write-Host '本次会替换卡内 /root/akars 和 /root/akars.toml。请确认完整刷前备份已保存并接受 P3 配置。' -ForegroundColor Yellow
        } elseif ($P2Profile) {
            Write-Host '本次会替换卡内 /root/akars 和 /root/akars.toml。请确认刷前备份已保存并接受 P2 配置。' -ForegroundColor Yellow
        } elseif ($Direction -eq 'Wired') {
            Write-Host '已核对小车应用、配置、模型及日志。请检查备份目录和读卡器。'
        } else {
            Write-Host '本次刷写会替换卡上的配置和日志。请确认备份目录正确，且没有更换读卡器。'
        }
        Write-Host "待写入 SHA-256：$readyHash"
        $token = "WRITE $($card.Number)"
        $confirmation = if ($WriteConfirmation) { $WriteConfirmation } else { Read-Host "输入 $token 才写卡，其他输入取消" }
        if ($confirmation -cne $token) { throw "确认串与目标不匹配（目标磁盘 $($card.Number)），未写卡。" }
        Write-Host '正在复核原卡、写入并回读校验，请勿拔卡。'
        Invoke-Device 'Write'
        Write-Host '写卡完成，回读校验通过。'
    }
    Write-Host '如需拔卡，请在 Windows 中安全弹出读卡器。'
} catch {
    Write-Host "未完成：$($_.Exception.Message)" -ForegroundColor Red
    exit 1
} finally {
    if ($null -ne $guard) { $guard.Dispose() }
}
