function Confirm-LagPosition {
    param([string]$Label, [string]$Observation, [switch]$FinalCheck)
    while ($true) {
        Write-Host "[$Label] 现在没有倒计时。确认车轮停稳后可移动小车，让固定红桶在约 1 米外完整居中，理好网线。"
        $ready = Read-Host '摆好车并松手后输入 OK 做静止检查，其他输入结束'
        if ($ready -ne 'OK') { return $false }
        Invoke-LagCapture lag-link
        $stationary = Invoke-LagCapture $Observation
        if (!(Invoke-LagSolver static @($stationary))) {
            Write-Warning '这次静止检查未通过。请按提示检查桶位和编码器，调整后可重测。车轮不会自动启动。'
            continue
        }
        if ($FinalCheck) { return $true }
        $answer = Read-Host "[$Label] 静止检查通过。确认人已离开车轮、场地清空后输入 GO 启动本轮，R 重新摆车，其他输入结束"
        if ($answer -eq 'R') { continue }
        return ($answer -eq 'GO')
    }
}

function Invoke-LagSequence {
    param([switch]$UpdateProfiles)
    $folders = @()
    $rounds = @(
        @{ Label = '1/3 左起'; Mode = 'lag-left'; Observation = 'observe-p0' }
        @{ Label = '2/3 右起'; Mode = 'lag-right'; Observation = 'observe-p0' }
        @{ Label = '3/3 独立复测'; Mode = 'lag-verify'; Observation = 'observe-p1' }
    )
    foreach ($round in $rounds) {
        if (!(Confirm-LagPosition -Label $round.Label -Observation $round.Observation)) { return $false }
        Write-Host "[$($round.Label)] 10 秒后车轮开始转动。请勿再碰小车，随时准备断电。Ctrl+C 取消。"
        Start-Sleep -Seconds 10
        $folder = Invoke-LagCapture $round.Mode
        $folders += $folder
        Write-Host "[$($round.Label)] 车端已报告停稳，当前轮次已退出。后续不会自动发车。"
        if ($folders.Count -lt 3 -and !(Invoke-LagSolver train $folders)) {
            throw "标定记录、停车或拟合未通过，终止后续动作。请检查 $folder"
        }
        if (Select-String -LiteralPath (Join-Path $folder 'run.log') -Pattern '^\[lag\] reposition_required ' -Quiet) {
            Write-Warning '本轮结束时桶偏离起点超过 65 px。请人工重新对准，不会自动转动纠偏。'
            if ($folders.Count -eq 3 -and !(Confirm-LagPosition -Label '复测结束，仅检查位置' -Observation observe-p1 -FinalCheck)) {
                return $false
            }
        }
    }
    $step = if ($UpdateProfiles) { 'apply' } else { 'verify' }
    if (!(Invoke-LagSolver $step $folders)) { throw '三轮验证或写入未通过，已停止。请检查本次采集目录。' }
    return $true
}
