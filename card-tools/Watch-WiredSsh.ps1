#requires -Version 7.2
[CmdletBinding()]
param(
    [ValidateRange(0, 604800)][int]$DurationSeconds = 0,
    [ValidateSet('Xshell', 'ssh')][string]$ClientProcess = 'Xshell'
)

$ErrorActionPreference = 'Stop'
$robot = '192.168.50.1'
$localAddress = '192.168.50.2'
$sshConfig = Join-Path $PSScriptRoot 'wired/ssh_config'
$sshExe = (Get-Command ssh.exe -CommandType Application | Select-Object -First 1).Source
$runDir = Join-Path (Split-Path $PSScriptRoot) ("card-tools/local/logs/ssh-watch-{0}-{1}" -f (Get-Date -Format 'yyyyMMdd-HHmmss'), $PID)
$null = New-Item -ItemType Directory -Path $runDir
$timeline = Join-Path $runDir 'timeline.jsonl'
$eventsFile = Join-Path $runDir 'windows-events.jsonl'
$utf8 = [Text.UTF8Encoding]::new($false)
[IO.File]::WriteAllText($eventsFile, '', $utf8)

function Write-Record($Kind, $Data) {
    $line = [ordered]@{time = [DateTimeOffset]::Now.ToString('o'); kind = $Kind; data = $Data}
    [IO.File]::AppendAllText($timeline, (ConvertTo-Json $line -Compress -Depth 6) + [Environment]::NewLine, $utf8)
}

function Get-WiredSample {
    $adapters = @(foreach ($nic in [Net.NetworkInformation.NetworkInterface]::GetAllNetworkInterfaces()) {
        $addresses = @($nic.GetIPProperties().UnicastAddresses | ForEach-Object { $_.Address.IPAddressToString })
        if ($nic.Id -ne $script:nicId -and $localAddress -notin $addresses -and $nic.Description -ne 'ASIX USB to Gigabit Ethernet Family Adapter') { continue }
        if ($localAddress -in $addresses) { $script:nicId = $nic.Id }
        $stats = $nic.GetIPStatistics()
        [ordered]@{name=$nic.Name; id=$nic.Id; description=$nic.Description; state=[string]$nic.OperationalStatus
            ipv4=@($addresses -like '*.*'); speed_bps=$nic.Speed; rx_bytes=$stats.BytesReceived; tx_bytes=$stats.BytesSent
            rx_errors=$stats.IncomingPacketsWithErrors; tx_errors=$stats.OutgoingPacketsWithErrors}
    })
    $sockets = @(foreach ($s in Get-CimInstance -Namespace root/StandardCimv2 -ClassName MSFT_NetTCPConnection -Filter "RemotePort=22 AND RemoteAddress='$robot'") {
        $process = Get-Process -Id $s.OwningProcess -ErrorAction SilentlyContinue
        [ordered]@{process=$process.ProcessName; pid=$s.OwningProcess; local=$s.LocalAddress; port=$s.LocalPort
            state=[int]$s.State} # MIB_TCP_STATE_ESTAB = 5
    })
    $tcp = [Net.NetworkInformation.IPGlobalProperties]::GetIPGlobalProperties().GetTcpIPv4Statistics()
    [ordered]@{adapters=$adapters; sockets=$sockets; host_tcp_retransmitted=$tcp.SegmentsResent; host_tcp_resets=$tcp.ResetConnections}
}

$journals = @(
    @{LogName='Microsoft-Windows-Wired-AutoConfig/Operational'},
    @{LogName='Microsoft-Windows-NetworkProfile/Operational'; Id=@(10000,10001,4001,4003,4004)},
    @{LogName='System'; ProviderName=@('Microsoft-Windows-Kernel-Power','Microsoft-Windows-Power-Troubleshooter',
        'Microsoft-Windows-Kernel-General','Microsoft-Windows-NDIS','Microsoft-Windows-Dhcp-Client','Microsoft-Windows-TCPIP')}
)
$lastId = @{}
$eventSince = (Get-Date).AddMinutes(-15)
function Save-WindowsEvents {
    $until = Get-Date
    foreach ($journal in $journals) {
        $name = $journal.LogName
        $query = $journal.Clone()
        $query.StartTime = $script:eventSince.AddSeconds(-5)
        $query.EndTime = $until
        try { $events = @(Get-WinEvent -FilterHashtable $query -Oldest -ErrorAction Stop) }
        catch {
            if ($_.FullyQualifiedErrorId -notlike 'NoMatchingEventsFound*') { Write-Record 'event_query_error' "$name $($_.Exception.Message)" }
            continue
        }
        foreach ($event in $events) {
            if ($event.RecordId -le $lastId[$name]) { continue }
            $record = [ordered]@{time=([DateTimeOffset]$event.TimeCreated).ToString('o'); log=$name; provider=$event.ProviderName
                id=$event.Id; record=$event.RecordId; message=$event.Message}
            [IO.File]::AppendAllText($eventsFile, (ConvertTo-Json $record -Compress) + [Environment]::NewLine, $utf8)
            $lastId[$name] = $event.RecordId
        }
    }
    $script:eventSince = $until
}

$remoteReport = @'
echo UPTIME; cat /proc/uptime
echo ETHERNET; cat /proc/aka00_eth /proc/net/dev
echo DROPBEAR_PID; cat /run/aka00-wired.pid
for f in /root/wired.prev.log /root/wired.log; do
    echo "$f"; if [ -r "$f" ]; then tail -n 35 "$f"; fi
done
'@
function Invoke-WiredProbe([string]$Reason) {
    $file = 'probe-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.log'
    Write-Record 'probe_start' @{reason=$Reason; file=$file}
    Write-Host "$(Get-Date -Format HH:mm:ss)  $Reason  $file"
    $ping = [Net.NetworkInformation.Ping]::new()
    try {
        $reply = $ping.Send($robot, 700)
        Write-Record 'ping' @{status=[string]$reply.Status; ms=$reply.RoundtripTime}
    } catch { Write-Record 'ping_error' $_.Exception.Message } finally { $ping.Dispose() }

    $start = [Diagnostics.ProcessStartInfo]::new($sshExe)
    $start.UseShellExecute = $false
    $start.RedirectStandardOutput = $true
    $start.RedirectStandardError = $true
    $start.CreateNoWindow = $true
    foreach ($arg in @('-n','-T','-vv','-F',$sshConfig,'-b',$localAddress,'-o','BatchMode=yes','-o','ConnectTimeout=4',
            '-o','ConnectionAttempts=1','aka00-wired',($remoteReport -replace '\r',''))) { $start.ArgumentList.Add($arg) }
    $child = [Diagnostics.Process]::new()
    $child.StartInfo = $start
    $started = $false
    try {
        $started = $child.Start()
        $out = $child.StandardOutput.ReadToEndAsync()
        $err = $child.StandardError.ReadToEndAsync()
        $timedOut = !$child.WaitForExit(9000)
        if ($timedOut) { $child.Kill($true); $child.WaitForExit() }
        $board = $out.GetAwaiter().GetResult()
        $trace = $err.GetAwaiter().GetResult()
        $report = @("$Reason | $([DateTimeOffset]::Now.ToString('o'))", $trace, $board) -join [Environment]::NewLine
        [IO.File]::WriteAllText((Join-Path $runDir $file), $report, $utf8)
        $uptime = $null
        if ($board -match '(?m)^UPTIME\r?\n([0-9.]+) ') { $uptime = [double]::Parse($Matches[1], [cultureinfo]::InvariantCulture) }
        Write-Record 'probe_end' @{file=$file; exit=$child.ExitCode; timeout=$timedOut; uptime_s=$uptime}
        return ($child.ExitCode -eq 0 -and $null -ne $uptime)
    } finally {
        if ($started -and !$child.HasExited) { $child.Kill($true) }
        $child.Dispose()
    }
}

Write-Host "日志目录 $runDir"
Write-Host '照常使用终端。断线时可在本窗口按 M 标记，按 Q 或 Ctrl+C 结束。'
$clock = [Diagnostics.Stopwatch]::StartNew()
$prevPorts = @()
$prevLink = $null
$nextProbe = 0
$nextEvents = 0
$retry = $true
$canReadKeys = [Environment]::UserInteractive -and ![Console]::IsInputRedirected
Write-Record 'start' @{target=$robot; source=$localAddress; watch=$ClientProcess; poll_seconds=4}
try {
    while ($true) {
        $reason = $null
        $quit = $false
        if ($canReadKeys) {
            try {
                while ([Console]::KeyAvailable) {
                    switch ([Console]::ReadKey($true).Key) {
                        M { $reason = 'manual_mark'; Write-Record 'manual_mark' '用户标记' }
                        Q { $quit = $true }
                    }
                }
            } catch { $canReadKeys = $false }
        }
        if ($quit) { break }
        try {
            $sample = Get-WiredSample
            Write-Record 'sample' $sample
            $ports = @($sample.sockets | Where-Object { $_.state -eq 5 -and $_.process -like "$ClientProcess*" } |
                ForEach-Object { "$($_.pid)/$($_.port)" })
            $lost = @($prevPorts | Where-Object { $_ -notin $ports })
            if ($lost.Count) {
                Write-Record 'session_disappeared' @{client=$ClientProcess; pid_port=$lost}
                if (!$reason) { $reason = 'session_disappeared' }
            }
            $prevPorts = $ports
            $link = @($sample.adapters | Where-Object { $_.state -eq 'Up' -and $localAddress -in $_.ipv4 }).Count -gt 0
            if ($null -ne $prevLink -and $prevLink -ne $link) {
                Write-Record 'link_change' @{up=$link}
                if (!$reason) { $reason = 'link_change' }
            }
            $prevLink = $link
        } catch { Write-Record 'sample_error' $_.Exception.Message }
        if (!$reason -and $retry -and $clock.Elapsed.TotalSeconds -ge $nextProbe) {
            $reason = if ($nextProbe -eq 0) { 'baseline' } else { 'recovery_check' }
        }
        if ($reason) {
            try { $retry = !(Invoke-WiredProbe $reason) }
            catch { $retry = $true; Write-Record 'probe_error' $_.Exception.Message }
            $nextProbe = $clock.Elapsed.TotalSeconds + 30
        }
        if ($reason -or $clock.Elapsed.TotalSeconds -ge $nextEvents) {
            Save-WindowsEvents
            $nextEvents = $clock.Elapsed.TotalSeconds + 20
        }
        if ($DurationSeconds -and $clock.Elapsed.TotalSeconds -ge $DurationSeconds) { break }
        Start-Sleep -Seconds 4
    }
} finally {
    Save-WindowsEvents
    Write-Record 'stop' @{elapsed_s=[math]::Round($clock.Elapsed.TotalSeconds,1)}
    Write-Host "日志已保存到 $runDir"
}
