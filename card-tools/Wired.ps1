param([switch]$CheckOnly)
$ErrorActionPreference = 'Stop'
$config = Join-Path $PSScriptRoot 'wired\ssh_config'
$localAddress = '192.168.50.2'
$robot = '192.168.50.1'

try {
    $deadline = [DateTime]::UtcNow.AddSeconds(45)
    do {
        $addresses = @(Get-NetIPAddress -AddressFamily IPv4 -IPAddress $localAddress -AddressState Preferred -ErrorAction SilentlyContinue |
            Where-Object PrefixLength -EQ 24)
        if ($addresses.Count -gt 0) { break }
        Start-Sleep -Seconds 1
    } while ([DateTime]::UtcNow -lt $deadline)
    if ($addresses.Count -ne 1) { throw "请确认直连网口已获得唯一的 $localAddress/24 地址。" }
    $index = $addresses[0].InterfaceIndex
    $ethernet = Get-NetAdapter -Physical | Where-Object {
        $_.ifIndex -eq $index -and $_.InterfaceType -eq 6 -and $_.Status -eq 'Up'
    }
    if (!$ethernet) { throw '目标地址未配置在已连接的物理以太网接口上。' }
    $route = @(Find-NetRoute -RemoteIPAddress $robot | Where-Object NextHop -EQ '0.0.0.0')
    if ($route.Count -ne 1 -or $route[0].InterfaceIndex -ne $index) {
        throw "到 $robot 的路由未走直连网口，请检查 WLAN 和 VPN 网段。"
    }
    $options = @('-F', $config, '-b', $localAddress, 'aka00-wired')
    $report = & ssh.exe @options 'if [ -r /proc/aka00_loader ]; then cat /proc/aka00_loader; fi; cat /proc/aka00_eth /proc/net/dev && sh /etc/init.d/chenlongos-akars status'
    $status = $LASTEXITCODE
    $report | Write-Host
    if ($status -ne 0 -and !($status -eq 1 -and $report -match '^akars stopped')) {
        throw "SSH 或状态检查失败，退出码 $status。"
    }
    if (!($report -match 'wired12 eth0 state=registered .*link_mbps=(10|100)\b') -or
        !($report -match '^akars (running|stopped|busy)')) { throw '网卡或应用状态不符合有线调试版预期。' }
    if ($CheckOnly) { return }
    & ssh.exe @options
    exit $LASTEXITCODE
} catch {
    [Console]::Error.WriteLine($_.Exception.Message)
    exit 1
}
