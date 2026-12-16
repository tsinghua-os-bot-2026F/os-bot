[CmdletBinding()]
param([switch]$WithLoad)

$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'p01-wired.ps1')
$package = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../target/round6/p0-p1')).Path
$config = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../../card-tools/wired/ssh_config')).Path
$bench = Join-Path $package 'encoder_latency'
$digest = (Get-FileHash -LiteralPath $bench).Hash.ToLowerInvariant()
if ((Get-Content -LiteralPath "$bench.sha256" -Raw).Trim() -cne "$digest  encoder_latency") {
    throw '静止测试程序校验失败，请重新构建。'
}
$options = @('-o', 'BatchMode=yes', '-o', 'ConnectTimeout=6', '-F', $config)
$ssh = @('-T') + $options + 'aka00-wired'
$loader = Invoke-AkarsTransfer ssh.exe ($ssh + 'cat /proc/aka00_loader')
Write-Host $loader
if ($loader -notmatch '\brr_slice_us=1000\b') {
    Write-Warning '当前内核未检测到 1 ms 时间片。本次结果只能作为旧内核对照。'
}
$remote = & (Join-Path $PSScriptRoot 'p01-stage.ps1') -PackagePath $package
Invoke-AkarsTransfer scp.exe (@('-O') + $options + @($bench, "aka00-wired:${remote}/")) | Out-Host
$probe = @'
set -eu
cd __REMOTE__
echo '__DIGEST__  encoder_latency' | sha256sum -c -
chmod 700 encoder_latency
idle() {
    if sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1 ||
        pidof akars perception_bench encoder_latency map_frames capture-bench grab-cal turn-cal speed-cal >/dev/null 2>&1; then
        echo '车辆设备正被占用，停止测试。' >&2
        exit 1
    fi
}
measure() {
    result=$(./encoder_latency "$@" live) || { echo "$result"; return 1; }
    echo "$result"
}
idle
measure 500 16 || { echo ENCODER_FAILED; exit 0; }
idle
measure 1000 0 || { echo ENCODER_FAILED; exit 0; }
if [ "__LOAD__" = yes ]; then
    idle
    model=/tmp/aka00-384-20411c19.cvimodel
    test -s "$model"
    (i=0; while [ "$i" -lt 28 ]; do sha256sum "$model" >/dev/null; i=$((i + 1)); done) &
    load=$!
    rc=0
    measure 320 4 || rc=$?
    wait "$load"
    if [ "$rc" -ne 0 ]; then echo ENCODER_FAILED; exit 0; fi
fi
echo ENCODER_OK
'@
$load = if ($WithLoad) { 'yes' } else { 'no' }
$probe = $probe.Replace('__REMOTE__', $remote).Replace('__DIGEST__', $digest).Replace('__LOAD__', $load).Replace("`r", '')
Write-Host "静止测试目录 $remote，测试期间请勿启动其他程序。"
$rows = @(Invoke-AkarsTransfer ssh.exe ($ssh + $probe) -TimeoutSeconds 90)
$rows | Where-Object { $_ -notin 'ENCODER_OK', 'ENCODER_FAILED' } | Write-Output
if ($rows[-1] -cne 'ENCODER_OK') { throw '编码器验收未通过，请检查上面的耗时与错误计数。' }
Write-Output "静止测试通过。调试程序已就绪 $remote"
