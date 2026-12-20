[CmdletBinding(DefaultParameterSetName = 'Deploy')]
param(
    [Parameter(ParameterSetName = 'Deploy')][switch]$Rebuild,
    [Parameter(ParameterSetName = 'Check')][switch]$CheckOnly
)

$ErrorActionPreference = 'Stop'
if ($PSVersionTable.PSVersion.Major -lt 7) { throw '需要 PowerShell 7。' }
. (Join-Path $PSScriptRoot 'p01-wired.ps1')
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/..").Path
$package = Join-Path $root 'target/round6/p0-p1'
$manifest = Join-Path $package 'SHA256SUMS'
$config = (Resolve-Path -LiteralPath "$root/../card-tools/wired/ssh_config").Path
$sshArgs = @('-T', '-o', 'ConnectTimeout=6', '-o', 'ConnectionAttempts=3',
    '-o', 'BatchMode=yes', '-F', $config, 'aka00-wired')

function Test-AkarsPackage {
    if (!(Test-Path -LiteralPath $manifest -PathType Leaf)) { return $false }
    $built = (Get-Item -LiteralPath $manifest).LastWriteTimeUtc
    $inputs = 'Cargo.toml', 'Cargo.lock', 'build.rs', 'rust-toolchain.toml', '.cargo/config.toml',
        'scripts/race-p0-p1.sh', 'scripts/race-cross.sh', 'scripts/env.sh', 'scripts/check_p01.py'
    foreach ($file in $inputs) {
        if ((Get-Item -LiteralPath "$root/$file").LastWriteTimeUtc -gt $built) { return $false }
    }
    if (Get-ChildItem -LiteralPath "$root/src", "$root/examples" -Recurse -File |
            Where-Object LastWriteTimeUtc -gt $built | Select-Object -First 1) { return $false }

    $names = 'akars', 'route_bench', 'map_frames', '06-p0.toml', '07-p1.toml', '08-p2.toml', 'p01-field.sh'
    $lines = @(Get-Content -LiteralPath $manifest)
    if ($lines.Count -ne $names.Count) { return $false }
    foreach ($name in $names) {
        if (!(Test-Path -LiteralPath "$package/$name" -PathType Leaf)) { return $false }
        $hash = (Get-FileHash -LiteralPath "$package/$name").Hash.ToLowerInvariant()
        if ($lines -cnotcontains "$hash  $name") { return $false }
    }
    foreach ($file in 'profiles/06-p0.toml', 'profiles/07-p1.toml', 'profiles/08-p2.toml', 'scripts/p01-field.sh') {
        $hash = (Get-FileHash -LiteralPath "$root/$file").Hash.ToLowerInvariant()
        if ($lines -cnotcontains "$hash  $(Split-Path -Leaf $file)") { return $false }
    }
    return $true
}

Write-Host '[1/3] 检查本地 AKARS 实机包。'
if ($Rebuild -or !(Test-AkarsPackage)) {
    if ($CheckOnly) { throw '本地包缺失、过期或校验失败。请直接双击 15 重新部署。' }
    Write-Host '正在通过 WSL Ubuntu 编译，完成后会继续部署。'
    & wsl.exe -d Ubuntu --cd $root --exec bash -lc 'bash scripts/race-p0-p1.sh'
    if ($LASTEXITCODE -ne 0 -or !(Test-AkarsPackage)) {
        throw '构建或校验失败，未向车端上传。请检查上方构建输出。'
    }
}
$digest = (Get-FileHash -LiteralPath $manifest).Hash.ToLowerInvariant()
Write-Host "[2/3] 通过网线连接小车，检查空闲状态和版本 $($digest.Substring(0, 12))。"
$probe = @'
set -eu
if sh /etc/init.d/chenlongos-akars status >/dev/null 2>&1 ||
   pidof akars map_frames capture-bench grab-cal turn-cal speed-cal >/dev/null 2>&1; then
    echo '小车程序正在运行。请等本轮结束，确认停车后再部署。' >&2
    exit 1
fi
test -r /root/active.cvimodel || { echo '车端模型不可读。' >&2; exit 1; }
entry=/tmp/akars.sh
if test -L "$entry" || { test -e "$entry" && ! grep -q '^# akars-p01-deploy ' "$entry"; }; then
    echo '车端 /tmp/akars.sh 已被其他文件占用，未覆盖。' >&2
    exit 1
fi
if test -f "$entry" && grep -Fxq '# akars-p01-deploy v3 __HASH__' "$entry" &&
   sh "$entry" check >&2; then
    echo ready
else
    echo upload
fi
'@
try {
    $state = Invoke-AkarsTransfer ssh.exe ($sshArgs + $probe.Replace('__HASH__', $digest).Replace([string][char]13, ''))
} catch {
    throw "车端检查失败。请确认小车已开机、网线已连接且可用 Xshell 登录。$($_.Exception.Message)"
}
if ($state -ceq 'ready') {
    Write-Host '[3/3] 小车已有相同版本，校验通过，无需重复上传。'
} elseif ($state -ceq 'upload') {
    if ($CheckOnly) { throw '车端还没有通过校验的当前版本。请双击 15 部署。' }
    Write-Host '[3/3] 上传并校验新包。校验成功后更新固定入口。'
    $remote = & "$PSScriptRoot/p01-stage.ps1" -PackagePath $package
    if ($remote -isnot [string] -or $remote -cnotmatch '^/tmp/akars-p01-[A-Za-z0-9]{6}\z') {
        throw '无法确认临时目录，未更新入口。'
    }
    # Keep the launcher in the staging directory until its check succeeds.
    $publish = @'
set -eu
umask 077
cd __REMOTE__
cat > launch.sh <<'LAUNCH'
#!/bin/sh
# akars-p01-deploy v3 __HASH__
set -eu
cd __REMOTE__
echo '__HASH__  SHA256SUMS' | sha256sum -c -
case "$#" in
    0) set -- check ;;
    1) case "$1" in
           1) set -- run-p0 ;;
           2|3|10) set -- run-p1 "$1" ;;
           check|grip|run-p0|observe-p0|observe-p1|observe-p2) ;;
           *) echo '用法 sh /tmp/akars.sh [check|1|2|3|10|observe-p2|p2 次数]' >&2; exit 2 ;;
       esac ;;
    2) case "$1" in
           p2) set -- run-p2 "$2" ;;
           run-p1|run-p2) ;;
           *) exit 2 ;;
       esac ;;
    *) exit 2 ;;
esac
exec sh ./p01-field.sh "$@"
LAUNCH
sh launch.sh check >/dev/null
mv -f launch.sh /tmp/akars.sh
sh /tmp/akars.sh check
'@
    $publish = $publish.Replace('__REMOTE__', $remote).Replace('__HASH__', $digest).Replace([string][char]13, '')
    Invoke-AkarsTransfer ssh.exe ($sshArgs + $publish) | Out-Host
} else {
    throw '车端返回了无法识别的状态，未更新入口。'
}

Write-Host 'AKARS 已就绪，未启动运动。以下命令请在小车 Xshell 窗口单独执行。' -ForegroundColor Green
Write-Host '  仅检查    sh /tmp/akars.sh'
Write-Host '  单球 P0   sh /tmp/akars.sh 1'
Write-Host '  双球 P1   sh /tmp/akars.sh 2'
Write-Host '  三球 P1   sh /tmp/akars.sh 3'
Write-Host '  十球 P1   sh /tmp/akars.sh 10'
Write-Host '  双红桶观察 P2  sh /tmp/akars.sh observe-p2'
Write-Host '  双红桶多球 P2  sh /tmp/akars.sh p2 3   （3 可改为 1 到 10）'
Write-Host '  夹爪标定  在电脑上双击 tools\16-夹爪标定.cmd'
Write-Host '运动前倒计时 10 秒。重启后再次双击 15。关机前先导出 /tmp 下的测试日志。'
