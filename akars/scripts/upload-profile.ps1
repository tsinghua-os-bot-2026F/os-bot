#requires -Version 7.0
[CmdletBinding()]
param(
    [Parameter(Mandatory, Position = 0)]
    [ValidateSet('P0', 'P1', 'P2', 'P3')]
    [string]$Version,
    [switch]$BuildOnly
)

$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'p01-wired.ps1')
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/..").Path
$id = $Version.ToLowerInvariant()
$config = @{ p0 = '06-p0.toml'; p1 = '07-p1.toml'; p2 = '08-p2.toml'; p3 = '09-p3.toml' }[$id]
$package = Join-Path $root "target/upload/$id"
$source = (Resolve-Path -LiteralPath "$root/profiles/$config").Path

Write-Host "[1/2] 编译 AKARS，打包 $Version 的 $config。"
$build = @'
export AKARS_TOOLCHAIN_DIR="${AKARS_TOOLCHAIN_DIR:-$HOME/.cache/Xuantie-900-gcc-linux-6.6.36-musl64-x86_64-V3.4.0}"
export AKARS_OUTPUT_DIR="target/upload/$1" CARGO_NET_OFFLINE=true AKARS_CACHE_SDK=1
export AKARS_BUILD_ROUTE_BENCH=0 AKARS_BUILD_REPLAY_TESTS=0
exec bash scripts/race-cross.sh
'@
& wsl.exe -d Ubuntu --cd $root --exec bash -lc $build.Replace("`r", '') upload $id
if ($LASTEXITCODE -ne 0) { throw "$Version 编译失败，未上传。" }
Copy-Item -LiteralPath $source -Destination "$package/$config" -Force
$fallback = $null
if ($id -eq 'p3') {
    $fallbackSource = (Resolve-Path -LiteralPath "$root/profiles/08-p2.toml").Path
    $fallback = Join-Path $package 'p2-fallback.toml'
    Copy-Item -LiteralPath $fallbackSource -Destination $fallback -Force
    Write-Host "P2 回退配置 SHA-256：$((Get-FileHash -LiteralPath $fallback).Hash)"
}
$launcher = [IO.File]::ReadAllText("$PSScriptRoot/run-profile.sh").Replace("`r`n", "`n")
[IO.File]::WriteAllText("$package/run-profile.sh", $launcher)
if ($BuildOnly) {
    Write-Host "本地包已生成，未连接小车。$package"
    return
}

Write-Host "[2/2] 通过网线上传 $Version。"
$sshConfig = (Resolve-Path -LiteralPath "$root/../card-tools/wired/ssh_config").Path
$options = @('-F', $sshConfig)
$ssh = @('-T') + $options + 'aka00-wired'
$remote = Invoke-AkarsTransfer ssh.exe ($ssh + "umask 077; mktemp -d /tmp/akars-upload-$id-XXXXXX")
if ($remote -isnot [string] -or $remote -cnotmatch "^/tmp/akars-upload-$id-[A-Za-z0-9]{6}\z") {
    throw '未能创建车端临时目录。'
}
$files = @('akars', $config, 'run-profile.sh') | ForEach-Object { Join-Path $package $_ }
if ($fallback) { $files += $fallback }
try {
    Invoke-AkarsTransfer scp.exe (@('-O') + $options + $files + "aka00-wired:${remote}/") -TimeoutSeconds 60
} catch {
    Invoke-AkarsTransfer ssh.exe ($ssh + "/bin/busybox rm -rf '$remote'")
    throw
}

# Switch the launcher only after SCP succeeds. Keep a running package until it exits.
$publish = @'
set -eu
cd __DIR__
trap '/bin/busybox rm -rf __DIR__' EXIT
entry=/tmp/__ID__.sh
previous=$(readlink "$entry" 2>/dev/null || true)
case "$previous" in
    /tmp/akars-upload-__ID__-??????/run-profile.sh)
        old=${previous%/*}
        case "${old#/tmp/akars-upload-__ID__-}" in *[!A-Za-z0-9]*) exit 1 ;; esac
        if [ -L "$old" ]; then exit 1; fi ;;
    '') if [ -e "$entry" ]; then echo "$entry already exists" >&2; exit 1; fi ;;
    *) echo "$entry belongs to another program" >&2; exit 1 ;;
esac
chmod 700 akars
ln -s "$PWD/run-profile.sh" next
mv -f next "$entry"
trap - EXIT
if [ -n "$previous" ] && [ -d "$old" ]; then
    # The launcher holds this directory during its countdown and foreground run.
    if mkdir "$old/in-use" 2>/dev/null; then
        /bin/busybox rm -f "$previous" "$old/akars" "$old/__CONFIG__" "$old/p2-fallback.toml"
        /bin/busybox rmdir "$old/in-use" "$old" || true
    fi
fi
'@
$publish = $publish.Replace('__DIR__', $remote).Replace('__ID__', $id).Replace('__CONFIG__', $config)
Invoke-AkarsTransfer ssh.exe ($ssh + $publish.Replace("`r", ''))
$count = if ($id -eq 'p0') { 1 } else { 2 }
Write-Host "$Version 上传完成，未启动运动。重启小车后请重新上传。" -ForegroundColor Green
Write-Host "在小车 Xshell 手动运行    sh /tmp/$id.sh $count"
if ($id -ne 'p0') { Write-Host '最后一个数字是投放次数，可填 1 到 10。' }
if ($id -eq 'p3') { Write-Host 'P2 回退运行方式         sh /tmp/p3.sh p2 2' }
