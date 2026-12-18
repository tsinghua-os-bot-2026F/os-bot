[CmdletBinding()]
param([string]$PackagePath = (Join-Path $PSScriptRoot '../target/round6/p0-p1'))

$ErrorActionPreference = 'Stop'
if ($PSVersionTable.PSVersion.Major -lt 7) { throw 'Use PowerShell 7 or newer.' }
. (Join-Path $PSScriptRoot 'p01-wired.ps1')
$sshConfig = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../../card-tools/wired/ssh_config')).Path
$package = (Resolve-Path -LiteralPath $PackagePath).Path
$settings = @('-o', 'ConnectTimeout=6', '-o', 'BatchMode=yes', '-F', $sshConfig)
$files = @('akars', 'route_bench', 'map_frames', '06-p0.toml', '07-p1.toml', '08-p2.toml', 'p01-field.sh', 'SHA256SUMS')
$paths = foreach ($name in $files) { (Resolve-Path -LiteralPath (Join-Path $package $name)).Path }
$digest = (Get-FileHash -LiteralPath (Join-Path $package 'SHA256SUMS')).Hash.ToLowerInvariant()
$remote = Invoke-AkarsTransfer ssh.exe (@('-T') + $settings + @('aka00-wired', 'umask 077; mktemp -d /tmp/akars-p01-XXXXXX'))
if ($remote -isnot [string] -or $remote -cnotmatch '^/tmp/akars-p01-[a-zA-Z0-9]{6}$') {
    throw 'Cannot create an isolated directory on aka00-wired.'
}
Write-Host "Staging in $remote"
Invoke-AkarsTransfer scp.exe (@('-O') + $settings + $paths + "aka00-wired:${remote}/") -TimeoutSeconds 60 | Out-Host
Invoke-AkarsTransfer ssh.exe (@('-T') + $settings + @('aka00-wired', "set -e; cd $remote; echo '$digest  SHA256SUMS' | sha256sum -c -; chmod 700 akars route_bench map_frames; sh p01-field.sh check")) | Out-Host
Write-Output $remote
