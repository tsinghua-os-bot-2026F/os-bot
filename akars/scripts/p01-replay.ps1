[CmdletBinding()]
param([string]$OutputFile)

$ErrorActionPreference = 'Stop'
if ($PSVersionTable.PSVersion.Major -lt 7) { throw 'Use PowerShell 7 or newer.' }
. (Join-Path $PSScriptRoot 'p01-wired.ps1')
$sshConfig = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../../card-tools/wired/ssh_config')).Path
$package = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../target/round6/p0-p1/replay')).Path
if ($OutputFile -and (Test-Path -LiteralPath $OutputFile)) { throw "Preserving existing $OutputFile" }
$settings = @('-o', 'ConnectTimeout=6', '-o', 'BatchMode=yes', '-F', $sshConfig)
$sshArgs = @('-nT') + $settings + 'aka00-wired'
$manifest = Join-Path $package 'SHA256SUMS'
$hash = (Get-FileHash -LiteralPath $manifest).Hash.ToLowerInvariant()
$remote = Invoke-AkarsTransfer ssh.exe ($sshArgs + 'umask 077; mktemp -d /tmp/p01-replay-XXXXXX')
if ($remote -cnotmatch '^/tmp/p01-replay-[A-Za-z0-9]{6}\z') { throw 'Unexpected replay directory' }
Write-Host "Uploading offline replay to $remote"
$paths = foreach ($name in 'SHA256SUMS', 'akars', 'docs') { Join-Path $package $name }
Invoke-AkarsTransfer scp.exe (@('-O', '-r') + $settings + $paths + "aka00-wired:${remote}/") -TimeoutSeconds 75 | Out-Host
$script = @"
set -e
cd $remote
echo '$hash  SHA256SUMS' | sha256sum -c -
sha256sum -c SHA256SUMS
cd akars
chmod 700 test-p0 test-r6 test-images
./test-p0 p0_ p1_field_limit lag_cal::tests race_trace::tests --test-threads=1
./test-r6 --test-threads=1
./test-images --test-threads=1
"@
$results = Invoke-AkarsTransfer ssh.exe ($sshArgs + $script.Replace("`r", '')) -TimeoutSeconds 60
$summary = @($results | Select-String '^test result: ok\. [1-9][0-9]* passed; 0 failed;')
if ($summary.Count -ne 3) { throw 'Incomplete test results' }
if ($OutputFile) {
    $stream = [IO.File]::Open($OutputFile, [IO.FileMode]::CreateNew, [IO.FileAccess]::Write)
    try { $stream.Write([Text.Encoding]::UTF8.GetBytes(($results -join "`n") + "`n")) }
    finally { $stream.Dispose() }
}
$summary | ForEach-Object { $_.Line }
