[CmdletBinding()]
param(
    [Parameter(Mandatory)]
    [ValidatePattern('^/tmp/akars-field-[A-Za-z0-9]{6}\z')]
    [string]$Remote,
    [string]$OutputRoot = (Join-Path $PSScriptRoot '../calibration/field-data'),
    [switch]$AllowPartial
)

$ErrorActionPreference = 'Stop'
if ($PSVersionTable.PSVersion.Major -lt 7) { throw 'Use PowerShell 7 or newer.' }
. (Join-Path $PSScriptRoot 'p01-wired.ps1')
$sshConfig = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../../card-tools/wired/ssh_config')).Path
$settings = @('-T', '-o', 'ConnectTimeout=6', '-o', 'BatchMode=yes', '-F', $sshConfig, 'aka00-wired')
$files = 'sha256sum profile.toml run.log; for name in map.csv samples.csv control.csv scene-*.jpg; do if test -f "$name" && ! test -L "$name"; then sha256sum "$name"; fi; done'
$manifest = @(Invoke-AkarsTransfer ssh.exe ($settings + "set -e; cd $Remote; $files"))
$names = @($manifest | ForEach-Object { $_ -creplace '^[a-f0-9]{64}  ', '' })
$imagePattern = 'scene-[0-9]+-(?:scan|acquire|confirm|stage|preclose|close_start|lowered|closing|cancel|stop|lift|miss|abort|reacquire|drop|blocked|unverified)\.jpg'
$images = @($names | Where-Object { $_ -cmatch "^$imagePattern\z" })
if ($names.Count -lt 2 -or $names[0] -cne 'profile.toml' -or $names[1] -cne 'run.log' -or
    $images.Count -gt 64 -or $names.Count -gt (4 + $images.Count) -or ($names -contains 'samples.csv' -and $names -contains 'control.csv')) {
    throw 'Unexpected field log manifest.'
}
if (($manifest.Count - $images.Count) -ne 4) {
    if (!$AllowPartial) { throw 'Missing field data. Use -AllowPartial only to diagnose failed runs.' }
    Write-Warning '本轮缺少部分 CSV，仅取回已有文件排查错误。请勿使用本轮数据标定。'
}
$folder = Join-Path $OutputRoot (Split-Path -Leaf $Remote)
if (Test-Path -LiteralPath $folder) { throw "Already exists, preserving $folder" }
$destination = New-Item -ItemType Directory -Path $folder
foreach ($entry in $manifest) {
    if ($entry -cnotmatch "^([a-f0-9]{64})  (profile\.toml|run\.log|map\.csv|samples\.csv|control\.csv|$imagePattern)\z") {
        throw 'Unexpected field log manifest.'
    }
    $expected = $Matches[1]
    $name = $Matches[2]
    $local = Join-Path $destination.FullName $name
    Invoke-AkarsTransfer ssh.exe ($settings + "cat $Remote/$name") -OutputFile $local
    if ((Get-FileHash -LiteralPath $local).Hash -ne $expected) {
        throw "Incomplete copy of $name. Check the original on the robot and retry with a new OutputRoot."
    }
}
Write-Output $destination.FullName
