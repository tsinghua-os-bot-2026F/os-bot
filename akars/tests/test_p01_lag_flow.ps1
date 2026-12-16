$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
. (Join-Path $PSScriptRoot '../scripts/p01-lag-flow.ps1')

function Test-LagDialog {
    param(
        [string[]]$Answers,
        [string]$Expected,
        [int]$StaticFailures = 0,
        [string[]]$Drift = @(),
        [string]$Failure = '',
        [switch]$Apply,
        [switch]$Complete
    )
    $replies = [Collections.Generic.Queue[string]]::new($Answers)
    $events = [Collections.Generic.List[string]]::new()
    $checks = [Collections.Generic.List[string]]::new()
    function Read-Host {
        param([string]$Prompt)
        if ($replies.Count -eq 0) { throw "Unexpected prompt $Prompt" }
        $response = $replies.Dequeue()
        $events.Add("ask-$response")
        return $response
    }
    function Start-Sleep {
        param([int]$Seconds)
        if ($Seconds -ne 10) { throw 'Unexpected delay' }
        $events.Add('countdown')
    }
    function Invoke-LagCapture {
        param([string]$Mode)
        $events.Add($Mode)
        if ($Mode -eq $Failure) { throw "capture failure $Mode" }
        if ($Mode -ne 'lag-link') { return (Join-Path $PSScriptRoot $Mode) }
    }
    function Invoke-LagSolver {
        param([string]$Step, [string[]]$Paths)
        $events.Add("$Step-$($Paths.Count)")
        if ($Step -eq 'static') {
            $checks.Add($Paths[0])
            return $checks.Count -gt $StaticFailures
        }
        $names = @($Paths | ForEach-Object { Split-Path -Leaf $_ })
        if ($names -join ',' -ne (@('lag-left','lag-right','lag-verify')[0..($names.Count - 1)] -join ',')) {
            throw "Incorrect training order $names"
        }
        return ($Step -ne $Failure)
    }
    function Select-String {
        param([string]$LiteralPath, [string]$Pattern, [switch]$Quiet)
        return $Drift -contains (Split-Path -Leaf (Split-Path -Parent $LiteralPath))
    }
    $result = $false
    $caught = $false
    try {
        $result = Invoke-LagSequence -UpdateProfiles:$Apply 6>$null 3>$null
    } catch {
        if (!$Failure -or ($_.Exception.Message -notmatch '^(capture failure|标定记录|三轮验证)')) { throw }
        $caught = $true
    }
    if (($events -join ' ') -ne $Expected -or $result -isnot [bool] -or $result -ne $Complete.IsPresent -or
        $caught -ne [bool]$Failure -or $replies.Count -ne 0) {
        throw "Unexpected flow $events, result $result, error $caught"
    }
}

$p0 = 'ask-OK lag-link observe-p0 static-1'
$p1 = 'ask-OK lag-link observe-p1 static-1'
$left = "$p0 ask-GO countdown lag-left train-1"
$right = "$p0 ask-GO countdown lag-right train-2"
$verify = "$p1 ask-GO countdown lag-verify"
$all = @('OK','GO','OK','GO','OK','GO')
Test-LagDialog -Answers 'Q' -Expected 'ask-Q'
Test-LagDialog -Answers 'OK','Q' -Expected "$p0 ask-Q"
Test-LagDialog -Answers 'OK','GO','Q' -Expected "$left ask-Q"
Test-LagDialog -Answers 'OK','OK','R','OK','Q' -StaticFailures 1 -Expected "$p0 $p0 ask-R $p0 ask-Q"
Test-LagDialog -Answers 'OK','GO' -Failure lag-left -Expected "$p0 ask-GO countdown lag-left"
Test-LagDialog -Answers 'OK','GO' -Failure train -Expected $left
Test-LagDialog -Answers $all -Complete -Expected "$left $right $verify verify-3"
Test-LagDialog -Answers $all -Failure verify -Expected "$left $right $verify verify-3"
Test-LagDialog -Answers ($all + 'Q') -Drift lag-verify -Apply -Expected "$left $right $verify ask-Q"
Test-LagDialog -Answers ($all + 'OK') -Drift lag-left,lag-right,lag-verify -Apply -Complete -Expected "$left $right $verify $p1 apply-3"
Write-Output '10 interactive calibration checks passed without hardware.'
