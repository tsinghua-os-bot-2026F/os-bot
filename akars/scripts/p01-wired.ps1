function Invoke-AkarsTransfer {
    param(
        [Parameter(Mandatory)] [ValidateSet('ssh.exe', 'scp.exe')] [string]$Program,
        [Parameter(Mandatory)] [string[]]$Arguments,
        [string]$OutputFile,
        [ValidateRange(1, 300)] [int]$TimeoutSeconds = 30
    )
    $command = [System.Diagnostics.ProcessStartInfo]::new()
    $command.FileName = (Get-Command $Program -CommandType Application | Select-Object -First 1).Source
    $command.UseShellExecute = $false
    $command.CreateNoWindow = $true
    $command.RedirectStandardOutput = $true
    $command.StandardOutputEncoding = [Text.Encoding]::UTF8
    foreach ($argument in $Arguments) { $command.ArgumentList.Add($argument) }
    $client = [System.Diagnostics.Process]::new()
    $client.StartInfo = $command
    $stream = $null
    try {
        if ($OutputFile) { $stream = [IO.File]::Open($OutputFile, [IO.FileMode]::CreateNew, [IO.FileAccess]::Write) }
        if (!$client.Start()) { throw "Cannot start $Program" }
        if ($stream) { $read = $client.StandardOutput.BaseStream.CopyToAsync($stream) }
        else { $read = $client.StandardOutput.ReadToEndAsync() }
        if (!$client.WaitForExit($TimeoutSeconds * 1000)) {
            $client.Kill($true)
            throw "$Program exceeded $TimeoutSeconds seconds. Local transfer stopped. Check the board before retrying."
        }
        if ($client.ExitCode -ne 0) { throw "$Program exited with code $($client.ExitCode)" }
        if (!$read.Wait(3000)) { throw "Incomplete output from $Program" }
        if (!$stream) { $read.Result.TrimEnd("`r", "`n") -split '\r?\n' }
    } finally {
        if ($stream) { $stream.Dispose() }
        $client.Dispose()
    }
}
