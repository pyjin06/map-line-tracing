param(
    [Parameter(Mandatory = $true)]
    [string]$Port,
    [string]$Path = ("race-{0:yyyyMMdd-HHmmss}.txt" -f (Get-Date)),
    [switch]$WaitForRun
)

$ErrorActionPreference = 'Stop'
$serial = [IO.Ports.SerialPort]::new($Port, 115200, 'None', 8, 'One')
$serial.DtrEnable = $false
$serial.RtsEnable = $false
$serial.WriteTimeout = 1000
$buffer = [Text.StringBuilder]::new()
$waitMs = if ($WaitForRun) { 60000 } else { 10000 }
$capture = $null
try {
    try {
        $serial.Open()
    } catch {
        $available = [IO.Ports.SerialPort]::GetPortNames() -join ', '
        throw "Could not open $Port. Available ports: $available. $($_.Exception.Message)"
    }
    $clock = [Diagnostics.Stopwatch]::StartNew()
    $nextRequest = 250
    $lastByte = 0
    $receiving = $false
    while (!$capture) {
        $chunk = $serial.ReadExisting()
        $ms = $clock.ElapsedMilliseconds
        if ($chunk.Length) {
            $lastByte = $ms
            $null = $buffer.Append($chunk)
            $response = $buffer.ToString()
            $start = $response.LastIndexOf('# RACE_TRACE v1 ', [StringComparison]::Ordinal)
            if ($start -ge 0) {
                $receiving = $true
                $frame = $response.Substring($start)
                $end = [regex]::Match($frame, '(?m)^# END\r?\n')
                if ($end.Success) {
                    $capture = $frame.Substring(0, $end.Index + $end.Length)
                    break
                }
            } elseif ($response -match '(?m)^# NO_RUN\r?\n') {
                if (!$WaitForRun) {
                    throw "$Port answered NO_RUN. Finish a new run and leave the controller powered."
                }
                $null = $buffer.Clear()
            }
        }
        if ($receiving) {
            if ($ms - $lastByte -ge 5000) {
                throw "$Port started sending a trace, but the transfer stopped before # END. Retry before resetting the controller."
            }
        } else {
            if ($ms -ge $waitMs) {
                throw "No saved trace received on $Port. Confirm the car finished, or hold KEY3 until the LED stays white, and retry with power on."
            }
            if ($ms -ge $nextRequest) {
                $serial.Write('d')
                $nextRequest = $ms + 1000
            }
        }
        Start-Sleep -Milliseconds 40
    }
} finally {
    $serial.Dispose()
}

$outputPath = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Path)
if ([IO.File]::Exists($outputPath)) {
    $directory = [IO.Path]::GetDirectoryName($outputPath)
    $name = [IO.Path]::GetFileNameWithoutExtension($outputPath)
    $ext = [IO.Path]::GetExtension($outputPath)
    $outputPath = Join-Path $directory ("{0}-{1:HHmmssfff}{2}" -f $name, (Get-Date), $ext)
}
$output = [IO.File]::Open($outputPath, 'CreateNew')
try {
    $bytes = [Text.Encoding]::ASCII.GetBytes($capture)
    $output.Write($bytes, 0, $bytes.Length)
} finally {
    $output.Dispose()
}
Write-Output $outputPath
