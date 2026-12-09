[CmdletBinding(DefaultParameterSetName = 'Single')]
param(
    [Parameter(Mandatory = $true, ParameterSetName = 'Single')]
    [string]$Port,
    [Parameter(ParameterSetName = 'Single')]
    [string]$Path = ("race-{0:yyyyMMdd-HHmmss}.txt" -f (Get-Date)),
    [Parameter(ParameterSetName = 'Single')]
    [switch]$WaitForRun,
    [Parameter(Mandatory = $true, ParameterSetName = 'Auto')]
    [switch]$Auto,
    [Parameter(ParameterSetName = 'Auto')]
    [string]$OutputDirectory
)

$ErrorActionPreference = 'Stop'

function Open-TracePort([string]$Name) {
    $serial = [IO.Ports.SerialPort]::new($Name, 115200, 'None', 8, 'One')
    $serial.DtrEnable = $false
    $serial.RtsEnable = $false
    $serial.WriteTimeout = 1000
    try {
        $serial.Open()
        return $serial
    } catch {
        $serial.Dispose()
        throw
    }
}

function Read-Trace($Serial, [int]$WaitMs, [switch]$WaitUntilRun) {
    $buffer = [Text.StringBuilder]::new()
    $clock = [Diagnostics.Stopwatch]::StartNew()
    $nextRequest = 250
    $lastByte = 0
    $receiving = $false
    while ($true) {
        $chunk = $Serial.ReadExisting()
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
                    return @{
                        Status = 'Complete'
                        Capture = $frame.Substring(0, $end.Index + $end.Length)
                    }
                }
            } elseif ($response -match '(?m)^# NO_RUN\r?\n') {
                if (!$WaitUntilRun) { return @{Status = 'NoRun'} }
                $null = $buffer.Clear()
            }
        }
        if ($receiving) {
            if ($ms - $lastByte -ge 5000) { return @{Status = 'Incomplete'} }
        } else {
            if ($ms -ge $WaitMs) { return @{Status = 'Timeout'} }
            if ($ms -ge $nextRequest) {
                $Serial.Write('d')
                $nextRequest = $ms + 1000
            }
        }
        Start-Sleep -Milliseconds 40
    }
}

function Write-Trace([string]$Capture, [string]$Destination) {
    $outputPath = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Destination)
    if ([IO.File]::Exists($outputPath)) {
        $directory = [IO.Path]::GetDirectoryName($outputPath)
        $name = [IO.Path]::GetFileNameWithoutExtension($outputPath)
        $ext = [IO.Path]::GetExtension($outputPath)
        $outputPath = Join-Path $directory ("{0}-{1:HHmmssfff}{2}" -f $name, (Get-Date), $ext)
    }
    $output = [IO.File]::Open($outputPath, 'CreateNew')
    try {
        $bytes = [Text.Encoding]::ASCII.GetBytes($Capture)
        $output.Write($bytes, 0, $bytes.Length)
    } finally {
        $output.Dispose()
    }
    return $outputPath
}

function Find-Ch340Ports {
    $live = [IO.Ports.SerialPort]::GetPortNames()
    $devices = (pnputil /enum-devices /connected /class Ports) -join "`n"
    foreach ($hit in [regex]::Matches($devices, 'CH340[^\r\n]*\((COM\d+)\)', 'IgnoreCase')) {
        $name = $hit.Groups[1].Value
        if ($live -contains $name) { $name }
    }
}

function Watch-Traces([string]$Directory) {
    $destination = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Directory)
    $null = [IO.Directory]::CreateDirectory($destination)
    Write-Host "Race logs: $destination"
    Write-Host "Leave this window open for logging. Close it before using CubeProgrammer."
    $serial = $null
    $lastCapture = $null
    $lastStatus = ''
    try {
        while ($true) {
            if ($serial -and [IO.Ports.SerialPort]::GetPortNames() -notcontains $serial.PortName) {
                $serial.Dispose()
                $serial = $null
            }

            if (!$serial) {
                $ports = @(Find-Ch340Ports)
                $status = 'Waiting for the car USB cable.'
                if ($ports.Count -eq 1) {
                    $name = $ports[0]
                    try {
                        $serial = Open-TracePort $name
                        $status = "Connected on ${name}. Waiting for a stopped run."
                    } catch {
                        $status = "Unable to open ${name}. Close CubeProgrammer or any serial terminal using it."
                    }
                } elseif ($ports.Count -gt 1) {
                    $status = 'More than one CH340 is connected. Leave the car adapter connected.'
                }
                if ($status -ne $lastStatus) {
                    Write-Host $status
                    $lastStatus = $status
                }
                if (!$serial) {
                    Start-Sleep -Milliseconds 1000
                    continue
                }
            }

            try {
                $result = Read-Trace $serial -WaitMs 3500
            } catch {
                $serial.Dispose()
                $serial = $null
                $lastStatus = ''
                Start-Sleep -Milliseconds 750
                continue
            }

            if ($result.Status -eq 'Complete' -and $result.Capture -cne $lastCapture) {
                $mode = [regex]::Match($result.Capture, '^# RACE_TRACE v1 mode=([a-zA-Z0-9_-]+)').Groups[1].Value
                if (!$mode) { $mode = 'run' }
                $name = "{0:yyyyMMdd-HHmmss}-{1}.txt" -f (Get-Date), $mode
                $saved = Write-Trace $result.Capture (Join-Path $destination $name)
                Write-Host "Saved: $saved"
                $lastCapture = $result.Capture
            }
            Start-Sleep -Milliseconds 1800
        }
    } finally {
        if ($serial) { $serial.Dispose() }
    }
}

if ($Auto) {
    if (!$OutputDirectory) {
        $OutputDirectory = Join-Path $PSScriptRoot '..\..\..\race-logs'
    }
    Watch-Traces $OutputDirectory
    return
}

try {
    $serial = Open-TracePort $Port
} catch {
    $available = [IO.Ports.SerialPort]::GetPortNames() -join ', '
    throw "Could not open $Port. Available ports: $available. $($_.Exception.Message)"
}
try {
    $waitMs = if ($WaitForRun) { 60000 } else { 10000 }
    $result = Read-Trace $serial -WaitMs $waitMs -WaitUntilRun:$WaitForRun
} finally {
    $serial.Dispose()
}
switch ($result.Status) {
    'Complete' { Write-Trace $result.Capture $Path }
    'NoRun' { throw "$Port answered NO_RUN. Finish a new run and leave the controller powered." }
    'Incomplete' { throw "$Port stopped sending before # END. Retry before resetting the controller." }
    'Timeout' { throw "No saved trace received on $Port. Finish the run, or hold KEY3 until the LED stays white." }
}
