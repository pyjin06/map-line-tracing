[CmdletBinding()]
param(
    [string]$CliPath,
    [string]$ProbeSerial,
    [string]$OutputDirectory
)

$ErrorActionPreference = 'Stop'
if (!$OutputDirectory) { $OutputDirectory = Join-Path $PSScriptRoot '..\..\race-logs37' }
$destination = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputDirectory)
. (Join-Path $PSScriptRoot 'Receive-FieldTelemetry.ps1') -AsLibrary

try {
    $python = Get-Command python.exe -CommandType Application -All -ErrorAction SilentlyContinue |
        Where-Object { $_.Source -notlike '*\Microsoft\WindowsApps\*' } | Select-Object -First 1
    $arguments = @()
    if (!$python) {
        $python = Get-Command py.exe -CommandType Application -ErrorAction SilentlyContinue
        if ($python) { $arguments += '-3' }
    }
    if (!$python) { throw 'Python 3.10 or later is required. No Python packages are needed.' }
    $arguments += Join-Path $PSScriptRoot 'stlink_telemetry.py'
    if ($CliPath) { $arguments += @('--cli', $CliPath) }
    if ($ProbeSerial) { $arguments += @('--probe', $ProbeSerial) }
    $capture = $null
    & $python.Source @arguments | ForEach-Object {
        $event = ConvertFrom-Json -InputObject $_
        if ($event.status) { Write-Host $event.status }
        if ($event.error) { Write-Host $event.error }
        if ($event.info) { $capture = $event }
    }
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    if (!$capture) { throw 'No validated RAM snapshot received.' }
    $null = [IO.Directory]::CreateDirectory($destination)
    $bytes = [IO.MemoryStream]::new([Convert]::FromBase64String($capture.payload))
    try {
        $file = Save-T37 $capture.info $bytes $destination
        Write-Host "CSV saved or already present: $file"
        Write-Host "Dropped samples/events: $($capture.info.SampleDrops)/$($capture.info.EventDrops)."
    } finally {
        $bytes.Dispose()
    }
} catch {
    Write-Host $_.Exception.Message
    exit 1
}
