param(
    [Parameter(Mandatory = $true)]
    [string]$Port,
    [string]$Path = ("race-{0:yyyyMMdd-HHmmss}.txt" -f (Get-Date))
)

$ErrorActionPreference = 'Stop'
$serial = [IO.Ports.SerialPort]::new($Port, 115200, 'None', 8, 'One')
$serial.ReadTimeout = 5000
$serial.WriteTimeout = 1000
$serial.NewLine = [string][char]10
$writer = $null
try {
    $serial.Open()
    $serial.DiscardInBuffer()
    $serial.Write('d')
    $header = $serial.ReadLine().TrimEnd([char]13)
    if ($header -eq '# NO_RUN') {
        throw 'No saved run. Drive once, then read it before resetting.'
    }
    if (!$header.StartsWith('# RACE_TRACE v1 ')) {
        throw 'Unexpected serial response. Check the COM port and the branch flashed on the car.'
    }
    $outputPath = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Path)
    $output = [IO.File]::Open($outputPath, 'CreateNew')
    $writer = [IO.StreamWriter]::new($output)
    $writer.WriteLine($header)
    do {
        $line = $serial.ReadLine().TrimEnd([char]13)
        $writer.WriteLine($line)
    } until ($line -eq '# END')
    Write-Output $outputPath
} finally {
    if ($writer) { $writer.Dispose() }
    $serial.Dispose()
}
