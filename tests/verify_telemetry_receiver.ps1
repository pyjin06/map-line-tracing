param([string]$Fixture)
. (Join-Path $PSScriptRoot '../tools/Receive-FieldTelemetry.ps1') -AsLibrary

$packets = Get-Content -Raw -LiteralPath $Fixture | ConvertFrom-Json
$frames = @{ PING = $packets.P; STATUS = $packets.S }
foreach ($property in $packets.PSObject.Properties) {
    if ($property.Name.StartsWith('READ ')) { $frames[$property.Name] = $property.Value }
}

function Mock-Link($Frames) {
    $fake = [pscustomobject]@{ Frames = $Frames; Pending = ''; Disconnect = ''; Corrupt = $true }
    $fake | Add-Member ScriptMethod Write {
        param($text)
        $command = $text.Trim()
        if ($command -eq $this.Disconnect) { throw 'USB removed' }
        $line = $this.Frames[$command]
        $this.Pending = "`n$line`n"
        if ($this.Corrupt) {
            $bad = $line.Substring(0, $line.Length - 1) + $(if ($line.EndsWith('0')) { '1' } else { '0' })
            $this.Pending = "`nT37 P 00`n$bad`n" + $this.Pending
            $this.Corrupt = $false
        }
    }
    $fake | Add-Member ScriptMethod ReadExisting {
        $size = [Math]::Min(90,$this.Pending.Length)
        $chunk = $this.Pending.Substring(0,$size)
        $this.Pending = $this.Pending.Substring($size)
        return $chunk
    }
    return $fake
}

$link = Mock-Link $frames
$ping = Read-Identity (Invoke-T37 $link 'PING' 'P').Data
$status = Read-Status (Invoke-T37 $link 'STATUS' 'S').Data
if ($ping.Device -ne $status.Device -or $status.Mode -ne 128) { throw 'Wrong device or meter mode.' }
$bytes = [IO.MemoryStream]::new()
try {
    Receive-Chunk $link $status $bytes
    $link.Disconnect = 'READ 1 12'
    $paused = $false
    try { Receive-Chunk $link $status $bytes }
    catch { $paused = $_.Exception.Message -match 'paused at row 12' }
    if (!$paused -or $bytes.Length -ne 288) { throw 'Disconnect lost the verified chunk cursor.' }
    $link = Mock-Link $frames
    while ($bytes.Length -lt 24 * ($status.Samples + $status.Events)) { Receive-Chunk $link $status $bytes }
    $folder = Join-Path (Split-Path -Parent $Fixture) ('saved-' + [Guid]::NewGuid().ToString('N'))
    $null = [IO.Directory]::CreateDirectory($folder)
    $one = Save-T37 $status $bytes $folder
    $two = Save-T37 $status $bytes $folder
    $rows = Import-Csv -LiteralPath $one
    if ($one -ne $two -or $rows.Count -ne ($status.Samples + $status.Events) -or
        @($rows | Where-Object stop_reason -EQ 'METER_DONE').Count -lt 1 -or
        @($rows | Where-Object applied_left -EQ '200').Count -lt 1) { throw 'CSV data or duplicate check failed.' }
    Write-Host 'PC receiver passed CRC recovery, changed handle, cursor resume and CSV deduplication.'
} finally {
    $bytes.Dispose()
}
