[CmdletBinding()]
param(
    [string]$Port,
    [string]$OutputDirectory,
    [switch]$AsLibrary
)

$ErrorActionPreference = 'Stop'

Add-Type -TypeDefinition @'
using System;
public static class FieldFrame37 {
    public static byte[] Decode(string kind, string hex, string hash) {
        if ((hex.Length & 1) != 0) return null;
        byte[] data = new byte[hex.Length / 2];
        uint crc = Update(0xffffffffu, (byte)kind[0]);
        for (int i = 0; i < data.Length; ++i) {
            data[i] = Convert.ToByte(hex.Substring(2 * i, 2), 16);
            crc = Update(crc, data[i]);
        }
        return (crc ^ 0xffffffffu) == Convert.ToUInt32(hash, 16) ? data : null;
    }
    private static uint Update(uint crc, byte data) {
        crc ^= data;
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1u) == 0 ? 0u : 0xedb88320u);
        return crc;
    }
}
'@

function Open-Port($Name) {
    $link = [IO.Ports.SerialPort]::new($Name, 115200, 'None', 8, 'One')
    $link.DtrEnable = $false
    $link.RtsEnable = $false
    $link.Handshake = 'None'
    $link.WriteTimeout = 400
    try { $link.Open(); return $link }
    catch { $link.Dispose(); throw }
}

function Invoke-T37($Link, [string]$Command, [string]$Kind, [int]$Timeout = 750) {
    $Link.Write("`n$Command`n")
    $clock = [Diagnostics.Stopwatch]::StartNew()
    $buffer = ''
    $bad = $false
    while ($clock.ElapsedMilliseconds -lt $Timeout) {
        $buffer += $Link.ReadExisting()
        while (($end = $buffer.IndexOf("`n")) -ge 0) {
            $line = $buffer.Substring(0, $end).TrimEnd("`r")
            $buffer = $buffer.Substring($end + 1)
            if ($line -cmatch '^T37 ([PSDE]) ([0-9a-f]{2,600}) ([0-9a-f]{8})$') {
                $type = $Matches[1]
                $data = [FieldFrame37]::Decode($type, $Matches[2], $Matches[3])
                if ($null -eq $data) { $bad = $true; continue }
                if ($type -ceq $Kind -or ($Kind -ceq 'D' -and $type -ceq 'E')) {
                    return @{ Kind = $type; Data = $data }
                }
            } elseif ($line.StartsWith('T37 ')) { $bad = $true }
        }
        if ($buffer.Length -gt 1500) { $buffer = ''; $bad = $true }
        Start-Sleep -Milliseconds 8
    }
    if ($bad) { throw 'Invalid or partial T37 frame. The same data can be requested again.' }
    throw 'No T37 response. Check the firmware, board power or BOOT setting. Replies pause during driving.'
}

function Read-Identity([byte[]]$Data) {
    if ($Data.Length -lt 24) { throw 'Invalid T37 identity length.' }
    return @{
        Device = ([BitConverter]::ToString($Data, 0, 12)).Replace('-', '').ToLowerInvariant()
        Boot = [BitConverter]::ToUInt32($Data, 12)
        Uptime = [BitConverter]::ToUInt32($Data, 16)
        Reset = ('0x{0:X8}' -f [BitConverter]::ToUInt32($Data, 20))
    }
}

function Read-Status([byte[]]$Data) {
    if ($Data.Length -ne 68) { throw 'Invalid T37 STATUS length.' }
    $state = Read-Identity $Data
    $state.Run = [BitConverter]::ToUInt32($Data, 24)
    $state.Duration = [BitConverter]::ToUInt32($Data, 28)
    $state.Samples = [BitConverter]::ToUInt16($Data, 32)
    $state.Events = [BitConverter]::ToUInt16($Data, 34)
    $state.SampleDrops = [BitConverter]::ToUInt32($Data, 36)
    $state.EventDrops = [BitConverter]::ToUInt32($Data, 40)
    $state.Mode = $Data[44]
    $state.Stop = $Data[45]
    $state.Running = $Data[46]
    $state.Period = $Data[47]
    $state.PeakCycles = [BitConverter]::ToUInt32($Data, 64)
    $state.Errors = (48..60 | Where-Object { $_ % 4 -eq 0 } | ForEach-Object { [BitConverter]::ToUInt32($Data, $_) }) -join '/'
    if ($state.Samples -gt 1900 -or $state.Events -gt 320 -or $state.Period -ne 10) { throw 'Invalid T37 STATUS limits.' }
    $state.Key = "$($state.Device):$($state.Boot):$($state.Run):$($state.Duration):$($state.Samples):$($state.Events):$($state.Mode):$($state.Stop)"
    return $state
}

function Receive-Chunk($Link, $Info, [IO.MemoryStream]$Bytes) {
    $offset = [int]($Bytes.Length / 24)
    $remaining = $Info.Samples + $Info.Events - $offset
    $reason = ''
    for ($try = 0; $try -lt 3; ++$try) {
        try {
            $response = Invoke-T37 $Link "READ $($Info.Run) $offset" 'D'
            if ($response.Kind -ceq 'E') { throw "Stored run unavailable (device error $($response.Data[0]))." }
            $data = $response.Data
            if ($data.Length -ne (12 + 24 * [Math]::Min($remaining, 12)) -or
                [BitConverter]::ToUInt32($data, 0) -ne $Info.Boot -or
                [BitConverter]::ToUInt32($data, 4) -ne $Info.Run -or
                [BitConverter]::ToUInt32($data, 8) -ne $offset) {
                throw "Wrong boot, run, offset or length at row $offset."
            }
            $Bytes.Write($data, 12, $data.Length - 12)
            return
        } catch { $reason = $_.Exception.Message }
    }
    throw "Transfer paused at row $offset. $reason"
}

function Save-T37($Info, [IO.MemoryStream]$Bytes, [string]$Directory) {
    $payload = $Bytes.ToArray()
    if ($payload.Length -ne 24 * ($Info.Samples + $Info.Events)) { throw 'Incomplete transfer.' }
    $digest = [Security.Cryptography.SHA256]::Create()
    try { $hash = ([BitConverter]::ToString($digest.ComputeHash($payload))).Replace('-', '').ToLowerInvariant() }
    finally { $digest.Dispose() }
    $path = Join-Path $Directory "$($Info.Device)-$($Info.Boot)-$($Info.Run)-$hash.csv"
    if ([IO.File]::Exists($path)) { return $path }
    $modes = @('BC300','BC399','TREND','MAP-U','ADAPTIVE','AC','ABC','ENC','U-TURN','ENC-L')
    $meters = @('PWM200','PWM300','PWM399','ARC_LEFT','ARC_RIGHT')
    $stops = @('','FINISH_CALL','TIMER_STOP','METER_DONE','METER_ABORT')
    $modeName = if ($Info.Mode -lt $modes.Length) { $modes[$Info.Mode] }
        elseif ($Info.Mode -ge 128 -and $Info.Mode -lt 128+$meters.Length) { $meters[$Info.Mode-128] }
        else { [string]$Info.Mode }
    $rows = [Collections.Generic.List[string]]::new()
    $rows.Add('ms,kind,mode,ir,req_left,req_right,applied_left,applied_right,tim2,tim3,tim4,tim5,stage,action,encoder_intervened,finish_called,flags,stop_reason,boot_id,run_id,uptime_ms,reset_flags,sample_drops,event_drops,peak_cycles')
    for ($row = 0; $row -lt $payload.Length / 24; ++$row) {
        $i = $row * 24
        $kind = if ($row -lt $Info.Samples) { 'sample' } else { 'event' }
        $flags = $payload[$i+23]
        $stop = if ($flags -band 4) { $stops[$Info.Stop] } else { '' }
        $rows.Add((@(
            [BitConverter]::ToUInt32($payload, $i), $kind, $modeName, $payload[$i+20],
            [BitConverter]::ToInt16($payload, $i+4), [BitConverter]::ToInt16($payload, $i+6),
            [BitConverter]::ToInt16($payload, $i+8), [BitConverter]::ToInt16($payload, $i+10),
            [BitConverter]::ToUInt16($payload, $i+12), [BitConverter]::ToUInt16($payload, $i+14),
            [BitConverter]::ToUInt16($payload, $i+16), [BitConverter]::ToUInt16($payload, $i+18),
            $payload[$i+21], $payload[$i+22], [int][bool]($flags -band 8), [int][bool]($flags -band 2),
            # uptime_ms is retained in the schema. It was sampled at download,
            # so putting it in a row would change the CSV for the same run.
            $flags, $stop, $Info.Boot, $Info.Run, '', $Info.Reset,
            $Info.SampleDrops, $Info.EventDrops, $Info.PeakCycles
        ) -join ','))
    }
    $temp = "$path.$([Guid]::NewGuid().ToString('N')).tmp"
    try {
        [IO.File]::WriteAllLines($temp, $rows)
        try { [IO.File]::Move($temp, $path) }
        catch [IO.IOException] { if (![IO.File]::Exists($path)) { throw } }
    } finally {
        if ([IO.File]::Exists($temp)) { [IO.File]::Delete($temp) }
    }
    return $path
}

if ($AsLibrary) { return }
if (!$OutputDirectory) { $OutputDirectory = Join-Path $PSScriptRoot '..\..\race-logs37' }
$destination = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputDirectory)
$null = [IO.Directory]::CreateDirectory($destination)
Write-Host "Race logs: $destination"
Write-Host 'Leave the board powered during the run. Close CubeProgrammer and other serial monitors.'
$link = $null
$seen = @{}
$pending = $null
$saved = $null
$lastMessage = $null
try {
    while ($true) {
        try {
            $opened = $false
            $ports = @([IO.Ports.SerialPort]::GetPortNames() | Sort-Object)
            if ($Port) { $ports = @($ports | Where-Object { $_ -eq $Port }) }
            if ($link -and $link.PortName -notin $ports) { throw 'USB disconnected. Waiting to resume.' }
            if (!$link) {
                if (!$ports.Count) { throw 'No COM port detected. Reconnect the data cable.' }
                $messages = foreach ($name in $ports) {
                    $candidate = $null
                    try { $candidate = Open-Port $name }
                    catch { "${name}: cannot open (busy, denied or disconnected)."; continue }
                    try {
                        $pong = Invoke-T37 $candidate 'PING' 'P' 550
                        if ($pong.Data.Length -ne 24) { throw 'Invalid PING response.' }
                        $link = $candidate
                        $candidate = $null
                        $opened = $true
                        Write-Host "STM32 telemetry confirmed on $name"
                        break
                    } catch { "${name}: $($_.Exception.Message)" }
                    finally { if ($candidate) { $candidate.Dispose() } }
                }
                if (!$link) { throw ($messages -join ' ') }
            }
            $info = Read-Status (Invoke-T37 $link 'STATUS' 'S').Data
            $previous = $seen[$info.Device]
            $reset = $previous -and ($info.Boot -ne $previous.Boot -or $info.Uptime -lt $previous.Uptime)
            if ($reset) {
                Write-Host "STM32 restarted or uptime reset. Boot $($info.Boot), uptime $($info.Uptime) ms, flags $($info.Reset). Old RAM log may be lost."
                if ($pending) { $pending.Bytes.Dispose(); $pending = $null }
                $saved = $null
            } elseif ($opened) {
                Write-Host "Boot $($info.Boot), uptime $($info.Uptime) ms, flags $($info.Reset)."
                if ($previous) { Write-Host 'No reset detected since the last response from this STM32.' }
            }
            $seen[$info.Device] = $info
            if (!$info.Stop) {
                $message = "STM32 responded. No stopped run. Boot $($info.Boot), uptime $($info.Uptime) ms, reset $($info.Reset)."
                if ($lastMessage -ne 'empty') { Write-Host $message; $lastMessage = 'empty' }
            } elseif ($info.Key -ne $saved) {
                if (!$pending -or $pending.Key -ne $info.Key) {
                    if ($pending) { $pending.Bytes.Dispose() }
                    $pending = @{ Key = $info.Key; Bytes = [IO.MemoryStream]::new() }
                }
                while ($pending.Bytes.Length -lt 24 * ($info.Samples + $info.Events)) {
                    Receive-Chunk $link $info $pending.Bytes
                }
                $final = Read-Status (Invoke-T37 $link 'STATUS' 'S').Data
                if ($final.Key -ne $info.Key -or $final.Uptime -lt $info.Uptime) { throw 'Run changed before the transfer could be verified.' }
                $file = Save-T37 $final $pending.Bytes $destination
                $pending.Bytes.Dispose()
                $pending = $null
                $saved = $final.Key
                $lastMessage = ''
                Write-Host "Saved or already present: $file"
                Write-Host "Dropped samples/events: $($final.SampleDrops)/$($final.EventDrops). UART PE/FE/NE/ORE: $($final.Errors)."
            }
        } catch {
            $message = $_.Exception.Message
            if ($message -ne $lastMessage) { Write-Host $message; $lastMessage = $message }
            if ($link) { $link.Dispose(); $link = $null }
        }
        Start-Sleep -Milliseconds 900
    }
} finally {
    if ($link) { $link.Dispose() }
    if ($pending) { $pending.Bytes.Dispose() }
}
