# Safe single-servo gentle move helper for BusLinker-V2.5 (Hiwonder serial bus protocol).
# Only supports unicast IDs 1..3, CMD 28 (READ_POS) and CMD 1 (SERVO_MOVE_TIME_WRITE).
# No broadcast, no ID-write, no EEPROM-write.
[CmdletBinding()]
param(
    [string]$Port = '',
    [ValidateSet(1, 2, 3)][int]$Id = 3,
    [int]$Target = -1,
    [ValidateRange(600, 5000)][int]$DurationMs = 1200,
    [ValidateRange(1, 220)][int]$MaxStep = 160,
    [switch]$Offline
)

$ErrorActionPreference = 'Stop'

# Verified safe ranges from 2026-12-03 read-only characterization (at 7.0V).
$SafeRanges = @{
    1 = @{ Min = 80;  Max = 450; Name = 'Elbow/UpperArm' }
    2 = @{ Min = 70;  Max = 360; Name = 'WristPitch' }
    3 = @{ Min = 160; Max = 390; Name = 'Gripper' }
}

function ConvertTo-Hex([byte[]]$Bytes) {
    return (($Bytes | ForEach-Object { $_.ToString('X2') }) -join ' ')
}

function New-ReadPosPacket([int]$ServoId) {
    if ($ServoId -lt 1 -or $ServoId -gt 3) { throw "Allowed IDs are 1..3 only." }
    $sum = ($ServoId + 3 + 28) -band 255
    return ,([byte[]](0x55, 0x55, $ServoId, 3, 28, (255 - $sum)))
}

function New-MoveTimeWritePacket([int]$ServoId, [int]$Position, [int]$TimeMs) {
    if ($ServoId -lt 1 -or $ServoId -gt 3) { throw "Allowed IDs are 1..3 only." }
    if ($Position -lt 0 -or $Position -gt 1000) { throw "Position $Position outside 0..1000." }
    if ($TimeMs -lt 600 -or $TimeMs -gt 5000) { throw "Duration $TimeMs ms outside safe 600..5000 ms." }
    $posLo = $Position -band 255
    $posHi = ($Position -shr 8) -band 255
    $tLo = $TimeMs -band 255
    $tHi = ($TimeMs -shr 8) -band 255
    $sum = ($ServoId + 7 + 1 + $posLo + $posHi + $tLo + $tHi) -band 255
    return ,([byte[]](0x55, 0x55, $ServoId, 7, 1, $posLo, $posHi, $tLo, $tHi, (255 - $sum)))
}

function Read-ServoPosition($Serial, [int]$ServoId) {
    $req = New-ReadPosPacket $ServoId
    if ($Serial.BytesToRead -gt 0) {
        $drain = [byte[]]::new([Math]::Min(4096, $Serial.BytesToRead))
        $null = $Serial.Read($drain, 0, $drain.Length)
    }
    $Serial.Write($req, 0, $req.Length)
    $buf = [System.Collections.Generic.List[byte]]::new()
    $tmp = [byte[]]::new(256)
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    while ($sw.ElapsedMilliseconds -lt 150) {
        $rem = [int](150 - $sw.ElapsedMilliseconds)
        if ($rem -le 0) { break }
        $Serial.ReadTimeout = [Math]::Max(1, [Math]::Min(50, $rem))
        try {
            $n = $Serial.Read($tmp, 0, $tmp.Length)
        } catch [System.TimeoutException] { continue }
        if ($n -le 0) { continue }
        for ($i = 0; $i -lt $n; $i++) { $buf.Add($tmp[$i]) }
        while ($buf.Count -ge 2) {
            if ($buf[0] -ne 0x55 -or $buf[1] -ne 0x55) { $buf.RemoveAt(0); continue }
            if ($buf.Count -lt 4) { break }
            $len = [int]$buf[3]
            if ($len -ne 3 -and $len -ne 5) { $buf.RemoveAt(0); continue }
            $total = $len + 3
            if ($buf.Count -lt $total) { break }
            $sum = 0
            for ($k = 2; $k -lt ($total - 1); $k++) { $sum = ($sum + $buf[$k]) -band 255 }
            if ($buf[$total - 1] -ne (255 - $sum)) { $buf.RemoveAt(0); continue }
            $frame = [byte[]]::new($total)
            $buf.CopyTo(0, $frame, 0, $total)
            $buf.RemoveRange(0, $total)
            if ($len -eq 5 -and $frame[2] -eq $ServoId -and $frame[4] -eq 28) {
                $pos = [int]$frame[5] + ([int]$frame[6] -shl 8)
                if ($pos -ge 32768) { $pos -= 65536 }
                return $pos
            }
        }
    }
    return $null
}

function Invoke-OfflineTests {
    # Verify exact checksum against logged Nov 26 frame: id=2, target=215, duration=1200 -> 55 55 02 07 01 D7 00 B0 04 6A
    $pkt = New-MoveTimeWritePacket 2 215 1200
    $hex = ConvertTo-Hex $pkt
    if ($hex -ne '55 55 02 07 01 D7 00 B0 04 6A') { throw "Vector mismatch: $hex" }
    Write-Host "PASS move packet vector ($hex)"

    $rd = New-ReadPosPacket 1
    if ((ConvertTo-Hex $rd) -ne '55 55 01 03 1C DF') { throw "ReadPos mismatch" }
    Write-Host "PASS read_pos vector"

    $blocked = $false
    try { $null = New-MoveTimeWritePacket 254 200 1200 } catch { $blocked = $true }
    if (-not $blocked) { throw "Broadcast ID not blocked" }
    Write-Host "PASS broadcast/unknown ID blocked"

    $fastBlocked = $false
    try { $null = New-MoveTimeWritePacket 3 200 100 } catch { $fastBlocked = $true }
    if (-not $fastBlocked) { throw "Fast duration not blocked" }
    Write-Host "PASS fast duration (<600ms) blocked"

    Write-Host "OFFLINE_PASS - no port opened, no hardware bytes sent."
}

if ($Offline -or [string]::IsNullOrWhiteSpace($Port) -or $Target -lt 0) {
    Invoke-OfflineTests
    exit 0
}

if ($Port -notmatch '^COM[1-9][0-9]*$') { throw "Invalid COM port: $Port" }
$range = $SafeRanges[$Id]
if ($Target -lt $range.Min -or $Target -gt $range.Max) {
    throw "Target $Target for ID $Id ($($range.Name)) is outside safe range [$($range.Min), $($range.Max)]. Aborted."
}

$serial = $null
try {
    $serial = [System.IO.Ports.SerialPort]::new($Port, 115200, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
    $serial.Handshake = [System.IO.Ports.Handshake]::None
    $serial.DtrEnable = $false
    $serial.RtsEnable = $false
    $serial.ReadTimeout = 50
    $serial.WriteTimeout = 50
    $serial.Open()

    $before = Read-ServoPosition $serial $Id
    if ($null -eq $before) {
        throw "ID $Id did not reply to pre-move READ_POS. Aborted without sending movement."
    }
    $step = [Math]::Abs($Target - $before)
    if ($step -gt $MaxStep) {
        throw "Step |$Target - $before| = $step exceeds MaxStep ($MaxStep). Aborted without sending movement."
    }

    $pkt = New-MoveTimeWritePacket $Id $Target $DurationMs
    $frameHex = ConvertTo-Hex $pkt
    $startedAt = [DateTimeOffset]::Now.ToString('o')
    $serial.Write($pkt, 0, $pkt.Length)

    Start-Sleep -Milliseconds ($DurationMs + 100)
    $after = Read-ServoPosition $serial $Id
    Start-Sleep -Milliseconds 300
    $settled = Read-ServoPosition $serial $Id

    $result = [ordered]@{
        timestamp = $startedAt
        port = $Port
        id = $Id
        joint = $range.Name
        before = $before
        target = $Target
        duration_ms = $DurationMs
        frame_hex = $frameHex
        after = $after
        settled = $settled
        delta = $(if ($null -ne $settled) { $settled - $before } else { $null })
        error_from_target = $(if ($null -ne $settled) { $settled - $Target } else { $null })
    }

    $logDir = Join-Path $PSScriptRoot 'buslinker_logs'
    if (-not (Test-Path $logDir)) { $null = New-Item -ItemType Directory -Path $logDir }
    $logFile = Join-Path $logDir ((Get-Date -Format 'yyyyMMdd_HHmmss_fff') + "_id${Id}_move.json")
    [System.IO.File]::WriteAllText($logFile, ($result | ConvertTo-Json -Depth 5), [System.Text.UTF8Encoding]::new($false))

    Write-Host ("ID {0} ({1}): before={2} -> target={3} ({4}ms) -> after={5}, settled={6} (err={7})" -f `
        $Id, $range.Name, $before, $Target, $DurationMs, $after, $settled, $result.error_from_target)
    Write-Host "Log: $logFile"
} finally {
    if ($null -ne $serial) {
        try { if ($serial.IsOpen) { $serial.Close() } } catch {}
        $serial.Dispose()
    }
}
