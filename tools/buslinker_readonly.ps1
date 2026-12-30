# Read-only Hiwonder-style serial-bus position probe. No firmware/BSL operations.
[CmdletBinding()]
param(
    [string]$Port = '',
    [switch]$Scan,
    [ValidateRange(0, 253)][int]$Id = 0,
    [switch]$Offline,
    [string]$OutputPath = ''
)

$ErrorActionPreference = 'Stop'
$explicitId = $PSBoundParameters.ContainsKey('Id')
$traceBudgetBytes = 16384
$trace = [System.Collections.Generic.List[object]]::new()
$traceBytes = 0
$traceDropped = 0
$runClock = [System.Diagnostics.Stopwatch]::StartNew()
$serial = $null

function ConvertTo-Hex([byte[]]$Bytes) {
    return (($Bytes | ForEach-Object { $_.ToString('X2') }) -join ' ')
}

function New-PositionRequest([int]$ServoId) {
    # This is deliberately the only live packet constructor: unicast READ_POS.
    if ($ServoId -lt 0 -or $ServoId -gt 253) { throw 'Only unicast IDs 0..253 are allowed.' }
    $sum = ($ServoId + 3 + 28) -band 255
    return ,([byte[]](0x55, 0x55, $ServoId, 3, 28, (255 - $sum)))
}

function New-ProbeParser {
    return [pscustomobject]@{
        Buffer = [System.Collections.Generic.List[byte]]::new()
        NoiseBytes = 0
        InvalidLengths = 0
        BadChecksums = 0
        EchoFrames = 0
        WrongIdFrames = 0
        OtherCommandFrames = 0
        AcceptedFrames = 0
    }
}

function Receive-ProbeBytes($State, [byte[]]$Bytes, [int]$ExpectedId) {
    $State.Buffer.AddRange($Bytes)
    while ($State.Buffer.Count -ge 2) {
        if ($State.Buffer[0] -ne 0x55 -or $State.Buffer[1] -ne 0x55) {
            $State.Buffer.RemoveAt(0)
            $State.NoiseBytes++
            continue
        }
        if ($State.Buffer.Count -lt 4) { break }
        $length = [int]$State.Buffer[3]
        # READ_POS replies are LEN=5; a LEN=3 request may be electrically echoed.
        # A different length is not evidence of a position response.
        if ($length -ne 3 -and $length -ne 5) {
            $State.Buffer.RemoveAt(0)
            $State.InvalidLengths++
            continue
        }
        $total = $length + 3
        if ($State.Buffer.Count -lt $total) { break }
        $sum = 0
        for ($i = 2; $i -lt ($total - 1); $i++) { $sum = ($sum + $State.Buffer[$i]) -band 255 }
        if ($State.Buffer[$total - 1] -ne (255 - $sum)) {
            # Shift by one, rather than discarding a whole candidate: it may
            # contain the start of the next frame after a truncated/noisy frame.
            $State.Buffer.RemoveAt(0)
            $State.BadChecksums++
            continue
        }
        $frame = [byte[]]::new($total)
        $State.Buffer.CopyTo(0, $frame, 0, $total)
        $State.Buffer.RemoveRange(0, $total)
        if ($frame[4] -ne 28) { $State.OtherCommandFrames++; continue }
        if ($length -eq 3) { $State.EchoFrames++; continue }
        if ($frame[2] -ne $ExpectedId) { $State.WrongIdFrames++; continue }
        $position = [int]$frame[5] + ([int]$frame[6] -shl 8)
        if ($position -ge 32768) { $position -= 65536 }
        $State.AcceptedFrames++
        [pscustomobject]@{
            id = [int]$frame[2]
            position_raw_signed16 = $position
            raw_hex = ConvertTo-Hex $frame
        }
    }
}

function Add-Trace([string]$Event, [string]$Direction = '', [byte[]]$Bytes = @(), [string]$Detail = '') {
    $item = [ordered]@{
        timestamp = [DateTimeOffset]::Now.ToString('o')
        t_ms = [int64]$runClock.ElapsedMilliseconds
        event = $Event
        baud = 115200
    }
    if ($Direction) { $item.direction = $Direction }
    if ($Bytes.Length) { $item.raw_hex = ConvertTo-Hex $Bytes }
    if ($Detail) { $item.detail = $Detail }
    $entry = [pscustomobject]$item
    $size = [System.Text.Encoding]::UTF8.GetByteCount(($entry | ConvertTo-Json -Compress))
    # A rolling raw trace; keep the newest data and retain PORT_OPEN if possible.
    while (($script:traceBytes + $size) -gt $traceBudgetBytes -and $trace.Count -gt 0) {
        $removeIndex = 0
        if ($trace[0].event -eq 'PORT_OPEN' -and $trace.Count -gt 1) { $removeIndex = 1 }
        $oldSize = [System.Text.Encoding]::UTF8.GetByteCount(($trace[$removeIndex] | ConvertTo-Json -Compress))
        $trace.RemoveAt($removeIndex)
        $script:traceBytes -= $oldSize
        $script:traceDropped++
    }
    $trace.Add($entry)
    $script:traceBytes += $size
}

function Get-ParserCounts($State) {
    return [ordered]@{
        noise_bytes = $State.NoiseBytes
        invalid_lengths = $State.InvalidLengths
        bad_checksums = $State.BadChecksums
        ignored_echo_frames = $State.EchoFrames
        ignored_other_id_frames = $State.WrongIdFrames
        ignored_other_command_frames = $State.OtherCommandFrames
        accepted_frames = $State.AcceptedFrames
    }
}

function Invoke-PositionRead([int]$ServoId, [System.Diagnostics.Stopwatch]$SessionClock) {
    $parser = New-ProbeParser
    $request = New-PositionRequest $ServoId
    $requestClock = [System.Diagnostics.Stopwatch]::StartNew()
    # WriteTimeout and packet allow-list are fixed; no command takes user bytes.
    $serial.Write($request, 0, $request.Length)
    Add-Trace 'READ_POSITION' 'TX' $request "id=$ServoId"
    $buffer = [byte[]]::new(256)
    while ($requestClock.ElapsedMilliseconds -lt 120 -and $SessionClock.ElapsedMilliseconds -lt 40000) {
        $remaining = [int](120 - $requestClock.ElapsedMilliseconds)
        if ($remaining -le 0) { break }
        $serial.ReadTimeout = [Math]::Max(1, [Math]::Min(50, $remaining))
        try {
            $count = $serial.Read($buffer, 0, $buffer.Length)
        } catch [System.TimeoutException] { continue }
        if ($count -le 0) { continue }
        $chunk = [byte[]]::new($count)
        [Array]::Copy($buffer, $chunk, $count)
        Add-Trace 'RECEIVE' 'RX' $chunk "requested_id=$ServoId"
        $accepted = @(Receive-ProbeBytes $parser $chunk $ServoId)
        if ($accepted.Count -gt 0) {
            return [pscustomobject]@{
                id = $ServoId
                status = 'VALID_POSITION_REPLY'
                position_raw_signed16 = $accepted[0].position_raw_signed16
                elapsed_ms = [int]$requestClock.ElapsedMilliseconds
                parser = Get-ParserCounts $parser
            }
        }
    }
    return [pscustomobject]@{
        id = $ServoId
        status = 'NO_VALID_REPLY'
        position_raw_signed16 = $null
        elapsed_ms = [int]$requestClock.ElapsedMilliseconds
        parser = Get-ParserCounts $parser
    }
}

function New-TestReply([int]$ServoId, [int]$Position) {
    # Offline fixture constructor only; never used on the serial write path.
    $word = $Position -band 65535
    $lo = $word -band 255
    $hi = ($word -shr 8) -band 255
    $sum = ($ServoId + 5 + 28 + $lo + $hi) -band 255
    return ,([byte[]](0x55, 0x55, $ServoId, 5, 28, $lo, $hi, (255 - $sum)))
}

function Assert-Offline([bool]$Condition, [string]$Name) {
    if (-not $Condition) { throw "Offline test failed: $Name" }
    Write-Host "PASS $Name"
}

function Invoke-OfflineTests {
    $request = New-PositionRequest 1
    Assert-Offline ((ConvertTo-Hex $request) -eq '55 55 01 03 1C DF') 'request checksum vector / CMD28 only'
    $blocked = $false
    try { $null = New-PositionRequest 254 } catch { $blocked = $true }
    Assert-Offline $blocked 'broadcast ID is rejected'
    $state = New-ProbeParser
    $reply = New-TestReply 1 512
    $bad = [byte[]]$reply.Clone()
    $bad[7] = $bad[7] -bxor 1
    $wrong = New-TestReply 2 123
    $negative = New-TestReply 1 -12
    # Includes random noise, TX echo, a bad checksum, another ID, and a
    # truncated LEN=5 candidate directly followed by a complete valid frame.
    $stream = [byte[]](@(0xA7, 0x55, 0, 0x55) + $request + $bad + $wrong + @(0x55, 0x55, 1, 5, 28, 9) + $reply + $negative)
    $found = [System.Collections.Generic.List[object]]::new()
    $offset = 0
    $sizes = @(1, 2, 4, 1, 3, 2, 7, 1, 5)
    $part = 0
    while ($offset -lt $stream.Length) {
        $count = [Math]::Min($sizes[$part % $sizes.Length], $stream.Length - $offset)
        $chunk = [byte[]]::new($count)
        [Array]::Copy($stream, $offset, $chunk, 0, $count)
        foreach ($match in @(Receive-ProbeBytes $state $chunk 1)) { $found.Add($match) }
        $offset += $count
        $part++
    }
    Assert-Offline ($found.Count -eq 2) 'noise / checksum / truncation / fragmented stream resynchronization'
    Assert-Offline ($state.EchoFrames -eq 1) 'LEN3 TX echo is ignored'
    Assert-Offline ($state.WrongIdFrames -eq 1) 'other ID position reply is ignored'
    Assert-Offline ($state.BadChecksums -ge 2) 'bad checksum and truncated frame are rejected'
    Assert-Offline ($found[0].position_raw_signed16 -eq 512) 'positive little-endian position'
    Assert-Offline ($found[1].position_raw_signed16 -eq -12) 'negative signed16 position'
    Assert-Offline ($state.Buffer.Count -le 7) 'parser retains only a bounded partial frame'
    $otherCommand = [byte[]](0x55, 0x55, 1, 5, 27, 0, 0, 222)
    $other = @(Receive-ProbeBytes $state $otherCommand 1)
    Assert-Offline ($other.Count -eq 0 -and $state.OtherCommandFrames -eq 1) 'other command is ignored'
    foreach ($testId in 0..253) {
        $packet = New-PositionRequest $testId
        $packetSum = 0
        for ($i = 2; $i -lt $packet.Length; $i++) { $packetSum = ($packetSum + $packet[$i]) -band 255 }
        if ($packet.Length -ne 6 -or $packet[2] -ne $testId -or $packet[3] -ne 3 -or $packet[4] -ne 28 -or $packetSum -ne 255) {
            throw "Offline test failed: packet allow-list/checksum for ID $testId"
        }
    }
    Assert-Offline $true 'all 254 allowed IDs generate only six-byte CMD28 requests'
    $extremeParser = New-ProbeParser
    $extremeStream = [byte[]]((New-TestReply 253 -32768) + (New-TestReply 253 32767))
    $extremes = @(Receive-ProbeBytes $extremeParser $extremeStream 253)
    Assert-Offline ($extremes.Count -eq 2 -and $extremes[0].position_raw_signed16 -eq -32768 -and $extremes[1].position_raw_signed16 -eq 32767) 'signed16 endpoints / ID253'
    Write-Host 'OFFLINE_PASS - no port opened, no hardware bytes sent.'
}

if ($Scan -and $explicitId) { throw '-Scan and -Id are mutually exclusive. No port was opened.' }
if ($Offline -and ($Scan -or $explicitId)) { throw '-Offline cannot be combined with -Scan/-Id. No port was opened.' }
if ($Offline -or (-not $Scan -and -not $explicitId)) {
    Invoke-OfflineTests
    Write-Host ''
    Write-Host 'Offline (default): .\tools\buslinker_readonly.ps1 -Offline'
    Write-Host 'One ID (explicit live read): .\tools\buslinker_readonly.ps1 -Port COMx -Id 1'
    Write-Host 'IDs 0..253 (explicit live read): .\tools\buslinker_readonly.ps1 -Port COMx -Scan'
    Write-Host 'Confirm the servo model, rated power, wiring, and MCU signal isolation before live reads.'
    exit 0
}
if ([string]::IsNullOrWhiteSpace($Port)) { throw 'A live read requires -Port COMx. No port was opened.' }
if ($Port -notmatch '^COM[1-9][0-9]*$') { throw '-Port must be a Windows COM port, for example COM5. No port was opened.' }

$results = [System.Collections.Generic.List[object]]::new()
$runError = $null
$status = 'STARTING'
$sessionClock = [System.Diagnostics.Stopwatch]::StartNew()
try {
    $serial = [System.IO.Ports.SerialPort]::new($Port, 115200, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
    $serial.Handshake = [System.IO.Ports.Handshake]::None
    $serial.DtrEnable = $false
    $serial.RtsEnable = $false
    $serial.ReadTimeout = 50
    $serial.WriteTimeout = 50
    $serial.Open()
    Add-Trace 'PORT_OPEN' '' @() "$Port 115200 8N1; DTR/RTS false; unicast READ_POS only"
    Write-Host "Opened $Port. Only unicast CMD28 READ_POS will be sent. No movement command."
    # Drain already buffered bytes once, record them, and never treat them as a
    # response to the first request. Do not discard bytes during a transaction.
    $preexisting = [Math]::Min(4096, $serial.BytesToRead)
    if ($preexisting -gt 0) {
        $stale = [byte[]]::new($preexisting)
        $count = $serial.Read($stale, 0, $preexisting)
        if ($count -gt 0) {
            $actual = [byte[]]::new($count)
            [Array]::Copy($stale, $actual, $count)
            Add-Trace 'PREEXISTING_INPUT_IGNORED' 'RX' $actual
        }
    }
    $sessionClock.Restart()
    $ids = if ($Scan) { 0..253 } else { @($Id) }
    foreach ($servoId in $ids) {
        if ($sessionClock.ElapsedMilliseconds -ge 40000) { $status = 'SCAN_TIME_LIMIT'; break }
        $result = Invoke-PositionRead $servoId $sessionClock
        $results.Add($result)
        if ($result.status -eq 'VALID_POSITION_REPLY') {
            Write-Host ("ID {0}: valid position reply, raw signed16 = {1}" -f $servoId, $result.position_raw_signed16)
        } elseif (-not $Scan) {
            Write-Host "ID ${servoId}: NO_VALID_REPLY. This does not establish a defective servo."
        }
    }
    if ($status -eq 'STARTING') { $status = 'COMPLETED' }
} catch {
    $status = 'ERROR'
    $runError = $_.Exception.Message
    Add-Trace 'ERROR' '' @() $runError
    Write-Warning $runError
} finally {
    if ($null -ne $serial) {
        try { if ($serial.IsOpen) { $serial.Close() } } catch { if (-not $runError) { $runError = $_.Exception.Message; $status = 'ERROR' } }
        $serial.Dispose()
    }
    Add-Trace 'FINISHED' '' @() $status
    $found = @($results | Where-Object { $_.status -eq 'VALID_POSITION_REPLY' })
    $missing = @($results | Where-Object { $_.status -ne 'VALID_POSITION_REPLY' } | ForEach-Object { $_.id })
    $positions = @($found | ForEach-Object {
        [ordered]@{ id = $_.id; position_raw_signed16 = $_.position_raw_signed16; elapsed_ms = $_.elapsed_ms }
    })
    $parserTotals = [ordered]@{
        noise_bytes = 0; invalid_lengths = 0; bad_checksums = 0
        ignored_echo_frames = 0; ignored_other_id_frames = 0
        ignored_other_command_frames = 0; accepted_frames = 0
    }
    foreach ($result in $results) {
        foreach ($counter in @($parserTotals.Keys)) { $parserTotals[$counter] += $result.parser[$counter] }
    }
    $report = [ordered]@{
        tool = 'buslinker_readonly'
        timestamp = [DateTimeOffset]::Now.ToString('o')
        port = $Port
        serial = '115200 8N1; no handshake; DTR=false; RTS=false'
        mode = $(if ($Scan) { 'SCAN_UNICAST_0_TO_253' } else { 'SINGLE_UNICAST' })
        status = $status
        error = $runError
        elapsed_ms = [int64]$sessionClock.ElapsedMilliseconds
        only_command_sent = 'CMD28 READ_POS, unicast IDs 0..253'
        movement_command_sent = $false
        write_id_or_eeprom_command_sent = $false
        unique_servo_count_confirmed = $false
        duplicate_id_note = 'A valid reply identifies a responding ID, not a unique physical servo; duplicate IDs cannot be excluded.'
        no_reply_note = 'No valid reply is inconclusive: check model/protocol, power, port, wiring and baud. It does not establish a defective servo.'
        ids_attempted = $results.Count
        responding_ids = @($found | ForEach-Object { $_.id })
        valid_position_replies = $positions
        no_valid_reply_ids = $missing
        parser_totals = $parserTotals
        trace_raw_budget_bytes = $traceBudgetBytes
        trace_entries_dropped = $traceDropped
        trace = @($trace.ToArray())
    }
    if ([string]::IsNullOrWhiteSpace($OutputPath)) {
        $OutputPath = Join-Path $PSScriptRoot ('buslinker_logs\' + (Get-Date -Format 'yyyyMMdd_HHmmss_fff') + '.json')
    }
    $OutputPath = [System.IO.Path]::GetFullPath($OutputPath)
    $directory = [System.IO.Path]::GetDirectoryName($OutputPath)
    if (-not [System.IO.Directory]::Exists($directory)) { $null = [System.IO.Directory]::CreateDirectory($directory) }
    $json = $report | ConvertTo-Json -Depth 8 -Compress
    # IDs/results are bounded by 254; cap the complete report as well as raw trace.
    while ([System.Text.Encoding]::UTF8.GetByteCount($json) -gt 65536 -and $trace.Count -gt 0) {
        $trace.RemoveAt(0)
        $script:traceDropped++
        $report.trace_entries_dropped = $traceDropped
        $report.trace = @($trace.ToArray())
        $json = $report | ConvertTo-Json -Depth 8 -Compress
    }
    [System.IO.File]::WriteAllText($OutputPath, $json, [System.Text.UTF8Encoding]::new($false))
    Write-Host ("{0}; attempted IDs={1}; responding IDs={2}. Unique physical servo count is NOT confirmed." -f $status, $results.Count, $found.Count)
    Write-Host "Log: $OutputPath"
}
if ($status -eq 'ERROR') { exit 1 }
