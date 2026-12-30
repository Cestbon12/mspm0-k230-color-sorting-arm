param(
    [ValidatePattern('^COM[1-9][0-9]*$')][string]$Port = 'COM8',
    [ValidateRange(5, 180)][int]$WaitSeconds = 60,
    [string]$ReportPath = (Join-Path (Split-Path $PSScriptRoot -Parent) 'tools/uniflash/logs/bsl_probe_ps5.json')
)
# Read-only MSPM0G3507 ROM BSL probe (Windows PowerShell 5.1 compatible).
# Sends ONLY CONNECTION (0x12) and GET_DEVICE_INFO (0x19). Zero unlock/erase/write/reset.
$ErrorActionPreference = 'Stop'

function Get-BslCrc([byte[]]$Bytes) {
    [uint32]$crc = [uint32]::MaxValue
    foreach ($b in $Bytes) {
        $crc = $crc -bxor [uint32]$b
        for ($i = 0; $i -lt 8; $i++) {
            if ($crc -band 1) { $crc = ($crc -shr 1) -bxor [uint32]3988292384 }
            else { $crc = $crc -shr 1 }
        }
    }
    return $crc
}

function Get-Hex([byte[]]$Bytes) {
    if (-not $Bytes -or $Bytes.Length -eq 0) { return '' }
    return ([BitConverter]::ToString($Bytes) -replace '-', '')
}

function Parse-DeviceInfo([byte[]]$Bytes) {
    if ($Bytes.Length -ne 33 -or $Bytes[0] -ne 0 -or $Bytes[1] -ne 8 -or
        $Bytes[2] -ne 25 -or $Bytes[3] -ne 0 -or $Bytes[4] -ne 0x31) {
        return $null
    }
    [uint32]$expected = [BitConverter]::ToUInt32($Bytes, 29)
    if ((Get-BslCrc $Bytes[4..28]) -ne $expected) { return $null }
    return [ordered]@{
        command_interpreter_version = ('0x{0:X4}' -f [BitConverter]::ToUInt16($Bytes, 5))
        build_id                    = ('0x{0:X4}' -f [BitConverter]::ToUInt16($Bytes, 7))
        application_version         = ('0x{0:X8}' -f [BitConverter]::ToUInt32($Bytes, 9))
        interface_version           = ('0x{0:X4}' -f [BitConverter]::ToUInt16($Bytes, 13))
        max_buffer_bytes            = [BitConverter]::ToUInt16($Bytes, 15)
        buffer_start                = ('0x{0:X8}' -f [BitConverter]::ToUInt32($Bytes, 17))
        bcr_config_id               = ('0x{0:X8}' -f [BitConverter]::ToUInt32($Bytes, 21))
        bsl_config_id               = ('0x{0:X8}' -f [BitConverter]::ToUInt32($Bytes, 25))
    }
}

function Find-DeviceInfo([byte[]]$Bytes) {
    for ($i = 0; $i + 33 -le $Bytes.Length; $i++) {
        $slice = New-Object byte[] 33
        [Array]::Copy($Bytes, $i, $slice, 0, 33)
        $parsed = Parse-DeviceInfo $slice
        if ($null -ne $parsed) { return $parsed }
    }
    return $null
}

[byte[]]$connect = 0x80, 0x01, 0x00, 0x12, 0x3A, 0x61, 0x44, 0xDE
[byte[]]$getInfo = 0x80, 0x01, 0x00, 0x19, 0xB2, 0xB8, 0x96, 0x49
if ((Get-BslCrc ([byte[]]@(0x12))) -ne [BitConverter]::ToUInt32($connect, 4) -or
    (Get-BslCrc ([byte[]]@(0x19))) -ne [BitConverter]::ToUInt32($getInfo, 4)) {
    throw 'Internal CRC self-check failed.'
}

$reportDir = Split-Path -Parent $ReportPath
if ($reportDir) { [void](New-Item -ItemType Directory -Path $reportDir -Force) }

$report = [ordered]@{
    timestamp        = [DateTimeOffset]::Now.ToString('o')
    port             = $Port
    baud             = 9600
    status           = 'WAITING'
    writes_to_memory = $false
    commands         = @('CONNECTION 0x12', 'GET_DEVICE_INFO 0x19')
}

$sp = New-Object System.IO.Ports.SerialPort $Port, 9600, 'None', 8, 'One'
$sp.Handshake = [System.IO.Ports.Handshake]::None
$sp.DtrEnable = $false
$sp.RtsEnable = $false
$sp.ReadTimeout = 250
$sp.WriteTimeout = 1000
$exitCode = 0

try {
    $sp.Open()
    Write-Output "READY_BSL_PROBE: $Port 9600 8N1 (read-only). Hold BSL, tap RST, wait 1s, release BSL."
    $timer = [Diagnostics.Stopwatch]::StartNew()
    $connected = $false
    while ($timer.Elapsed.TotalSeconds -lt $WaitSeconds) {
        $sp.DiscardInBuffer()
        $sp.Write($connect, 0, $connect.Length)
        try { $ack = $sp.ReadByte() } catch [TimeoutException] { $ack = -1 }
        if ($ack -eq 0) { $connected = $true; break }
        Start-Sleep -Milliseconds 250
    }
    if (-not $connected) {
        $report.status = 'TIMEOUT'
        Write-Output 'TIMEOUT: No BSL ACK received within window.'
        $exitCode = 2
    } else {
        Write-Output 'BSL_ACK_OK: Requesting read-only Device Info...'
        $sp.Write($getInfo, 0, $getInfo.Length)
        $buf = New-Object 'System.Collections.Generic.List[byte]'
        $replyTimer = [Diagnostics.Stopwatch]::StartNew()
        $info = $null
        while ($null -eq $info -and $buf.Count -lt 96 -and $replyTimer.ElapsedMilliseconds -lt 2500) {
            try { $buf.Add([byte]$sp.ReadByte()) } catch [TimeoutException] { continue }
            if ($buf.Count -ge 33) { $info = Find-DeviceInfo $buf.ToArray() }
        }
        $report.response_hex = Get-Hex $buf.ToArray()
        if ($null -eq $info) {
            throw ('Incomplete or bad CRC Device Info reply: ' + $report.response_hex)
        }
        $report.device_info = $info
        $report.status = 'BSL_CONFIRMED'
        Write-Output ('PASS_BSL_CONFIRMED: ' + ($info | ConvertTo-Json -Compress))
    }
} catch {
    $report.status = 'ERROR'
    $report.error = $_.Exception.Message
    Write-Output ('FAIL: ' + $_.Exception.Message)
    $exitCode = 1
} finally {
    if ($sp.IsOpen) { $sp.Close() }
    $sp.Dispose()
    $report | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath $ReportPath -Encoding utf8
}
exit $exitCode
