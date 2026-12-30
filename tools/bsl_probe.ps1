param(
    [ValidatePattern('^COM[0-9]+$')][string]$Port = 'COM8',
    [ValidateRange(1,300)][int]$WaitSeconds = 90,
    [switch]$SelfTest,
    [string]$ReportPath = (Join-Path (Split-Path $PSScriptRoot -Parent) 'docs/testing/BSL检测结果.json')
)
# Read-only BSL identification. No unlock, erase, program, reset or baud-change command.
# TI SLAU887A sections 4.3.1, 4.3.2, 4.4.4:
# https://www.ti.com/lit/ug/slau887a/slau887a.pdf
$ErrorActionPreference = 'Stop'
function Get-BslCrc([byte[]]$Bytes) {
    [uint32]$crc = [uint32]::MaxValue
    foreach ($b in $Bytes) {
        $crc = $crc -bxor [uint32]$b
        for ($i=0; $i -lt 8; $i++) {
            if ($crc -band 1) { $crc = ($crc -shr 1) -bxor [uint32]3988292384 }
            else { $crc = $crc -shr 1 }
        }
    }
    return $crc # BSL uses no final XOR.
}
function Get-DeviceInfo([byte[]]$Bytes) {
    if ($Bytes.Length -ne 33 -or $Bytes[0] -ne 0 -or $Bytes[1] -ne 8 -or
        $Bytes[2] -ne 25 -or $Bytes[3] -ne 0 -or $Bytes[4] -ne 0x31) {
        throw 'Not a complete successful BSL Device Info response.'
    }
    [uint32]$expected = [BitConverter]::ToUInt32($Bytes,29)
    if ((Get-BslCrc $Bytes[4..28]) -ne $expected) { throw 'Device Info CRC mismatch.' }
    return [ordered]@{
        command_interpreter_version = ('0x{0:X4}' -f [BitConverter]::ToUInt16($Bytes,5))
        build_id = ('0x{0:X4}' -f [BitConverter]::ToUInt16($Bytes,7))
        application_version = ('0x{0:X8}' -f [BitConverter]::ToUInt32($Bytes,9))
        interface_version = ('0x{0:X4}' -f [BitConverter]::ToUInt16($Bytes,13))
        max_buffer_bytes = [BitConverter]::ToUInt16($Bytes,15)
        buffer_start = ('0x{0:X8}' -f [BitConverter]::ToUInt32($Bytes,17))
        bcr_config_id = ('0x{0:X8}' -f [BitConverter]::ToUInt32($Bytes,21))
        bsl_config_id = ('0x{0:X8}' -f [BitConverter]::ToUInt32($Bytes,25))
    }
}
function Find-DeviceInfo([byte[]]$Bytes) {
    for ($i = 0; $i + 33 -le $Bytes.Length; $i++) {
        if ($Bytes[$i] -eq 0 -and $Bytes[$i+1] -eq 8 -and
            $Bytes[$i+2] -eq 25 -and $Bytes[$i+3] -eq 0 -and $Bytes[$i+4] -eq 0x31) {
            try { return Get-DeviceInfo $Bytes[$i..($i+32)] } catch { }
        }
    }
    return $null
}
[byte[]]$connect = 0x80,0x01,0x00,0x12,0x3A,0x61,0x44,0xDE
[byte[]]$getInfo = 0x80,0x01,0x00,0x19,0xB2,0xB8,0x96,0x49
if ((Get-BslCrc ([byte[]]@(0x12))) -ne [BitConverter]::ToUInt32($connect,4) -or
    (Get-BslCrc ([byte[]]@(0x19))) -ne [BitConverter]::ToUInt32($getInfo,4)) {
    throw 'Internal CRC self-check failed; serial port was not opened.'
}
if ($SelfTest) {
    [byte[]]$example = [Convert]::FromHexString('000819003100010001000000000100C0066001002001000000010000004961578C')
    $info = Get-DeviceInfo $example
    if ($info.max_buffer_bytes -ne 1728 -or $info.buffer_start -ne '0x20000160') { throw 'Example decode failed' }
    [byte[]]$prefix = [Convert]::FromHexString('0802003B060DA7F76B')
    if ((Find-DeviceInfo ($prefix + $example)).max_buffer_bytes -ne 1728 -or
        $null -ne (Find-DeviceInfo ($prefix + $example[0..31]))) { throw 'Prefixed frame decode failed' }
    foreach ($index in @(0,1,2,4,10,32)) {
        [byte[]]$bad = $example.Clone(); $bad[$index] = $bad[$index] -bxor 1
        $rejected = $false
        try { $null = Get-DeviceInfo $bad } catch { $rejected = $true }
        if (-not $rejected) { throw ('Accepted bad response at byte ' + $index) }
    }
    $rejected = $false
    try { $null = Get-DeviceInfo $example[0..31] } catch { $rejected = $true }
    if (-not $rejected) { throw 'Accepted truncated response' }
    Write-Output 'PASS: TI CRC examples, prefixed frame, 6 corruptions and truncation; no port opened.'
    exit 0
}
$report = [ordered]@{
    timestamp = [DateTimeOffset]::Now.ToString('o'); port = $Port; baud = 9600
    status = 'WAITING'; writes_to_memory = $false; commands = @('CONNECTION 0x12','GET_DEVICE_INFO 0x19')
}
$serialPort = [System.IO.Ports.SerialPort]::new($Port,9600,[System.IO.Ports.Parity]::None,8,[System.IO.Ports.StopBits]::One)
$serialPort.Handshake = [System.IO.Ports.Handshake]::None
$serialPort.DtrEnable = $false; $serialPort.RtsEnable = $false
$serialPort.ReadTimeout = 250; $serialPort.WriteTimeout = 1000
$exitCode = 0
try {
    $serialPort.Open()
    Write-Output "READY: $Port 9600 8N1. Read-only BSL probe; hold BSL, tap RST, release BSL after one second."
    $timer = [Diagnostics.Stopwatch]::StartNew()
    $connected = $false
    while ($timer.Elapsed.TotalSeconds -lt $WaitSeconds) {
        $serialPort.DiscardInBuffer()
        $serialPort.Write($connect,0,$connect.Length)
        try { $ack = $serialPort.ReadByte() } catch [TimeoutException] { $ack = -1 }
        if ($ack -eq 0) { $connected = $true; break }
        Start-Sleep -Milliseconds 250
    }
    if (-not $connected) {
        $report.status = 'TIMEOUT'
        Write-Output 'No valid connection ACK in this time window. This does not identify the cause.'
        $exitCode = 2
    } else {
        Write-Output 'Connection ACK received; requesting Device Info (no password or erase).'
        $serialPort.Write($getInfo,0,$getInfo.Length)
        $buffer = [Collections.Generic.List[byte]]::new()
        $replyTimer = [Diagnostics.Stopwatch]::StartNew()
        $info = $null
        while ($null -eq $info -and $buffer.Count -lt 96 -and $replyTimer.ElapsedMilliseconds -lt 2500) {
            try { $buffer.Add([byte]$serialPort.ReadByte()) } catch [TimeoutException] { continue }
            if ($buffer.Count -ge 33) { $info = Find-DeviceInfo $buffer.ToArray() }
        }
        $report.response_hex = [Convert]::ToHexString($buffer.ToArray())
        if ($null -eq $info) { throw 'No complete BSL Device Info reply with valid CRC.' }
        $report.device_info = $info
        $report.status = 'BSL_CONFIRMED'
        Write-Output ('PASS: valid BSL Device Info and CRC. ' + ($report.device_info | ConvertTo-Json -Compress))
    }
} catch {
    $report.status = 'ERROR'; $report.error = $_.Exception.Message
    Write-Output ('Probe failed: ' + $_.Exception.Message)
    $exitCode = 1
} finally {
    if ($serialPort.IsOpen) { $serialPort.Close() }; $serialPort.Dispose()
    $report | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath $ReportPath -Encoding utf8
    Write-Output ('Result saved: ' + $ReportPath)
}
exit $exitCode
