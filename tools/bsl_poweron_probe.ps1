param([string]$Port='COM5', [int]$WaitSeconds=150)
# Replug-tolerant native Windows probe. Only CONNECTION/GET_DEVICE_INFO.
# No password, erase, write, application-start or automatic reset commands.
$ErrorActionPreference='Stop'
function Bsl-Crc([byte[]]$Data) {
    [uint32]$crc=[uint32]::MaxValue
    foreach($b in $Data) {
        $crc=$crc -bxor [uint32]$b
        for($i=0;$i -lt 8;$i++) {
            if($crc -band 1){$crc=($crc -shr 1) -bxor [uint32]3988292384}
            else{$crc=$crc -shr 1}
        }
    }
    return $crc
}
[byte[]]$connect=0x80,1,0,0x12,0x3a,0x61,0x44,0xde
[byte[]]$info=0x80,1,0,0x19,0xb2,0xb8,0x96,0x49
if((Bsl-Crc ([byte[]]@(0x12))) -ne [BitConverter]::ToUInt32($connect,4) -or
   (Bsl-Crc ([byte[]]@(0x19))) -ne [BitConverter]::ToUInt32($info,4)){throw 'Wire CRC self-check failed'}
$report=@{timestamp=[DateTimeOffset]::Now.ToString('o');port=$Port;baud=9600;
    writes_to_memory=$false;password_sent=$false;commands=@('CONNECTION 0x12','GET_DEVICE_INFO 0x19');passed=$false;attempts=0;opens=0;acks=0}
$serial=$null
$timer=[Diagnostics.Stopwatch]::StartNew()
$lastError=$null
Write-Output 'READY_POWERON_BSL: motor power OFF. Hold LEFT BSL while reconnecting main MCU USB; release after 2s.'
try {
    while($timer.Elapsed.TotalSeconds -lt $WaitSeconds -and -not $report.passed) {
        try {
            if($null -eq $serial) {
                $serial=[IO.Ports.SerialPort]::new($Port,9600,[IO.Ports.Parity]::None,8,[IO.Ports.StopBits]::One)
                $serial.DtrEnable=$false;$serial.RtsEnable=$false
                $serial.Handshake=[IO.Ports.Handshake]::None
                $serial.ReadTimeout=150;$serial.WriteTimeout=1000
                $serial.Open()
                $report.opens++
                Write-Output ('COM_OPEN_OK: '+$Port+' at 9600; keep USB connected. Hold LEFT BSL, tap RIGHT NRST, keep BSL held.')
            }
            $serial.DiscardInBuffer()
            $serial.Write($connect,0,$connect.Length)
            $report.attempts++
            $ack=-1
            try{$ack=$serial.ReadByte()}catch [TimeoutException]{}
            if($ack -eq 0) {
                $report.acks++
                $serial.Write($info,0,$info.Length)
                $bytes=[Collections.Generic.List[byte]]::new()
                $responseTimer=[Diagnostics.Stopwatch]::StartNew()
                while($responseTimer.ElapsedMilliseconds -lt 2500 -and $bytes.Count -lt 128) {
                    try{$bytes.Add([byte]$serial.ReadByte())}catch [TimeoutException]{}
                    # A selected BSL session can prefix UNKNOWN_COMMAND after CONNECTION.
                    # Locate the full GET_INFO frame, then check its CRC before accepting.
                    for($start=0;$start -le $bytes.Count-33;$start++) {
                        if($bytes[$start] -ne 0 -or $bytes[$start+1] -ne 8 -or
                           $bytes[$start+2] -ne 25 -or $bytes[$start+3] -ne 0 -or $bytes[$start+4] -ne 0x31){continue}
                        [byte[]]$frame=$bytes.GetRange($start,33).ToArray()
                        if((Bsl-Crc $frame[4..28]) -ne [BitConverter]::ToUInt32($frame,29)){continue}
                        $report.response_hex=[Convert]::ToHexString($frame)
                        $report.max_buffer_bytes=[BitConverter]::ToUInt16($frame,15)
                        $report.passed=$true
                        Write-Output ('BSL_DEVICE_INFO_CRC_OK: buffer='+$report.max_buffer_bytes+'; no password/erase/program sent')
                        break
                    }
                    if($report.passed){break}
                }
            }
        } catch {
            $lastError=$_.Exception.Message
            if($null -ne $serial){try{$serial.Close()}catch{};$serial.Dispose();$serial=$null}
        }
        if(-not $report.passed){Start-Sleep -Milliseconds 150}
    }
    if(-not $report.passed){$report.error='No CRC-valid BSL device info';$report.last_port_error=$lastError;Write-Output 'TIMEOUT: no verified BSL identity; no memory operations were sent.'}
} finally {
    if($null -ne $serial){if($serial.IsOpen){$serial.Close()};$serial.Dispose()}
    $folder=Join-Path $PSScriptRoot 'bsl_direct_logs'
    if(-not(Test-Path -LiteralPath $folder)){New-Item -ItemType Directory -Path $folder | Out-Null}
    $result=Join-Path $folder ((Get-Date -Format 'yyyyMMdd_HHmmss')+'_poweron_probe.json')
    $report | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath $result -Encoding utf8
    Write-Output ('Result saved: '+$result)
}
if(-not $report.passed){exit 2}
