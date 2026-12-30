param(
    [ValidatePattern('^COM[0-9]+$')][string]$Port='COM5',
    [ValidateRange(15,300)][int]$WaitSeconds=120,
    [switch]$Offline
)
# Observe one manual boot attempt. Only CONNECTION/GET_DEVICE_INFO may be sent.
# Never changes DTR/RTS, resets hardware, sends a password, accesses memory or motion.
$ErrorActionPreference='Stop'

function Get-BootCrc([byte[]]$Bytes) {
    [uint32]$value=[uint32]::MaxValue
    foreach($item in $Bytes) {
        $value=$value -bxor [uint32]$item
        for($bit=0;$bit -lt 8;$bit++) {
            if($value -band 1){$value=($value -shr 1) -bxor [uint32]3988292384}
            else{$value=$value -shr 1}
        }
    }
    return $value
}

function Find-BootInfo([byte[]]$Bytes) {
    # Search across fragmented input and optional ACK + UNKNOWN_COMMAND replies.
    for($index=0;$index -le $Bytes.Length-33;$index++) {
        if($Bytes[$index] -ne 0 -or $Bytes[$index+1] -ne 8 -or
           $Bytes[$index+2] -ne 25 -or $Bytes[$index+3] -ne 0 -or
           $Bytes[$index+4] -ne 0x31){continue}
        [byte[]]$frame=$Bytes[$index..($index+32)]
        if((Get-BootCrc $frame[4..28]) -ne [BitConverter]::ToUInt32($frame,29)){continue}
        return [pscustomobject]@{
            hex=[Convert]::ToHexString($frame)
            max_buffer_bytes=[BitConverter]::ToUInt16($frame,15)
        }
    }
    return $null
}

function Test-BootTimeDrop([uint32]$Previous,[uint32]$Current) {
    # Reject normal uint32 uptime wrap as evidence of a reset.
    return ([uint64]$Previous -gt ([uint64]$Current+1000) -and
            ([uint64]$Previous-[uint64]$Current) -lt 2147483648)
}

[byte[]]$connection=0x80,1,0,0x12,0x3a,0x61,0x44,0xde
[byte[]]$getInfo=0x80,1,0,0x19,0xb2,0xb8,0x96,0x49
if((Get-BootCrc ([byte[]]@(0x12))) -ne [BitConverter]::ToUInt32($connection,4) -or
   (Get-BootCrc ([byte[]]@(0x19))) -ne [BitConverter]::ToUInt32($getInfo,4)) {
    throw 'CRC wire vector self-check failed; no port opened.'
}
if($Offline) {
    $parseTokens=$null;$parseErrors=$null
    $null=[Management.Automation.Language.Parser]::ParseFile($PSCommandPath,[ref]$parseTokens,[ref]$parseErrors)
    if($parseErrors.Count){throw 'PowerShell parse check failed'}
    [byte[]]$sample=[Convert]::FromHexString('000819003100010001000000000100C0066001002001000000010000004961578C')
    $decoded=Find-BootInfo $sample
    if($null -eq $decoded -or $decoded.max_buffer_bytes -ne 1728){throw 'Official device-info decode failed'}
    [byte[]]$prefix=[Convert]::FromHexString('000802003B060DA7F76B')
    if($null -eq (Find-BootInfo ([byte[]]($prefix+$sample)))){throw 'Prefixed response decode failed'}
    if($null -ne (Find-BootInfo $sample[0..31])){throw 'Truncated response accepted'}
    [byte[]]$corrupt=$sample.Clone();$corrupt[18]=$corrupt[18] -bxor 1
    if($null -ne (Find-BootInfo $corrupt)){throw 'Bad response CRC accepted'}
    if(-not (Test-BootTimeDrop 53000 1000) -or (Test-BootTimeDrop 53000 54000) -or
       (Test-BootTimeDrop 4294967200 100)){throw 'Uptime reset/wrap checks failed'}
    Write-Output 'OFFLINE PASS: syntax, TI wire CRC vectors, device info, prefix/fragment/CRC rejection, uptime reset/wrap. No port opened.'
    exit 0
}

$trace=[Collections.Generic.List[object]]::new()
$traceState=@{characters=0;truncated=$false}
$clock=[Diagnostics.Stopwatch]::StartNew()
$report=[ordered]@{
    timestamp=[DateTimeOffset]::Now.ToString('o');port=$Port;status='NOT_STARTED'
    baseline_ms=$null;baseline_line=$null;evidence_line=$null;device_info=$null
    ready_shown=$false;commands=@('CONNECTION 0x12','GET_DEVICE_INFO 0x19')
    password_sent=$false;memory_operations=$false;motion_commands_sent=$false
    automatic_reset=$false;dtr=$false;rts=$false;error=$null
    trace_truncated=$false;trace_policy='most_recent_entries';trace=@()
}
function Get-TraceDropIndex {
    for($i=0;$i -lt $trace.Count;$i++) {
        if($trace[$i].event -in @('RX','TX_CONNECTION')){return $i}
    }
    for($i=0;$i -lt $trace.Count;$i++) {
        if($trace[$i].event -notin @('PORT_OPEN','BASELINE_CONFIRMED',
            'APP_RESTARTED_BANNER','APP_RESTARTED_UPTIME_DROP','BSL_CONFIRMED','ERROR')){return $i}
    }
    return -1
}
function Add-Trace([string]$Event,[int]$Baud,[string]$Hex='',[string]$Detail='') {
    $entry=[ordered]@{t_ms=[int64]$clock.ElapsedMilliseconds;
        timestamp=[DateTimeOffset]::Now.ToString('o');event=$Event;baud=$Baud}
    if($Hex){$entry.raw_hex=$Hex}
    if($Detail){$entry.detail=$Detail.Substring(0,[Math]::Min(220,$Detail.Length))}
    $cost=($entry | ConvertTo-Json -Compress).Length+1
    # Ring buffer: a long wait must not fill the log before the boot event.
    while($trace.Count -gt 0 -and $traceState.characters+$cost -gt 5900) {
        $dropIndex=Get-TraceDropIndex
        if($dropIndex -lt 0){break}
        $traceState.characters-=($trace[$dropIndex] | ConvertTo-Json -Compress).Length+1
        $trace.RemoveAt($dropIndex);$traceState.truncated=$true
    }
    if($traceState.characters+$cost -le 5900){$trace.Add($entry);$traceState.characters+=$cost}
    else{$traceState.truncated=$true}
}
function Receive-Bytes([IO.Ports.SerialPort]$Serial) {
    if($Serial.BytesToRead -le 0){return ,([byte[]]@())}
    [byte[]]$buffer=[byte[]]::new([Math]::Min(256,$Serial.BytesToRead))
    $count=$Serial.Read($buffer,0,$buffer.Length)
    if($count -eq $buffer.Length){return ,$buffer}
    return ,([byte[]]$buffer[0..($count-1)])
}
function Send-Probe([IO.Ports.SerialPort]$Serial,[byte[]]$Bytes,[string]$Event) {
    # Private allow-list, independent of any reply content.
    $hex=[Convert]::ToHexString($Bytes)
    if($hex -ne '800100123A6144DE' -and $hex -ne '80010019B2B89649') {
        throw 'Observer send allow-list rejected bytes'
    }
    $Serial.Write($Bytes,0,$Bytes.Length)
    Add-Trace $Event 9600 $hex
}

$serial=$null
$safePattern='^STATUS ms=(\d+) online=\d+ seq=\d+ target=[A-Z]+ ok=\d+ bad=\d+ drop=\d+ motion=0 armed=0 bus=0$'
$lineBuffer=''
$baseline=$false
[uint32]$lastAppMs=0
$lastReceive=0L
$mode='APP'
$phaseStart=0L
$nextConnect=0L
$infoSentAt=-1L
$bslBytes=[Collections.Generic.List[byte]]::new()
try {
    $serial=[IO.Ports.SerialPort]::new($Port,115200,[IO.Ports.Parity]::None,8,[IO.Ports.StopBits]::One)
    $serial.Handshake=[IO.Ports.Handshake]::None
    $serial.DtrEnable=$false;$serial.RtsEnable=$false
    $serial.ReadTimeout=100;$serial.WriteTimeout=1000
    $serial.Open();$report.status='WAITING_BASELINE'
    Add-Trace 'PORT_OPEN' 115200
    Write-Output ('Waiting for safe old-application STATUS on '+$Port+'. Do not press buttons yet.')
    while($clock.Elapsed.TotalSeconds -lt $WaitSeconds) {
        [byte[]]$received=Receive-Bytes $serial
        $now=[int64]$clock.ElapsedMilliseconds
        if($received.Length) {
            $lastReceive=$now
            Add-Trace 'RX' $serial.BaudRate ([Convert]::ToHexString($received))
            if($mode -eq 'APP') {
                $lineBuffer+=[Text.Encoding]::ASCII.GetString($received)
                while(($newline=$lineBuffer.IndexOf("`n")) -ge 0) {
                    $line=$lineBuffer.Substring(0,$newline).TrimEnd("`r")
                    $lineBuffer=$lineBuffer.Substring($newline+1)
                    if($baseline -and $line -match '^MSPM0G3507 robot bench v[^\r\n]*$') {
                        $report.status='APP_RESTARTED';$report.evidence_line=$line
                        Add-Trace 'APP_RESTARTED_BANNER' 115200 '' $line
                        break
                    }
                    if($line -match $safePattern) {
                        [uint32]$current=[uint32]$Matches[1]
                        if(-not $baseline) {
                            $baseline=$true;$lastAppMs=$current
                            $report.baseline_ms=$current;$report.baseline_line=$line
                            $report.status='OBSERVING';$report.ready_shown=$true
                            Add-Trace 'BASELINE_CONFIRMED' 115200 '' $line
                            Write-Output ('BASELINE: '+$line)
                            Write-Output 'READY_ONE_BOOT_OBSERVATION: motor power OFF. Hold BSL, tap/release NRST, wait 1s, release BSL. One attempt only; no Enter.'
                        } else {
                            if(Test-BootTimeDrop $lastAppMs $current) {
                                $report.status='APP_RESTARTED';$report.evidence_line=$line
                                Add-Trace 'APP_RESTARTED_UPTIME_DROP' 115200 '' $line
                                break
                            }
                            $lastAppMs=$current
                        }
                    }
                }
                if($lineBuffer.Length -gt 1024){$lineBuffer=$lineBuffer.Substring($lineBuffer.Length-1024)}
            } else {
                $bslBytes.AddRange($received)
                if($bslBytes.Count -gt 1024){$bslBytes.RemoveRange(0,$bslBytes.Count-512)}
                $info=Find-BootInfo $bslBytes.ToArray()
                if($null -ne $info) {
                    $report.status='BSL_CONFIRMED';$report.device_info=$info
                    Add-Trace 'BSL_CONFIRMED' 9600 $info.hex
                    break
                }
                if($infoSentAt -lt 0 -and $received -contains [byte]0) {
                    Send-Probe $serial $getInfo 'TX_GET_DEVICE_INFO'
                    $infoSentAt=$now
                }
            }
        }
        if($report.status -eq 'APP_RESTARTED'){break}
        if(-not $baseline -and $now -ge 12000) {
            $report.status='BASELINE_NOT_CONFIRMED'
            Add-Trace 'BASELINE_TIMEOUT_NO_READY' 115200
            break
        }
        if($baseline -and $mode -eq 'APP' -and $now-$lastReceive -ge 1800) {
            # Keep the same open port. No DiscardInBuffer: preserve delayed bytes.
            $serial.BaudRate=9600;$mode='BSL';$phaseStart=$now
            $nextConnect=$now;$infoSentAt=-1;$bslBytes.Clear();$lineBuffer=''
            Add-Trace 'SWITCH_TO_BSL_AFTER_SILENCE' 9600
        }
        if($mode -eq 'BSL') {
            if($now-$phaseStart -ge 6000) {
                $serial.BaudRate=115200;$mode='APP';$lastReceive=$now;$lineBuffer=''
                Add-Trace 'RETURN_TO_APP_LISTEN' 115200
            } else {
                if($infoSentAt -ge 0 -and $now-$infoSentAt -ge 1000) {
                    $infoSentAt=-1;$nextConnect=$now
                }
                if($infoSentAt -lt 0 -and $now -ge $nextConnect) {
                    Send-Probe $serial $connection 'TX_CONNECTION'
                    $nextConnect=$now+350
                }
            }
        }
        Start-Sleep -Milliseconds 20
    }
    if($report.status -eq 'OBSERVING'){$report.status='INCONCLUSIVE'}
    Write-Output ('RESULT: '+$report.status)
    if($report.evidence_line){Write-Output ('EVIDENCE: '+$report.evidence_line)}
    if($report.status -eq 'BSL_CONFIRMED') {
        Write-Output ('DEVICE_INFO_CRC_OK: '+$report.device_info.hex)
    }
} catch {
    $report.status='ERROR'
    $message=$_.Exception.Message
    $report.error=$message.Substring(0,[Math]::Min(512,$message.Length))
    Add-Trace 'ERROR' $(if($null -ne $serial){$serial.BaudRate}else{0}) '' $report.error
    Write-Output ('ERROR: '+$report.error)
} finally {
    if($null -ne $serial) {
        try {
            if($serial.IsOpen){$serial.Close()}
            $serial.Dispose()
        } catch {
            $report.status='ERROR'
            $message=$_.Exception.Message
            $report.error=$message.Substring(0,[Math]::Min(512,$message.Length))
            Add-Trace 'ERROR' 0 '' ('Port cleanup: '+$report.error)
        }
    }
    $report.trace_truncated=$traceState.truncated
    $report.trace=$trace.ToArray()
    $json=$report | ConvertTo-Json -Depth 7 -Compress
    while([Text.Encoding]::UTF8.GetByteCount($json) -gt 8192 -and $trace.Count) {
        $dropIndex=Get-TraceDropIndex
        if($dropIndex -lt 0){break}
        $trace.RemoveAt($dropIndex);$report.trace=$trace.ToArray()
        $report.trace_truncated=$true
        $json=$report | ConvertTo-Json -Depth 7 -Compress
    }
    $folder=Join-Path $PSScriptRoot 'bsl_direct_logs'
    $null=New-Item -ItemType Directory -Path $folder -Force
    $path=Join-Path $folder ((Get-Date -Format 'yyyyMMdd_HHmmss')+'_boot_observe.json')
    [IO.File]::WriteAllText($path,$json,[Text.UTF8Encoding]::new($false))
    Write-Output ('Report (<=8KiB): '+$path)
}
if($report.status -in @('APP_RESTARTED','BSL_CONFIRMED')){exit 0}
exit 2
