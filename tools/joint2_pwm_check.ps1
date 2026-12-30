param([string]$Port='COM5')
# Identification and startup-OFF check only: no JOINT2/PWM/ARM/MOVE command.
$ErrorActionPreference='Stop'
$serial=[IO.Ports.SerialPort]::new($Port,115200,[IO.Ports.Parity]::None,8,[IO.Ports.StopBits]::One)
$serial.DtrEnable=$false
$serial.RtsEnable=$false
$serial.Handshake=[IO.Ports.Handshake]::None
$serial.WriteTimeout=1000
$received=[Text.StringBuilder]::new()
$passed=$false
$failure=$null
$sent=$false
function Receive-Until([string]$Pattern,[int]$Seconds,[string]$AlsoPattern='') {
    $part=[Text.StringBuilder]::new()
    $timer=[Diagnostics.Stopwatch]::StartNew()
    while($timer.Elapsed.TotalSeconds -lt $Seconds) {
        $chunk=$serial.ReadExisting()
        if($chunk){[void]$part.Append($chunk);[void]$received.Append($chunk);Write-Host -NoNewline $chunk}
        if($part.ToString() -match $Pattern -and
           (-not $AlsoPattern -or $part.ToString() -match $AlsoPattern)){return $part.ToString()}
        Start-Sleep -Milliseconds 30
    }
    throw ('Timeout waiting for '+$Pattern)
}
try {
    $serial.Open()
    $null=Receive-Until '(?m)^JOINT2PWM status=OFF pin=PB19 us=0 lease_ms=2000 bus=0 k230=0 ms=\d+ errors=\d+ invalid=\d+\r?\n' 6
    $serial.Write("`r`nPING`r`nSTATUS`r`n")
    $sent=$true
    $reply=Receive-Until '(?m)^JOINT2PWM status=OFF pin=PB19 us=0 lease_ms=2000 bus=0 k230=0 ms=\d+ errors=\d+ invalid=\d+\r?\n' 3 '(?m)^PONG MSPM0G3507 JOINT2PWM\r?$'
    if($reply -notmatch '(?m)^PONG MSPM0G3507 JOINT2PWM\r?$'){throw 'Expected JOINT2PWM PONG was not received'}
    $passed=$true
    Write-Host 'PASS: single PB19 firmware running; PWM remains OFF; no movement command sent.'
} catch {
    $failure=$_.Exception.Message
    Write-Host ('FAIL: '+$failure)
} finally {
    if($serial.IsOpen){$serial.Close()}
    $serial.Dispose()
}
@{timestamp=[DateTimeOffset]::Now.ToString('o');port=$Port;passed=$passed;
  commands_sent=$(if($sent){@('PING','STATUS')}else{@()});pwm_command_sent=$false;failure=$failure;transcript=$received.ToString()} |
    ConvertTo-Json -Depth 4 | Set-Content -LiteralPath (Join-Path $PSScriptRoot 'last_joint2_pwm_check.json') -Encoding utf8
if(-not $passed){exit 1}
