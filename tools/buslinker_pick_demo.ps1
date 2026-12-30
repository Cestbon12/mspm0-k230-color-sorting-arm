# Safe 3-axis BusLinker-V2.5 pick-and-lift demo (ID 1 Elbow, ID 2 Wrist, ID 3 Gripper).
# Uses verified 2026-12-03 poses at 7.0V; checks vin >= 5800mV and temp <= 65C before every step.
[CmdletBinding()]
param(
    [string]$Port = 'COM13',
    [switch]$Offline
)

$ErrorActionPreference = 'Stop'

function New-MovePacket([int]$Id, [int]$Pos, [int]$Ms) {
    if ($Id -lt 1 -or $Id -gt 3) { throw "Invalid ID $Id" }
    if ($Pos -lt 0 -or $Pos -gt 1000) { throw "Invalid pos $Pos" }
    if ($Ms -lt 600 -or $Ms -gt 5000) { throw "Invalid duration $Ms" }
    $pL = $Pos -band 255; $pH = ($Pos -shr 8) -band 255
    $tL = $Ms -band 255;  $tH = ($Ms -shr 8) -band 255
    $sum = ($Id + 7 + 1 + $pL + $pH + $tL + $tH) -band 255
    return ,([byte[]](0x55, 0x55, $Id, 7, 1, $pL, $pH, $tL, $tH, (255 - $sum)))
}

function New-UnloadPacket([int]$Id) {
    $sum = ($Id + 4 + 31 + 0) -band 255
    return ,([byte[]](0x55, 0x55, $Id, 4, 31, 0, (255 - $sum)))
}

function Query-Cmd($Serial, [int]$Id, [int]$Cmd) {
    if ($Serial.BytesToRead -gt 0) {
        $d = [byte[]]::new([Math]::Min(4096, $Serial.BytesToRead))
        $null = $Serial.Read($d, 0, $d.Length)
    }
    $sum = ($Id + 3 + $Cmd) -band 255
    $req = [byte[]](0x55, 0x55, $Id, 3, $Cmd, (255 - $sum))
    $Serial.Write($req, 0, $req.Length)
    $buf = [System.Collections.Generic.List[byte]]::new()
    $tmp = [byte[]]::new(128)
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    while ($sw.ElapsedMilliseconds -lt 140) {
        try { $n = $Serial.Read($tmp, 0, $tmp.Length) } catch [System.TimeoutException] { continue }
        for ($i = 0; $i -lt $n; $i++) { $buf.Add($tmp[$i]) }
        while ($buf.Count -ge 4) {
            if ($buf[0] -ne 0x55 -or $buf[1] -ne 0x55) { $buf.RemoveAt(0); continue }
            $len = [int]$buf[3]
            if ($len -lt 3 -or $len -gt 12) { $buf.RemoveAt(0); continue }
            $tot = $len + 3
            if ($buf.Count -lt $tot) { break }
            $s = 0; for ($k = 2; $k -lt ($tot - 1); $k++) { $s = ($s + $buf[$k]) -band 255 }
            if ($buf[$tot - 1] -ne (255 - $s)) { $buf.RemoveAt(0); continue }
            $f = [byte[]]::new($tot); $buf.CopyTo(0, $f, 0, $tot); $buf.RemoveRange(0, $tot)
            if ($len -gt 3 -and $f[2] -eq $Id -and $f[4] -eq $Cmd) { return ,$f }
        }
    }
    return $null
}

function Read-AllState($Serial) {
    $out = @{}
    foreach ($id in 1,2,3) {
        $p = Query-Cmd $Serial $id 28
        $v = Query-Cmd $Serial $id 27
        $t = Query-Cmd $Serial $id 26
        if (-not $p -or -not $v -or -not $t) { throw "ID $id did not reply to health check. Aborting demo." }
        $pos = [int]$p[5] + ([int]$p[6] -shl 8); if ($pos -ge 32768) { $pos -= 65536 }
        $vin = [int]$v[5] + ([int]$v[6] -shl 8)
        $temp = [int]$t[5]
        if ($vin -lt 5800) { throw "ID $id under-voltage ($vin mV < 5800 mV). Check 7.0V power switch!" }
        if ($temp -gt 65)  { throw "ID $id over-temp ($temp C > 65 C). Stopping to cool down!" }
        $out["id$id"] = [ordered]@{ pos = $pos; vin = $vin; temp = $temp }
    }
    return $out
}

function Format-State($State) {
    return ("ID1={0}({1}mV,{2}C) | ID2={3}({4}mV,{5}C) | ID3={6}({7}mV,{8}C)" -f `
        $State['id1'].pos, $State['id1'].vin, $State['id1'].temp, `
        $State['id2'].pos, $State['id2'].vin, $State['id2'].temp, `
        $State['id3'].pos, $State['id3'].vin, $State['id3'].temp)
}

if ($Offline) {
    $m = New-MovePacket 2 215 1200
    $hex = (($m | ForEach-Object { $_.ToString('X2') }) -join ' ')
    if ($hex -ne '55 55 02 07 01 D7 00 B0 04 6A') { throw "Vector mismatch: $hex" }
    $u = New-UnloadPacket 3
    $uhex = (($u | ForEach-Object { $_.ToString('X2') }) -join ' ')
    if ($uhex -ne '55 55 03 04 1F 00 D9') { throw "Unload mismatch: $uhex" }
    Write-Host "OFFLINE_PASS"
    exit 0
}

$steps = @(
    @{ Name = '1_ReadyOpen';   Moves = @(@{ id = 1; pos = 272; ms = 1400 }, @{ id = 2; pos = 82; ms = 1400 }, @{ id = 3; pos = 235; ms = 1000 }); WaitMs = 1700 },
    @{ Name = '2_LowerGrasp';  Moves = @(@{ id = 1; pos = 430; ms = 1800 }, @{ id = 2; pos = 82; ms = 1800 }); WaitMs = 2100 },
    @{ Name = '3_CloseGrip';   Moves = @(@{ id = 3; pos = 365; ms = 1200 }); WaitMs = 1500 },
    @{ Name = '4_LiftHold';    Moves = @(@{ id = 1; pos = 272; ms = 1800 }, @{ id = 2; pos = 82; ms = 1800 }); WaitMs = 2100 },
    @{ Name = '5_LowerPlace';  Moves = @(@{ id = 1; pos = 430; ms = 1800 }, @{ id = 2; pos = 82; ms = 1800 }); WaitMs = 2100 },
    @{ Name = '6_ReleaseOpen'; Moves = @(@{ id = 3; pos = 235; ms = 1000 }); WaitMs = 1300 },
    @{ Name = '7_ReturnReady'; Moves = @(@{ id = 1; pos = 272; ms = 1500 }, @{ id = 2; pos = 82; ms = 1500 }); WaitMs = 1800 }
)

$serial = [System.IO.Ports.SerialPort]::new($Port, 115200, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$serial.Handshake = [System.IO.Ports.Handshake]::None
$serial.DtrEnable = $false; $serial.RtsEnable = $false; $serial.ReadTimeout = 50; $serial.WriteTimeout = 50
$log = [System.Collections.Generic.List[object]]::new()

try {
    $serial.Open()
    $st = Read-AllState $serial
    Write-Host ("START         : " + (Format-State $st))
    $log.Add([ordered]@{ step = 'START'; state = $st })

    foreach ($step in $steps) {
        foreach ($mv in $step.Moves) {
            $pkt = New-MovePacket $mv.id $mv.pos $mv.ms
            $serial.Write($pkt, 0, $pkt.Length)
            Start-Sleep -Milliseconds 15
        }
        Start-Sleep -Milliseconds $step.WaitMs
        $st = Read-AllState $serial
        Write-Host ("{0,-14}: {1}" -f $step.Name, (Format-State $st))
        $log.Add([ordered]@{ step = $step.Name; state = $st })
    }

    # Unload ID 3 gripper when idle to prevent holding-current heating
    $un = New-UnloadPacket 3
    $serial.Write($un, 0, $un.Length)
    Start-Sleep -Milliseconds 80
    Write-Host "DONE          : Gripper ID 3 unloaded (cool idle)."

    $logFile = Join-Path $PSScriptRoot ('buslinker_logs\' + (Get-Date -Format 'yyyyMMdd_HHmmss_fff') + '_pick_demo.json')
    [System.IO.File]::WriteAllText($logFile, ($log | ConvertTo-Json -Depth 6), [System.Text.UTF8Encoding]::new($false))
    Write-Host "Log: $logFile"
} finally {
    if ($serial.IsOpen) { $serial.Close() }
    $serial.Dispose()
}
