param(
    [string]$Port = 'COM8',
    [switch]$EstopOnly
)

$ErrorActionPreference = 'Stop'

function Resolve-ArmPort([string]$preferred) {
    $avail = [System.IO.Ports.SerialPort]::GetPortNames()
    if ($avail -contains $preferred) { return $preferred }
    $pnp = Get-PnpDevice -Class Ports -PresentOnly -ErrorAction SilentlyContinue |
           Where-Object { $_.FriendlyName -match 'CH340|USB-SERIAL' } |
           Select-Object -First 1
    if ($pnp -and $pnp.FriendlyName -match '\((COM\d+)\)') {
        return $Matches[1]
    }
    return $preferred
}

$usePort = Resolve-ArmPort $Port
Write-Host ("Connecting to MSPM0G3507 on " + $usePort + " (115200 8N1)...")

$sp = New-Object System.IO.Ports.SerialPort $usePort, 115200, 'None', 8, 'One'
$sp.ReadTimeout = 100
$sp.WriteTimeout = 500
$sp.NewLine = "`r`n"
$sp.Open()

function Send-Wait([string]$cmd, [string]$expect, [int]$timeoutMs = 3000) {
    Write-Host (">>> " + $cmd)
    $sp.WriteLine($cmd)
    $sw = [Diagnostics.Stopwatch]::StartNew()
    $buf = ''
    $matched = $false
    while ($sw.ElapsedMilliseconds -lt $timeoutMs) {
        $chunk = ''
        try { $chunk = $sp.ReadExisting() } catch {}
        if ($chunk) {
            $buf += $chunk
            while ($buf.Contains("`n")) {
                $idx = $buf.IndexOf("`n")
                $ln = $buf.Substring(0, $idx).Trim()
                $buf = $buf.Substring($idx + 1)
                if ($ln) {
                    Write-Host ("[" + (Get-Date -Format 'HH:mm:ss') + "] " + $ln)
                    if ($expect -and $ln.StartsWith($expect)) { $matched = $true }
                }
            }
            if ($matched) { break }
        } else {
            Start-Sleep -Milliseconds 15
        }
    }
    return $matched
}

try {
    if ($EstopOnly) {
        [void](Send-Wait 'ESTOP' 'OK SAFE_IDLE' 1500)
        Write-Host 'ARM IS NOW IN SAFE IDLE.'
        return
    }

    if (-not (Send-Wait 'PING' 'PONG' 2000)) {
        Write-Host 'ERROR: MSPM0G3507 did not reply PONG. Check USB cable & COM port.'
        return
    }
    [void](Send-Wait 'ENABLE' 'SENSORS ' 3000)
    [void](Send-Wait 'BUS 2 140 650' 'OK ' 1500)
    if (-not (Send-Wait 'GOTO READY 2000' 'OK GOTO_DONE' 5000)) {
        Write-Host 'ERROR: GOTO READY did not finish cleanly.'
        return
    }
    if (-not (Send-Wait 'AUTO ON' 'OK AUTO=ON' 2000)) {
        Write-Host 'ERROR: AUTO ON did not start.'
        return
    }

    Write-Host '============================================================'
    Write-Host ' AUTO SORTING RUNNING! Press [Q] or [ESC] anytime for ESTOP '
    Write-Host '============================================================'

    $buf = ''
    $errStreak = 0
    $done = $false
    while (-not $done) {
        if ([Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true)
            if ($key.Key -eq 'Q' -or $key.Key -eq 'Escape' -or $key.Key -eq 'Spacebar') {
                Write-Host '>>> USER KEY ESTOP!'
                break
            }
        }
        $chunk = ''
        try { $chunk = $sp.ReadExisting() } catch {}
        if ($chunk) {
            $buf += $chunk
            while ($buf.Contains("`n")) {
                $idx = $buf.IndexOf("`n")
                $ln = $buf.Substring(0, $idx).Trim()
                $buf = $buf.Substring($idx + 1)
                if ($ln) {
                    Write-Host ("[" + (Get-Date -Format 'HH:mm:ss') + "] " + $ln)
                    if ($ln.StartsWith('EVT SORT_DONE') -or $ln.StartsWith('EVT ALIGN')) {
                        $errStreak = 0
                    }
                    if ($ln.StartsWith('ERR ID')) {
                        $errStreak++
                        if ($errStreak -ge 5) {
                            Write-Host 'ERROR: 5 consecutive bus servo errors; stopping safely.'
                            $done = $true
                            break
                        }
                    }
                    if ($ln.StartsWith('EVT AUTO_STOPPED')) {
                        Write-Host 'AUTO stopped by MCU.'
                        $done = $true
                        break
                    }
                }
            }
        } else {
            Start-Sleep -Milliseconds 20
        }
    }
}
finally {
    try {
        [void](Send-Wait 'AUTO OFF' 'OK AUTO=OFF' 800)
        [void](Send-Wait 'ESTOP' 'OK SAFE_IDLE' 1500)
    } catch {}
    if ($sp.IsOpen) { $sp.Close() }
    Write-Host 'Done. Arm is in SAFE IDLE.'
}
