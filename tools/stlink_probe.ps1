[CmdletBinding()]
param([ValidateSet('Offline', 'Adapter', 'Target')][string]$Mode = 'Adapter')
$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $false
$projectRoot = Split-Path -Parent $PSScriptRoot
$openocdRoot = Join-Path $PSScriptRoot 'downloads/openocd_f13e839'
$exe = Join-Path $openocdRoot 'bin/openocd.exe'
if (-not (Test-Path -LiteralPath $exe)) {
    throw 'Bundled OpenOCD is missing: tools/downloads/openocd_f13e839/bin/openocd.exe'
}
$logRoot = Join-Path $PSScriptRoot 'openocd/logs'
New-Item -ItemType Directory -Path $logRoot -Force | Out-Null
$logFile = Join-Path $logRoot ('probe_{0}_{1}.txt' -f $Mode.ToLowerInvariant(), (Get-Date -Format 'yyyyMMdd_HHmmss'))
$scriptDir = 'tools/downloads/openocd_f13e839/share/openocd/scripts'
if ($Mode -eq 'Adapter') {
    $arguments = @('-s', $scriptDir, '-f', 'interface/stlink.cfg', '-c',
        'transport select swd; adapter speed 100; gdb port disabled; tcl port disabled; telnet port disabled; init; shutdown')
    Write-Host 'Read ST-Link version. With no target wires, a target-connect error is expected.'
} else {
    $command = if ($Mode -eq 'Offline') {
        'noinit; echo MSPM0_OFFLINE_CONFIG_OK; shutdown'
    } else {
        'init; flash info 0; mdw 0xE000ED00 1; echo MSPM0_TARGET_DETECTED; shutdown'
    }
    $arguments = @('-s', $scriptDir, '-f', 'tools/openocd/mspm0_stlink.cfg', '-c', $command)
    if ($Mode -eq 'Target') {
        Write-Host 'Detect MSPM0 over SWD. No flash erase/program or factory reset.'
        Write-Host 'The TI target initialization can reset/wake the MCU through debug registers.'
        Write-Host 'Keep motors and K230 disconnected for this bench check.'
    }
}
Push-Location -LiteralPath $projectRoot
try {
    $output = @(& $exe @arguments 2>&1 | ForEach-Object { "$_" })
    $toolExit = $LASTEXITCODE
} finally {
    Pop-Location
}
$output | Set-Content -LiteralPath $logFile -Encoding utf8
$output | ForEach-Object { Write-Host $_ }
Write-Host "Log: $logFile"
$joined = $output -join "`n"
if ($Mode -eq 'Adapter') {
    if ($joined -match 'STLINK V2J(\d+)S(\d+)') {
        $jVersion = [int]$Matches[1]
        $sVersion = [int]$Matches[2]
        if ($jVersion -lt 32) {
            throw "Detected V2J${jVersion}S${sVersion}; this MSPM0 configuration needs access to AP4. Stop here for compatibility review."
        }
        Write-Host "ADAPTER_VERSION_OK: V2J${jVersion}S${sVersion}. This is not a successful target test."
        exit 0
    }
    throw 'Could not read the expected ST-Link V2 firmware version. Inspect the log.'
}
$marker = if ($Mode -eq 'Offline') { 'MSPM0_OFFLINE_CONFIG_OK' } else { 'MSPM0_TARGET_DETECTED' }
if ($toolExit -ne 0 -or $output -notcontains $marker) {
    throw "OpenOCD check failed (exit $toolExit). No firmware was programmed."
}
Write-Host "$marker (no firmware programmed)"
exit 0
