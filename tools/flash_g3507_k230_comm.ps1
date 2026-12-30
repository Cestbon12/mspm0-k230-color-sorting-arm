param(
    [switch]$Program,
    [switch]$SkipProbe,
    [ValidatePattern('^COM[1-9][0-9]*$')][string]$Port
)
# MSPM0G3507 <-> K230 bidirectional UART test firmware flasher (MAIN-only, preserves NONMAIN).
# With no switch: OFFLINE settings check on COM9999 (no hardware accessed).
# With -Program: read-only BSL probe first, then TI DSS MAIN-only flash + automatic verify.
$ErrorActionPreference = 'Stop'
$ExpectedHexSha256 = '295D422816553423C18742CEF0957D9C9C7C8E65131D41433D1425BE5EAD0677'
try {
    $config = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'uniflash/config.json') -Raw | ConvertFrom-Json
    $root = Split-Path $PSScriptRoot -Parent
    $hex = Join-Path $root 'firmware/g3507_k230_comm_test/Objects/g3507_k230_comm_test.hex'
    $ccxml = Join-Path $PSScriptRoot 'uniflash/MSPM0G3507_BSL.ccxml'
    $ccsBase = Join-Path $config.uniflash_root 'deskdb/content/TICloudAgent/win/ccs_base'
    $dslite = Join-Path $ccsBase 'DebugServer/bin/DSLite.exe'
    if (-not (Test-Path -LiteralPath $dslite -PathType Leaf)) { throw 'TI UniFlash not found. Check tools/uniflash/config.json.' }
    if ((Get-FileHash -LiteralPath $hex -Algorithm SHA256).Hash -ne $ExpectedHexSha256) {
        throw 'HEX SHA-256 differs from the reviewed g3507_k230_comm_test image. Re-inspect and re-confirm before flashing.'
    }
    & python -B (Join-Path $PSScriptRoot 'hex_image.py') $hex --sha256 $ExpectedHexSha256
    if ($LASTEXITCODE -ne 0) { throw 'MAIN-only Intel HEX audit failed.' }
    if ((Get-FileHash -LiteralPath $ccxml -Algorithm SHA256).Hash -ne $config.ccxml_sha256) {
        throw 'MSPM0G3507_BSL.ccxml changed. Re-check target configuration before programming.'
    }
    if ($config.bsl_baud -ne 9600) { throw 'Unexpected BSL baud rate.' }

    $env:PATH = (Join-Path $ccsBase 'common/bin') + ';' + $env:PATH
    if (-not $env:TI_APPDATA_DIR) {
        $env:TI_APPDATA_DIR = Join-Path $env:LOCALAPPDATA 'TI/UniFlash971Engine'
    }
    [void](New-Item -ItemType Directory -Path $env:TI_APPDATA_DIR -Force)
    $logDir = Join-Path $PSScriptRoot 'uniflash/logs'
    [void](New-Item -ItemType Directory -Path $logDir -Force)

    $ports = [System.IO.Ports.SerialPort]::GetPortNames()
    $targetPort = 'COM9999'
    if ($Program) {
        if (-not $Port) { $Port = Read-Host 'Enter the actual CH340 COM port (e.g. COM8)' }
        if ($Port -notmatch '^COM[1-9][0-9]*$') { throw 'A valid COM port is required.' }
        $targetPort = $Port.ToUpperInvariant()
    }
    if (-not $Program -and $ports -contains 'COM9999') { throw 'Offline test port exists; refusing test.' }

    if (-not $Program) {
        $cliArgs = @(
            'flash', '--config', $ccxml,
            '--setting', ('ComPortTextField=' + $targetPort),
            '--setting', 'UARTSpeedSelection=1',
            '--setting', 'EraseSettingSelection=1',
            '--setting', 'VerifySettingSelection=0',
            '--timeout', '90',
            '--list-settings', '.*'
        )
        Write-Host 'OFFLINE CHECK ONLY: COM9999, no image programmed, no board operations.'
        & $dslite @cliArgs 2>&1 | Tee-Object -FilePath (Join-Path $logDir 'offline_settings_k230_comm.txt')
        if ($LASTEXITCODE -ne 0) { throw ('TI offline check failed: ' + $LASTEXITCODE) }
        Write-Host 'PASS: HEX SHA-256, MAIN-only audit, CCXML SHA-256, and UniFlash offline settings verified.'
        exit 0
    }

    if ($ports -notcontains $targetPort) { throw ($targetPort + ' is not connected.') }
    $java = Join-Path $config.uniflash_root 'jre/bin/java.exe'
    if (-not (Test-Path -LiteralPath $java)) { $java = (Get-Command java.exe -ErrorAction Stop).Source }
    $stage = Join-Path ([IO.Path]::GetTempPath()) ('g3507_k230_comm_' + [guid]::NewGuid().ToString('N'))
    if ($stage -match '[^\x00-\x7F]') { throw 'An ASCII temporary directory is required by TI DSS.' }
    [void](New-Item -ItemType Directory -Path $stage)
    $stageJs = Join-Path $stage 'manual_bsl_dss.js'
    $stageTarget = Join-Path $stage 'target.ccxml'
    $stageHex = Join-Path $stage 'g3507_k230_comm_test.hex'
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'uniflash/manual_bsl_dss.js') -Destination $stageJs
    Copy-Item -LiteralPath $ccxml -Destination $stageTarget
    Copy-Item -LiteralPath $hex -Destination $stageHex
    if ((Get-FileHash -LiteralPath $stageHex -Algorithm SHA256).Hash -ne $ExpectedHexSha256 -or
        (Get-FileHash -LiteralPath $stageTarget -Algorithm SHA256).Hash -ne $config.ccxml_sha256) {
        throw 'Staging checksum mismatch.'
    }
    $classpath = (Join-Path $ccsBase 'DebugServer/packages/ti/dss/java/js.jar') + ';' +
        (Join-Path $ccsBase 'DebugServer/packages/ti/dss/java/dss.jar')
    $env:PATH = (Join-Path $ccsBase 'DebugServer/bin') + ';' + $env:PATH
    $stamp = Get-Date -Format 'yyyyMMdd_HHmmss_fff'
    $probePath = Join-Path $logDir ('g3507_k230_probe_' + $stamp + '.json')

    if (-not $SkipProbe) {
        Write-Host 'Step 1: Read-only BSL Device Info + CRC preflight (no erase/write).'
        & powershell.exe -NoProfile -File (Join-Path $PSScriptRoot 'bsl_probe_ps5.ps1') -Port $targetPort -WaitSeconds 60 -ReportPath $probePath
        if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath $probePath)) {
            throw 'Read-only BSL preflight failed. Programming did not start.'
        }
        $probeResult = Get-Content -LiteralPath $probePath -Raw | ConvertFrom-Json
        if ($probeResult.status -ne 'BSL_CONFIRMED' -or $probeResult.port -ne $targetPort) {
            throw 'No valid BSL Device Info and CRC on the selected port. Programming did not start.'
        }
    }

    Write-Host "Step 2: MAIN-only flash on $targetPort (MSPM0G3507, 9600 8N1, NONMAIN preserved)."
    $logPath = Join-Path $logDir ('g3507_k230_flash_' + $stamp + '.txt')
    $prevEap = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try {
        & $java '-Dfile.encoding=UTF-8' '-cp' $classpath org.mozilla.javascript.tools.shell.Main $stageJs $stageTarget $stageHex $targetPort program 2>&1 | Tee-Object -FilePath $logPath
        $code = $LASTEXITCODE
    } finally {
        $ErrorActionPreference = $prevEap
    }
    Write-Host ('Flash log: ' + $logPath)
    $crcOk = Select-String -LiteralPath $logPath -Pattern 'Verifying memory at : 0x0 is match with the expected CRC value' -Quiet
    $progOk = Select-String -LiteralPath $logPath -Pattern 'Number of bytes programmed:\s*5288\s*bytes' -Quiet
    $tiSuccess = Select-String -LiteralPath $logPath -Pattern '^TI_PROGRAM_SUCCESS$' -Quiet
    if (-not ($tiSuccess -or ($crcOk -and $progOk))) {
        throw ('TI tool exited with code ' + $code + '. Keep the log and do not retry blindly.')
    }
    Write-Host 'PASS: MAIN-only flash and chip CRC verification succeeded.'
} catch {
    Write-Host ('ERROR: ' + $_.Exception.Message)
    exit 1
}
