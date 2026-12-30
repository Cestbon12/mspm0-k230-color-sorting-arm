param(
    [switch]$Program,
    [ValidatePattern('^COM[1-9][0-9]*$')][string]$Port
)
# With no switch: OFFLINE settings check, COM9999, no image arguments.
# -Program: interactive MAIN-only first flashing using TI's official DSLite.
$ErrorActionPreference = 'Stop'
try {
    $config = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'uniflash/config.json') -Raw | ConvertFrom-Json
    $root = Split-Path $PSScriptRoot -Parent
    $hex = Join-Path $root 'firmware/keil/Objects/robot_mspm0.hex'
    $ccxml = Join-Path $PSScriptRoot 'uniflash/MSPM0G3507_BSL.ccxml'
    $ccsBase = Join-Path $config.uniflash_root 'deskdb/content/TICloudAgent/win/ccs_base'
    $dslite = Join-Path $ccsBase 'DebugServer/bin/DSLite.exe'
    if (-not (Test-Path -LiteralPath $dslite -PathType Leaf)) { throw 'TI UniFlash not found. Check uniflash/config.json.' }
    if ((Get-FileHash -LiteralPath $hex -Algorithm SHA256).Hash -ne $config.firmware_sha256) {
        throw 'HEX differs from the checked first-bring-up image. Recheck MAIN-only addresses and motion defaults before updating its hash.'
    }
    & python -B (Join-Path $PSScriptRoot 'hex_image.py') $hex --sha256 $config.firmware_sha256
    if ($LASTEXITCODE -ne 0) { throw 'MAIN-only Intel HEX audit failed.' }
    if ((Get-FileHash -LiteralPath $ccxml -Algorithm SHA256).Hash -ne $config.ccxml_sha256) {
        throw 'Target configuration changed. Recheck before programming.'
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
        if (-not $Port) { $Port = Read-Host 'Enter the actual CH340 port (COM number)' }
        if ($Port -notmatch '^COM[1-9][0-9]*$') { throw 'A valid CH340 COM number is required.' }
        $targetPort = $Port.ToUpperInvariant()
    }
    if (-not $Program -and $ports -contains 'COM9999') { throw 'Offline test port exists; refusing test.' }
    $cliArgs = @('flash','--config',$ccxml,
        '--setting',('ComPortTextField=' + $targetPort),
        '--setting','UARTSpeedSelection=1',
        '--setting','EraseSettingSelection=1',
        '--setting','VerifySettingSelection=0',
        '--timeout','90')
    if (-not $Program) {
        $cliArgs += @('--list-settings','.*')
        Write-Host 'OFFLINE CHECK ONLY: COM9999, no image, no board operations.'
        & $dslite @cliArgs 2>&1 | Tee-Object -FilePath (Join-Path $logDir 'offline_settings.txt')
        if ($LASTEXITCODE -ne 0) { throw ('TI offline check failed: ' + $LASTEXITCODE) }
        Write-Host 'PASS: offline settings accepted. Hardware has not been programmed.'
        exit 0
    }
    if ($ports -notcontains $targetPort) { throw ($targetPort + ' is not connected. Check USB or the port in config.json.') }
    # Warm up TI DSS before the user invokes BSL; CLI cold startup can exceed 10s.
    # DSS uses the same TI driver; a short ASCII staging path avoids its legacy path conversion.
    $java = Join-Path $config.uniflash_root 'jre/bin/java.exe'
    if (-not (Test-Path -LiteralPath $java)) { $java = (Get-Command java.exe -ErrorAction Stop).Source }
    $stage = Join-Path ([IO.Path]::GetTempPath()) ('robot_mspm0_' + [guid]::NewGuid().ToString('N'))
    if ($stage -match '[^\x00-\x7F]') { throw 'An ASCII temporary directory is required by TI DSS.' }
    [void](New-Item -ItemType Directory -Path $stage)
    $stageJs = Join-Path $stage 'manual_bsl_dss.js'
    $stageTarget = Join-Path $stage 'target.ccxml'
    $stageHex = Join-Path $stage 'robot.hex'
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'uniflash/manual_bsl_dss.js') -Destination $stageJs
    Copy-Item -LiteralPath $ccxml -Destination $stageTarget
    Copy-Item -LiteralPath $hex -Destination $stageHex
    if ((Get-FileHash -LiteralPath $stageHex -Algorithm SHA256).Hash -ne $config.firmware_sha256 -or
        (Get-FileHash -LiteralPath $stageTarget -Algorithm SHA256).Hash -ne $config.ccxml_sha256) { throw 'Staging checksum mismatch.' }
    $classpath = (Join-Path $ccsBase 'DebugServer/packages/ti/dss/java/js.jar') + ';' +
        (Join-Path $ccsBase 'DebugServer/packages/ti/dss/java/dss.jar')
    $env:PATH = (Join-Path $ccsBase 'DebugServer/bin') + ';' + $env:PATH
    $stamp = Get-Date -Format 'yyyyMMdd_HHmmss_fff'
    $probePath = Join-Path $logDir ('probe_' + $stamp + '.json')
    Write-Host 'First BSL entry checks Device Info and CRC only. Keep the board on USB power alone.'
    & pwsh.exe -NoProfile -File (Join-Path $PSScriptRoot 'bsl_probe.ps1') -Port $targetPort -WaitSeconds 45 -ReportPath $probePath
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath $probePath)) {
        throw 'Read-only BSL preflight failed. Programming did not start.'
    }
    $probeResult = Get-Content -LiteralPath $probePath -Raw | ConvertFrom-Json
    if ($probeResult.status -ne 'BSL_CONFIRMED' -or $probeResult.port -ne $targetPort) {
        throw 'No valid BSL Device Info and CRC on the selected port. Programming did not start.'
    }
    Write-Host '主控：MSPM0G3507；USB 串口：' $targetPort '；BSL：9600 8N1'
    Write-Host '本次只写入 MAIN 固件 robot bench v2.3，动作关闭。'
    Write-Host '先关闭 UniFlash 窗口、串口助手和串口查看窗口。板子只接 USB。'
    Write-Host '先等待英文 READY_FOR_MANUAL_BSL，看到后才按 BSL/RST。'
    Write-Host '届时：按住 BSL → 短按并松开 RST → 等 1 秒 → 松开 BSL → 马上在本窗口按回车。'
    $logPath = Join-Path $logDir ('flash_' + $stamp + '.txt')
    & $java '-Dfile.encoding=UTF-8' '-cp' $classpath org.mozilla.javascript.tools.shell.Main $stageJs $stageTarget $stageHex $targetPort program 2>&1 | Tee-Object -FilePath $logPath
    $code = $LASTEXITCODE
    Write-Host ('下载日志：' + $logPath)
    if ($code -ne 0 -or -not (Select-String -LiteralPath $logPath -Pattern '^TI_PROGRAM_SUCCESS$' -Quiet)) {
        throw ('TI 工具退出码 ' + $code + '。请保留日志并反馈，不连续重试密码，不执行 Factory Reset。')
    }
    Write-Host 'TI 下载操作成功。开始应用串口检查后，只按 RST，验证版本、PONG 和 STATUS。'
    Write-Host "pwsh -NoProfile -File tools/check_bench_uart.ps1 -Port $targetPort -RequireV23"
} catch {
    Write-Host ('ERROR: ' + $_.Exception.Message)
    exit 1
}
