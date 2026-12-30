$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path $PSScriptRoot -Parent
Push-Location -LiteralPath $projectRoot
try {
    $compilerPath = 'C:\Program Files (x86)\Dev-Cpp\MinGW64\bin\gcc.exe'
    & $compilerPath -std=c99 -Wall -Wextra -Werror -Ifirmware/lib/k230_protocol -Ifirmware/lib/hiwonder_bus tests/test_protocols.c firmware/lib/k230_protocol/k230_protocol.c firmware/lib/hiwonder_bus/hiwonder_bus.c -o tests/test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Native compilation failed' }
    & .\tests\test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Protocol tests failed' }
} finally { Pop-Location }
