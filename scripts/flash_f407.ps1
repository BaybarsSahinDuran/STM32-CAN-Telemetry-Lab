param(
    [switch]$Rebuild
)

$ErrorActionPreference = "Stop"
$env:Path = [Environment]::GetEnvironmentVariable("Path", "Machine") + ";" +
            [Environment]::GetEnvironmentVariable("Path", "User")

$repoRoot = Split-Path -Parent $PSScriptRoot
$elfPath  = Join-Path $repoRoot "build/firmware/gateway_logger_f407vg.elf"
. (Join-Path $PSScriptRoot "firmware_state.ps1")

if ($Rebuild -or -not (Test-Path $elfPath) -or
    (Get-FirmwareState $repoRoot "gateway_logger_f407vg.elf") -eq "stale") {
    Write-Host "[1/2] Building STM32F407VG Gateway firmware..." -ForegroundColor Cyan
    Push-Location $repoRoot
    try {
        cmake --preset firmware
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        cmake --build --preset firmware --target gateway_logger_f407vg.elf
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    } finally {
        Pop-Location
    }
}

# Tcl braces keep a path with spaces in one word; PowerShell 5.1 drops embedded quotes
$elfForward = $elfPath -replace '\\', '/'
Write-Host "[2/2] Flashing STM32F407 Discovery via onboard ST-LINK/V2..." -ForegroundColor Cyan
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg `
    -c "program {$elfForward} verify reset exit"
exit $LASTEXITCODE
