param(
    [ValidateSet("c6", "c8")]
    [string]$Variant = "c6"
)

$ErrorActionPreference = "Stop"
$env:Path = [Environment]::GetEnvironmentVariable("Path", "Machine") + ";" +
            [Environment]::GetEnvironmentVariable("Path", "User")

$repoRoot = Split-Path -Parent $PSScriptRoot
$elfPath  = Join-Path $repoRoot ("build/firmware/ecu_simulator_f103{0}.elf" -f $Variant)

if (-not (Test-Path $elfPath)) {
    throw "Firmware not found at $elfPath. Run 'cmake --build --preset firmware' first."
}
. (Join-Path $PSScriptRoot "firmware_state.ps1")
Show-StaleFirmwareWarning $repoRoot (Split-Path -Leaf $elfPath)

# Tcl braces keep a path with spaces in one word; PowerShell 5.1 drops embedded quotes
$elfForward = $elfPath -replace '\\', '/'
Write-Host ("Flashing STM32F103 ({0}) via ST-Link SWD..." -f $Variant.ToUpper()) -ForegroundColor Cyan
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg `
    -c "program {$elfForward} verify reset exit"
exit $LASTEXITCODE
