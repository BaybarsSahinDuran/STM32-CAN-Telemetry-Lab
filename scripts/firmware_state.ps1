# Helpers for the flash scripts: is an image in build/firmware up to date?

# Returns "current", "stale", or "unknown" (no local build tree or no CMake).
# A Ninja dry run knows the real dependencies of the image and builds nothing.
function Get-FirmwareState([string]$repoRoot, [string]$target) {
    $buildDir = Join-Path $repoRoot "build/firmware"
    if (-not (Test-Path (Join-Path $buildDir "build.ninja")) -or
        -not (Get-Command cmake -ErrorAction SilentlyContinue)) {
        return "unknown"
    }
    $output = cmake --build $buildDir --target $target -- -n | Out-String
    if ($LASTEXITCODE -ne 0) { return "unknown" }
    if ($output -match "no work to do") { return "current" }
    return "stale"
}

function Show-StaleFirmwareWarning([string]$repoRoot, [string]$target) {
    $state = Get-FirmwareState $repoRoot $target
    if ($state -eq "stale") {
        Write-Warning "$target is older than the sources. To flash the current code, run 'cmake --build --preset firmware' and then this script again."
    } elseif ($state -eq "unknown") {
        Write-Host "Could not check whether $target is up to date." -ForegroundColor Yellow
    }
}
