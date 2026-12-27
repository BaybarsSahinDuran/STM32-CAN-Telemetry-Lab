<#
.SYNOPSIS
  Auto-detects STM32F103C6 (PID 0x0412) vs STM32F103C8 (PID 0x0410) over FTDI232
  using ST AN3155 ROM UART Bootloader protocol and flashes the matching ECU binary.

.NOTES
  Wiring (3.3V logic!):
    BluePill BOOT0 jumper -> 1 (3.3V)
    BluePill BOOT1 jumper -> 0 (GND)
    FTDI232 TX  -> BluePill PA10 (USART1_RX)
    FTDI232 RX  -> BluePill PA9  (USART1_TX)
    FTDI232 GND -> BluePill GND
    Press BluePill RESET once right before running this script!
#>
param(
    [string]$Port = "",
    [int]$BaudRate = 115200,
    [switch]$DetectOnly
)

$ErrorActionPreference = "Stop"
$ACK  = 0x79
$NACK = 0x1F

if ([string]::IsNullOrWhiteSpace($Port)) {
    $ports = [System.IO.Ports.SerialPort]::GetPortNames()
    if ($ports.Count -eq 0) {
        throw "No COM port found. Plug in your FTDI232 adapter and pass -Port COMx."
    } elseif ($ports.Count -eq 1) {
        $Port = $ports[0]
        Write-Host "Auto-selected serial port: $Port" -ForegroundColor Cyan
    } else {
        throw "Multiple COM ports detected ($($ports -join ', ')). Re-run with -Port COMx."
    }
}

$sp = New-Object System.IO.Ports.SerialPort($Port, $BaudRate, [System.IO.Ports.Parity]::Even, 8, [System.IO.Ports.StopBits]::One)
$sp.ReadTimeout  = 2500
$sp.WriteTimeout = 2500

function Read-ByteStrict($s, [string]$stepName) {
    try {
        $b = $s.ReadByte()
    } catch [System.TimeoutException] {
        throw ("No reply from the STM32 bootloader during {0}. Press RESET with BOOT0=1, then run this script again (needed before every run, because the bootloader only syncs once per reset). If it still fails, check the PA9/PA10 TX/RX crossover, GND and -Port." -f $stepName)
    }
    if ($b -lt 0) { throw "Unexpected EOF from bootloader" }
    return [byte]$b
}

function Expect-Ack($s, [string]$stepName) {
    $resp = Read-ByteStrict $s $stepName
    if ($resp -ne $ACK) {
        throw ("Bootloader NACK/error during {0} (received 0x{1:X2}). Press RESET on BluePill with BOOT0=1 and retry." -f $stepName, $resp)
    }
}

function Send-Address($s, [uint32]$addr) {
    [byte[]]$buf = @(
        [byte](($addr -shr 24) -band 0xFF),
        [byte](($addr -shr 16) -band 0xFF),
        [byte](($addr -shr 8)  -band 0xFF),
        [byte]($addr -band 0xFF),
        0
    )
    $buf[4] = [byte]($buf[0] -bxor $buf[1] -bxor $buf[2] -bxor $buf[3])
    $s.Write($buf, 0, 5)
    Expect-Ack $s ("Send-Address 0x{0:X8}" -f $addr)
}

$sp.Open()
try {
    $sp.DiscardInBuffer()
    $sp.DiscardOutBuffer()

    Write-Host "Syncing with STM32 ROM UART Bootloader on $Port ($BaudRate 8E1)..." -ForegroundColor Cyan
    [byte[]]$sync = @(0x7F)
    $sp.Write($sync, 0, 1)
    $first = Read-ByteStrict $sp "sync"
    if ($first -ne $ACK -and $first -ne $NACK) {
        throw ("Unexpected sync byte 0x{0:X2}. Verify BOOT0=1, PA9/PA10 TX/RX crossover, and press RESET." -f $first)
    }

    # AN3155 Get ID command: 0x02 0xFD
    [byte[]]$cmdGetId = @(0x02, 0xFD)
    $sp.Write($cmdGetId, 0, 2)
    Expect-Ack $sp "Get-ID"
    $lenMinusOne = Read-ByteStrict $sp "Get-ID"
    $idHigh      = Read-ByteStrict $sp "Get-ID"
    $idLow       = Read-ByteStrict $sp "Get-ID"
    for ($extra = 1; $extra -lt $lenMinusOne; $extra++) {
        [void](Read-ByteStrict $sp "Get-ID")
    }
    Expect-Ack $sp "Get-ID-End"

    $pidCode = ([int]$idHigh -shl 8) -bor [int]$idLow
    $repoRoot = Split-Path -Parent $PSScriptRoot

    switch ($pidCode) {
        0x0412 {
            $variant = "STM32F103C6 (Low-Density: 32 KB Flash / 10 KB SRAM)"
            $binPath = Join-Path $repoRoot "build/firmware/ecu_simulator_f103c6.elf.bin"
        }
        0x0410 {
            $variant = "STM32F103C8/CB (Medium-Density: 64-128 KB Flash / 20 KB SRAM)"
            $binPath = Join-Path $repoRoot "build/firmware/ecu_simulator_f103c8.elf.bin"
        }
        default {
            throw ("Unsupported STM32 Product ID 0x{0:X4}" -f $pidCode)
        }
    }

    Write-Host ("Detected Silicon PID 0x{0:X4} -> {1}" -f $pidCode, $variant) -ForegroundColor Green
    if ($DetectOnly) {
        return
    }

    if (-not (Test-Path $binPath)) {
        throw "Firmware binary not found at $binPath. Run 'cmake --build --preset firmware' first."
    }
    . (Join-Path $PSScriptRoot "firmware_state.ps1")
    Show-StaleFirmwareWarning $repoRoot ((Split-Path -Leaf $binPath) -replace '\.bin$', '')

    [byte[]]$fw = [System.IO.File]::ReadAllBytes($binPath)
    Write-Host ("Erasing Flash and programming {0} ({1} bytes)..." -f (Split-Path -Leaf $binPath), $fw.Length) -ForegroundColor Cyan

    # Global mass erase: 0x43 0xBC followed by 0xFF 0x00
    [byte[]]$cmdErase = @(0x43, 0xBC)
    $sp.Write($cmdErase, 0, 2)
    if ((Read-ByteStrict $sp "Erase-Cmd") -ne $ACK) {
        throw "The bootloader refused the erase command. The chip is probably read-protected, so a RESET will not help. Remove the protection first, for example with STM32CubeProgrammer (this erases the whole Flash)."
    }
    [byte[]]$globalErase = @(0xFF, 0x00)
    $sp.Write($globalErase, 0, 2)
    $sp.ReadTimeout = 10000
    Expect-Ack $sp "Global-Erase"
    $sp.ReadTimeout = 2500

    # Write in 256-byte aligned blocks starting at 0x08000000
    [uint32]$baseAddr = 0x08000000
    $offset = 0
    while ($offset -lt $fw.Length) {
        $chunkLen = [Math]::Min(256, $fw.Length - $offset)
        # Pad final block to multiple of 4 bytes with 0xFF
        $alignedLen = (($chunkLen + 3) -band (-bnot 3))
        [byte[]]$packet = New-Object byte[] ($alignedLen + 2)
        $packet[0] = [byte]($alignedLen - 1)
        [byte]$xor = $packet[0]

        for ($i = 0; $i -lt $alignedLen; $i++) {
            $val = if (($offset + $i) -lt $fw.Length) { $fw[$offset + $i] } else { [byte]0xFF }
            $packet[$i + 1] = $val
            $xor = [byte]($xor -bxor $val)
        }
        $packet[$alignedLen + 1] = $xor

        [byte[]]$cmdWrite = @(0x31, 0xCE)
        $sp.Write($cmdWrite, 0, 2)
        Expect-Ack $sp "Write-Memory-Cmd"
        Send-Address $sp ($baseAddr + [uint32]$offset)
        $sp.Write($packet, 0, $packet.Length)
        Expect-Ack $sp ("Write-Block @ 0x{0:X8}" -f ($baseAddr + $offset))

        # Read-back verification (0x11 0xEE)
        [byte[]]$cmdRead = @(0x11, 0xEE)
        $sp.Write($cmdRead, 0, 2)
        Expect-Ack $sp "Read-Verify-Cmd"
        Send-Address $sp ($baseAddr + [uint32]$offset)
        [byte]$nMinusOne = [byte]($alignedLen - 1)
        [byte[]]$lenPkt = @($nMinusOne, [byte]($nMinusOne -bxor 0xFF))
        $sp.Write($lenPkt, 0, 2)
        Expect-Ack $sp "Read-Verify-Len"

        for ($i = 0; $i -lt $alignedLen; $i++) {
            $got = Read-ByteStrict $sp "Read-Verify-Data"
            if ($got -ne $packet[$i + 1]) {
                throw ("Verification mismatch at 0x{0:X8}. If it is always the same address, the Flash may be write-protected." -f ($baseAddr + $offset + $i))
            }
        }

        $offset += $chunkLen
    }

    Write-Host "Flash write & read-back verification succeeded! Starting firmware..." -ForegroundColor Green
    [byte[]]$cmdGo = @(0x21, 0xDE)
    $sp.Write($cmdGo, 0, 2)
    Expect-Ack $sp "Go-Cmd"
    try {
        Send-Address $sp $baseAddr
        Write-Host "Done! The ECU firmware was started by the bootloader." -ForegroundColor Green
    } catch {
        # Flash is already verified: a lost last ACK is not a failed flash
        Write-Host "Flash is verified, but the bootloader did not confirm the start." -ForegroundColor Yellow
    }
    Write-Host "Now set the BOOT0 jumper back to 0 (GND) and press RESET, so the ECU boots from Flash from now on." -ForegroundColor Yellow
} finally {
    if ($sp.IsOpen) { $sp.Close() }
}
