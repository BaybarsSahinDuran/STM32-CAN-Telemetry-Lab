param(
    [string]$Port = "",
    [int]$BaudRate = 115200
)

$ErrorActionPreference = "Stop"

if ([string]::IsNullOrWhiteSpace($Port)) {
    $ports = [System.IO.Ports.SerialPort]::GetPortNames()
    if ($ports.Count -eq 0) {
        throw "No COM port detected. Connect your FTDI232 to PA2(TX)/PA3(RX)/GND and pass -Port COMx."
    } elseif ($ports.Count -eq 1) {
        $Port = $ports[0]
    } else {
        throw "Multiple COM ports found ($($ports -join ', ')). Pass -Port COMx."
    }
}

$sp = New-Object System.IO.Ports.SerialPort($Port, $BaudRate, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$sp.NewLine = "`r`n"
$sp.Open()

Write-Host "Connected to $Port @ $BaudRate 8N1. Type commands (help, status, loopback, normal, inject crc, ...) or Ctrl+C to exit." -ForegroundColor Cyan
$inputBuf = ""

try {
    while ($true) {
        while ($sp.BytesToRead -gt 0) {
            $line = $sp.ReadExisting()
            foreach ($part in ($line -split "(?=\r?\n)")) {
                if ($part -match "^FAULT") {
                    Write-Host $part -NoNewline -ForegroundColor Red
                } elseif ($part -match "^STATUS") {
                    Write-Host $part -NoNewline -ForegroundColor Cyan
                } elseif ($part -match "^BUS|^INFO|^INJECT|^CMD") {
                    Write-Host $part -NoNewline -ForegroundColor Yellow
                } elseif ($part -match "^OK") {
                    Write-Host $part -NoNewline -ForegroundColor Green
                } else {
                    Write-Host $part -NoNewline
                }
            }
        }

        while ([Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true)
            if ($key.Key -eq [ConsoleKey]::Enter) {
                Write-Host ""
                $sp.Write($inputBuf + "`r`n")
                $inputBuf = ""
            } elseif ($key.Key -eq [ConsoleKey]::Backspace) {
                if ($inputBuf.Length -gt 0) {
                    $inputBuf = $inputBuf.Substring(0, $inputBuf.Length - 1)
                }
            } elseif ($key.KeyChar -ge ' ') {
                $inputBuf += $key.KeyChar
                Write-Host $key.KeyChar -NoNewline -ForegroundColor White
            }
        }
        Start-Sleep -Milliseconds 10
    }
} finally {
    if ($sp.IsOpen) { $sp.Close() }
}
