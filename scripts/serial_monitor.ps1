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

# A partial line is shown when the port has been quiet for this long
$PARTIAL_FLUSH_MS = 150

$script:inputBuf = ""       # Typed but not sent yet, always the last thing on screen
$script:rxBuf = ""          # Received text that has not been printed
$script:openColor = $null   # Colour of the partial line on screen, if there is one
$script:lineOpen = $false

function Get-LineColor([string]$line) {
    if ($line -match "^(FAULT|CRASH)") { return "Red" }
    if ($line -match "^WARN") { return "Magenta" }
    if ($line -match "^STATUS") { return "Cyan" }
    if ($line -match "^(BUS|INFO|INJECT|CMD)") { return "Yellow" }
    if ($line -match "^OK") { return "Green" }
    return $null
}

function Write-Colored([string]$text, $color) {
    if ($color) {
        Write-Host $text -NoNewline -ForegroundColor $color
    } else {
        Write-Host $text -NoNewline
    }
}

function Hide-Input {
    if ($script:inputBuf.Length -gt 0) {
        Write-Host ("`b `b" * $script:inputBuf.Length) -NoNewline
    }
}

function Show-Input {
    if ($script:inputBuf.Length -gt 0) {
        Write-Host $script:inputBuf -NoNewline -ForegroundColor White
    }
}

# Prints a complete line, or a partial one whose remainder keeps the same colour
function Write-Segment([string]$text, [bool]$complete) {
    if (-not $script:lineOpen) {
        $script:openColor = Get-LineColor $text
    }
    Write-Colored $text $script:openColor
    $script:lineOpen = -not $complete
}

function Add-Received([string]$text) {
    $script:rxBuf += $text
    $end = $script:rxBuf.LastIndexOf("`n")
    if ($end -lt 0) { return }

    $complete = $script:rxBuf.Substring(0, $end + 1)
    $script:rxBuf = $script:rxBuf.Substring($end + 1)
    Hide-Input
    foreach ($line in ($complete -split "(?<=\n)")) {
        if ($line.Length -gt 0) { Write-Segment $line $true }
    }
    Show-Input
}

function Write-Partial {
    if ($script:rxBuf.Length -eq 0) { return }
    Hide-Input
    Write-Segment $script:rxBuf $false
    $script:rxBuf = ""
    Show-Input
}

# Returns the command to send when Enter was pressed, otherwise $null
function Read-InputKey([ConsoleKey]$key, [char]$char) {
    if ($key -eq [ConsoleKey]::Enter) {
        $command = $script:inputBuf
        $script:inputBuf = ""
        Write-Host ""
        return $command
    }
    if ($key -eq [ConsoleKey]::Backspace) {
        if ($script:inputBuf.Length -gt 0) {
            $script:inputBuf = $script:inputBuf.Substring(0, $script:inputBuf.Length - 1)
            Write-Host "`b `b" -NoNewline
        }
    } elseif ($char -ge ' ') {
        $script:inputBuf += $char
        Write-Host $char -NoNewline -ForegroundColor White
    }
    return $null
}

$sp = New-Object System.IO.Ports.SerialPort($Port, $BaudRate, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$sp.NewLine = "`r`n"
$sp.Open()

Write-Host "Connected to $Port @ $BaudRate 8N1. Type commands (help, status, loopback, normal, inject crc, ...) or Ctrl+C to exit." -ForegroundColor Cyan
$quiet = [System.Diagnostics.Stopwatch]::StartNew()

try {
    while ($true) {
        if ($sp.BytesToRead -gt 0) {
            Add-Received $sp.ReadExisting()
            $quiet.Restart()
        } elseif ($quiet.ElapsedMilliseconds -ge $PARTIAL_FLUSH_MS) {
            Write-Partial
        }

        while ([Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true)
            $command = Read-InputKey $key.Key $key.KeyChar
            if ($null -ne $command) {
                $sp.Write($command + "`r`n")
            }
        }
        Start-Sleep -Milliseconds 10
    }
} finally {
    if ($sp.IsOpen) { $sp.Close() }
}
