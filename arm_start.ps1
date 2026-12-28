# arm_start.ps1 - everything with one command, in one window. It is started through arm.bat:
#
#   Desktop\chess_robot_sim\arm            starts the arm's program on the Pi and the control page on this PC
#   Desktop\chess_robot_sim\arm upload     first puts arm_control.ino on the Arduino, then starts everything
#   Desktop\chess_robot_sim\arm off        shuts the Pi down (asks the Pi's password: it is needed to switch it off)
#
# (or double-click arm.bat in the folder.)
# Ctrl+C in this window stops everything again (the Pi itself stays on: "arm off" switches it off).
#
# The first time, it asks for the Pi's password once and stores a key for this PC on the Pi
# (your user folder, .ssh\id_ed25519). After that the Pi never asks this PC for the password again.
param([string]$what = "")

$pi   = "junior_project@chessarm.local"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$key  = Join-Path $HOME ".ssh\id_ed25519"
Set-Location $here

function Say($text, $colour = "Green") { Write-Host $text -ForegroundColor $colour }

if ($what -eq "off") {
    Say "Shutting the Pi down. Type the Pi's password when it asks."
    ssh -t $pi "sudo shutdown now"
    Say "Wait 20 seconds, then unplug the Pi (its red light stays on - that is normal)."
    exit
}

# ---- 1. can this PC log in to the Pi without a password?
Say "Looking for the Pi..."
$answer = (& ssh -o BatchMode=yes -o ConnectTimeout=8 -o StrictHostKeyChecking=accept-new $pi "echo here" 2>&1 | Out-String)
if ($answer -notmatch "here") {
    if ($answer -match "resolve|timed out|refused|unreachable|No route") {
        Say "The Pi does not answer. Is it plugged in (wait a minute after plugging it in) and on the same Wi-Fi as this PC?" "Red"
        Say ($answer.Trim()) "DarkGray"
        exit 1
    }
    Say "First time: storing a key on the Pi, so that it stops asking for the password." "Yellow"
    Say "Type the Pi's password ONE last time when it asks." "Yellow"
    New-Item -ItemType Directory -Force (Join-Path $HOME ".ssh") | Out-Null
    if (-not (Test-Path $key)) { ssh-keygen -q -t ed25519 -N '""' -f $key }
    Get-Content "$key.pub" | ssh $pi "mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
    $answer = (& ssh -o BatchMode=yes -o ConnectTimeout=8 $pi "echo here" 2>&1 | Out-String)
    if ($answer -notmatch "here") {
        Say "That did not work (wrong password?). Run it again." "Red"
        exit 1
    }
}
Say "The Pi is there."

# ---- 2. an arm program left over from last time is stopped first
ssh $pi "pkill -f '[a]rm_fast.py'" 2>$null | Out-Null
Start-Sleep -Seconds 1

# ---- 3. "arm upload": the Arduino's program
if ($what -eq "upload") {
    Say "Putting arm_control.ino on the Arduino (keep your hands clear: the arm snaps to rest)..."
    scp (Join-Path $here "arm_control.ino") "${pi}:~/arm_control/"
    ssh $pi "~/bin/arduino-cli compile --upload -b arduino:avr:nano:cpu=atmega328old -p /dev/ttyUSB0 ~/arm_control"
    if ($LASTEXITCODE -ne 0) {
        Say "The upload did not work - see the lines above. Nothing was started." "Red"
        exit 1
    }
    Say "The Arduino has the new program."
    Start-Sleep -Seconds 3                                   # the Arduino starts up again after an upload
}

# ---- 4. the arm's program on the Pi, in the background (what it prints goes into arm_log.txt)
Say "Starting the arm (keep your hands clear)..."
$arm = Start-Process ssh -ArgumentList @("-n", "-L", "8000:localhost:8000", $pi, '"~/armenv/bin/python -u arm_fast.py"') `
       -NoNewWindow -PassThru -RedirectStandardOutput (Join-Path $here "arm_log.txt") -RedirectStandardError (Join-Path $here "arm_log_errors.txt")

try {
    # ready = the Pi's program answers AND it has found the Arduino (which takes a few seconds to start up)
    $up = $false
    $pi_answers = $false
    foreach ($i in 1..45) {
        Start-Sleep -Seconds 1
        if ($arm.HasExited) { break }
        try {
            $state = (Invoke-WebRequest "http://localhost:8000/api/state" -UseBasicParsing -TimeoutSec 2).Content | ConvertFrom-Json
            $pi_answers = $true
            if ($state.arm.connected) { $up = $true; break }
        } catch { }
    }
    if ($pi_answers -and -not $up) {
        Say "The Pi's program runs, but the Arduino does not answer. Is the Arduino's USB cable in the Pi? Then run this again." "Red"
        Get-Content (Join-Path $here "arm_log.txt") -Tail 10 -ErrorAction SilentlyContinue
        exit 1
    }
    if (-not $up) {
        Say "The arm's program on the Pi did not start. What it said:" "Red"
        Get-Content (Join-Path $here "arm_log_errors.txt") -Tail 15 -ErrorAction SilentlyContinue
        Get-Content (Join-Path $here "arm_log.txt") -Tail 15 -ErrorAction SilentlyContinue
        exit 1
    }
    Say "The arm is ready. Starting the page: http://localhost:8001   (Ctrl+C here stops everything)"

    # ---- 5. the control page on this PC: runs until Ctrl+C
    py -3.14-64 control.py real web
}
finally {
    Say "Stopping..." "Yellow"
    if ($arm -and -not $arm.HasExited) { Stop-Process -Id $arm.Id -Force -ErrorAction SilentlyContinue }
    ssh -o BatchMode=yes -o ConnectTimeout=5 $pi "pkill -f '[a]rm_fast.py'" 2>$null | Out-Null
    Say "Everything is stopped. The Pi is still on: 'arm off' switches it off."
}
