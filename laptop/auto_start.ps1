# Human Following Robot - auto launcher
# Watches for the car WiFi (HumanFollowingRobot). When the car is
# reachable, opens the dashboard and starts the follow script.
# If the car disappears, waits and restarts everything when it returns.
# Run once:  powershell -ExecutionPolicy Bypass -File laptop\auto_start.ps1
# Optional:  add a shortcut to this in shell:startup to run at login.

$CarIP = "192.168.4.1"
$Root = Split-Path -Parent $PSScriptRoot
$Python = Join-Path $Root ".venv\Scripts\python.exe"
if (-not (Test-Path $Python)) { $Python = "py" }

function Test-Car {
    try {
        $r = Invoke-WebRequest -Uri "http://$CarIP/status" -TimeoutSec 2 -UseBasicParsing
        return $r.StatusCode -eq 200
    } catch { return $false }
}

Write-Host "Watching for car at $CarIP ... (Ctrl+C to stop)"
while ($true) {
    while (-not (Test-Car)) { Start-Sleep -Seconds 3 }
    Write-Host "Car detected - opening dashboard, starting follow script"
    Start-Process "http://$CarIP/"
    $proc = Start-Process -FilePath $Python -ArgumentList @(
        (Join-Path $PSScriptRoot "person_follow.py"),
        "--car", "http://$CarIP",
        "--stream", "http://$CarIP`:81/stream"
    ) -PassThru -NoNewWindow
    while (-not $proc.HasExited) {
        Start-Sleep -Seconds 3
        if (-not (Test-Car)) {
            Write-Host "Car lost - stopping follow script, waiting for return"
            Stop-Process -Id $proc.Id -Force -ErrorAction SilentlyContinue
            break
        }
    }
    Write-Host "Follow script ended - back to watching"
    Start-Sleep -Seconds 3
}
