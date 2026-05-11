# Manual UF2 flash script - bypasses picotool driver issues
# Usage: In PowerShell, hold BOOTSEL button, plug USB (or double-tap reset), run this script

$UF2_FILE = ".\.pio\build\watch_rp2350\firmware.uf2"
$BOOTSEL_DRIVE_LABEL = "RPI-RP2"

Write-Host "Waiting for BOOTSEL drive to appear..."
Write-Host "Please hold BOOTSEL button and plug USB, or double-tap reset while holding BOOTSEL"
Write-Host ""

$max_wait_seconds = 30
$elapsed = 0

while ($elapsed -lt $max_wait_seconds) {
    $bootsel_drive = Get-Volume | Where-Object { $_.FileSystemLabel -eq $BOOTSEL_DRIVE_LABEL } | Select-Object -First 1
    
    if ($bootsel_drive) {
        $drive_letter = $bootsel_drive.DriveLetter
        Write-Host "Found BOOTSEL drive: $($drive_letter):"
        
        if (Test-Path $UF2_FILE) {
            Write-Host "Copying $UF2_FILE to $($drive_letter):\"
            Copy-Item -Path $UF2_FILE -Destination "$($drive_letter):\" -Force
            Write-Host "Flash complete! Device should reboot automatically."
            exit 0
        } else {
            Write-Host "Error: UF2 file not found at $UF2_FILE"
            exit 1
        }
    }
    
    Write-Host "Waiting... ($elapsed/$max_wait_seconds seconds)"
    Start-Sleep -Seconds 1
    $elapsed += 1
}

Write-Host "Timeout: BOOTSEL drive not found after $max_wait_seconds seconds"
exit 1
