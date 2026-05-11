param(
  [string]$Port = "COM10",
  [int]$Baud = 115200,
  [string]$Uf2Path = ".pio\build\watch_rp2350\firmware.uf2",
  [int]$DriveTimeoutSeconds = 30,
  [int]$PortReturnTimeoutSeconds = 20,
  [int]$SerialOpenRetries = 20,
  [int]$CopyRetries = 20
)

$ErrorActionPreference = "Stop"

if (-not (Test-Path $Uf2Path)) {
  throw "UF2 not found: $Uf2Path"
}

Write-Host "Sending 'bootsel' command to $Port ..."
$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, "None", 8, "One"
$sp.NewLine = "`n"
$sp.ReadTimeout = 300
$sp.WriteTimeout = 1000

$serialOpened = $false
try {
  for ($i = 0; $i -lt $SerialOpenRetries; $i++) {
    try {
      $sp.Open()
      $serialOpened = $true
      break
    } catch {
      Start-Sleep -Milliseconds 200
    }
  }

  if (-not $serialOpened) {
    throw "Could not open $Port after $SerialOpenRetries retries"
  }

  Start-Sleep -Milliseconds 250
  $sp.WriteLine("bootsel")
  Start-Sleep -Milliseconds 150
} finally {
  if ($sp.IsOpen) { $sp.Close() }
  $sp.Dispose()
}

Write-Host "Waiting for BOOTSEL drive..."
$deadline = (Get-Date).AddSeconds($DriveTimeoutSeconds)
$drive = $null
while ((Get-Date) -lt $deadline) {
  $drive = Get-WmiObject Win32_LogicalDisk | Where-Object { $_.VolumeName -match 'RP2350|RPI-RP2|RP' } | Select-Object -First 1
  if ($drive) { break }
  Start-Sleep -Milliseconds 200
}
if (-not $drive) {
  throw "BOOTSEL drive not found within $DriveTimeoutSeconds seconds"
}

$dest = "$($drive.DeviceID)\\"
Write-Host "Flashing $Uf2Path to $dest"
$copied = $false
for ($i = 0; $i -lt $CopyRetries; $i++) {
  try {
    Copy-Item $Uf2Path $dest -Force
    $copied = $true
    break
  } catch {
    Start-Sleep -Milliseconds 250
  }
}

if (-not $copied) {
  throw "Failed to copy UF2 after $CopyRetries retries"
}

Write-Host "Waiting for serial port to return..."
$portDeadline = (Get-Date).AddSeconds($PortReturnTimeoutSeconds)
$returned = $false
while ((Get-Date) -lt $portDeadline) {
  $ports = [System.IO.Ports.SerialPort]::GetPortNames()
  if ($ports -contains $Port) {
    $returned = $true
    break
  }
  Start-Sleep -Milliseconds 300
}

if ($returned) {
  Write-Host "Done. $Port is back."
} else {
  Write-Host "UF2 copied, but $Port has not returned yet."
}
