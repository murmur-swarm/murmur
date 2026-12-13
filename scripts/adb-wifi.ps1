# adb-wifi.ps1 — switch the phone's ADB to WiFi so the USB port is free for OTG.
#
# Usage: run while the phone is connected via USB cable.
#        After it reports success, unplug the cable and attach the OTG collector.
#
# The wireless link survives until the phone reboots; then re-run with a cable.

$ErrorActionPreference = 'Stop'
$Port = 5555

# --- Locate adb -------------------------------------------------------------
$adb = "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe"
if (-not (Test-Path $adb)) {
    $cmd = Get-Command adb -ErrorAction SilentlyContinue
    if ($cmd) { $adb = $cmd.Source }
    else { Write-Host "ERROR: adb.exe not found (looked in Android SDK platform-tools and PATH)." -ForegroundColor Red; exit 1 }
}

# --- Inspect current connections -------------------------------------------
$lastIpFile = "$env:USERPROFILE\.adb-wifi-last-ip"
$devices = (& $adb devices) | Select-Object -Skip 1 | Where-Object { $_ -match "\tdevice$" }
$wifiDev = $devices | Where-Object { $_ -match ":$Port" }
$usbDev  = $devices | Where-Object { $_ -notmatch ":" }

if ($wifiDev) {
    $serial = ($wifiDev -split "\t")[0]
    Write-Host "Already connected wirelessly: $serial" -ForegroundColor Green
    Write-Host "You can unplug the USB cable and attach the OTG collector."
    exit 0
}

if (-not $usbDev) {
    # No cable — but if the phone was set up before, its adbd may still be in
    # TCP mode (survives until reboot); a plain reconnect is enough.
    if (Test-Path $lastIpFile) {
        $lastIp = (Get-Content $lastIpFile -First 1).Trim()
        Write-Host "No USB cable - trying to reconnect to last known phone at ${lastIp}:$Port..."
        $result = & $adb connect "${lastIp}:$Port"
        if ($result -match "connected") {
            Write-Host "Reconnected: ${lastIp}:$Port" -ForegroundColor Green
            exit 0
        }
        Write-Host "Reconnect failed ($result)." -ForegroundColor Yellow
    }
    Write-Host "ERROR: no phone connected via USB cable." -ForegroundColor Red
    Write-Host "Plug the phone in with a cable first (WiFi ADB must be bootstrapped over USB)."
    exit 1
}
$serial = ($usbDev -split "\t")[0]
Write-Host "USB device found: $serial"

# --- Get the phone's WiFi IP ------------------------------------------------
$ipLine = & $adb -s $serial shell "ip -f inet addr show wlan0" 2>$null | Where-Object { $_ -match "inet " }
if (-not $ipLine -or $ipLine -notmatch "inet (\d+\.\d+\.\d+\.\d+)") {
    Write-Host "ERROR: could not read the phone's WiFi IP - is WiFi on and connected to your network?" -ForegroundColor Red
    exit 1
}
$ip = $Matches[1]
Write-Host "Phone WiFi IP: $ip"
Set-Content -Path $lastIpFile -Value $ip -Encoding ascii   # remember for cable-less reconnects

# --- Switch to TCP mode and connect -----------------------------------------
& $adb -s $serial tcpip $Port | Out-Null
Start-Sleep -Seconds 2
$result = & $adb connect "${ip}:$Port"
Write-Host $result

if ($result -match "connected") {
    Write-Host ""
    Write-Host "Done. Now:" -ForegroundColor Green
    Write-Host "  1. Unplug the USB cable from the phone."
    Write-Host "  2. Attach the OTG cable with the collector."
    Write-Host "  3. In Android Studio pick device '${ip}:$Port'."
} else {
    Write-Host "Connection failed - make sure the PC and phone are on the same WiFi network." -ForegroundColor Red
    exit 1
}
