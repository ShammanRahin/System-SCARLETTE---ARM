# Run ONCE in an ADMINISTRATOR PowerShell. Lets the ESP32 reach the micro-ROS agent inside WSL.
$cfg = "$env:USERPROFILE\.wslconfig"
if (-not (Test-Path $cfg) -or -not (Select-String -Path $cfg -Pattern 'networkingMode' -Quiet)) {
  Add-Content $cfg "`n[wsl2]`nnetworkingMode=mirrored`n"
}
Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow
New-NetFirewallRule -DisplayName "micro-ROS agent UDP 8888" -Direction Inbound -Protocol UDP -LocalPort 8888 -Action Allow -ErrorAction SilentlyContinue | Out-Null
wsl --shutdown
Write-Host "Done. WSL restarted in mirrored network mode."
