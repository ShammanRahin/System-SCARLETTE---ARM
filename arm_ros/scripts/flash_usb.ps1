# First flash over USB from Windows (COM port). After this, updates go over Wi-Fi.
#   .\flash_usb.ps1 COM5
param([string]$Port = "COM5")
$b = "$PSScriptRoot\..\firmware\build"
python -m pip install --quiet esptool
python -m esptool --chip esp32 --port $Port --baud 460800 write_flash 0x1000 "$b\bootloader.bin" 0x8000 "$b\partitions.bin" 0xe000 "$b\boot_app0.bin" 0x10000 "$b\firmware.bin"
