# AUV Ymodem Bootloader

Target: STM32F407VGTx. The project uses the ST STM32F4 Standard Peripheral
Library V1.8.0 already present in the local OTA reference project.

- Bootloader: `0x08000000` to `0x08007FFF` (32 KiB)
- Application: `0x08008000` to `0x0801FFFF` (96 KiB)
- Upgrade flag: sector 11 at `0x080E0000`
- UART4: PA0 TX, PA1 RX, 230400 8N1

Open `MDK-ARM/AUV_Bootloader.uvprojx` and build the `AUV_Bootloader` target.
Flash the Bootloader once with J-Link. Later application updates use:

```powershell
python ..\..\04_Software\AUV_Station\send_firmware_ymodem.py
```

The script resolves the default application binary from its own location:
`03_Firmware/FangZhou_AUV_V1.0.0/MDK-ARM/FangZhou_AUV_V1.0.0/FangZhou_AUV_V1_0_0.bin`.
