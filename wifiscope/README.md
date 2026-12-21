# WifiScope

Wi-Fi monitor on the JC1060F570C (ESP32-S31, 1024x600 touch). Everything comes from the board's own radio.

**2.4 GHz only:** the ESP32-S31 cannot receive 5 or 6 GHz, so those networks do not appear.

## Screens

| Tab | Shows |
|---|---|
| Spectrum | 3D landscape: channel, signal and overlap of every network; least crowded channel |
| Orbit | networks around you, closer = stronger, angle = channel, red ring = open |
| List | name, channel, signal, security, Wi-Fi standard, maker, clients |
| Devices | after joining a network: router, internet, devices with names and pings |

Bottom strip: the 13 channels with network count and traffic; tap one to show only its networks.

## Touch

Tap a network or device for details. **Connect** joins it (password keyboard if none is saved),
**Check services** tries common ports on one device. Drag turns the view, two fingers zoom.

## Good to know

- Not joined: the board only listens (beacons and frame addresses, never contents).
- Joined: it rejoins that network after a restart until you press **Disconnect**. The other networks
  are then refreshed by a short scan about every 12 s.
- "Clients" is what the access point advertises; "+" means only overheard.
- Passwords are stored unencrypted in flash (NVS `hwmon`, shared with earlier firmware).
- Vendor names come from Nmap's MAC prefix list (`tools/mkoui.py` rebuilds `main/oui.bin`).

## Build and flash

ESP-IDF v6.1 (`esp32s31` preview target).

```powershell
.\build.ps1          # build
.\build.ps1 COM5     # build and flash
```

On Linux / macOS use `./build.sh`, with the serial port (for example `/dev/ttyACM0`) to flash.

USB serial commands: `view 0..3`, `chan 1..13`, `tap X Y`, `drag DX DY`, `zoom PERCENT`, `aps`, `devs`,
`stats`, `join SSID` (saved password only), `leave`, `shot`. `tools/shot.py` saves screenshots,
`tools/log.py` talks to the console.
