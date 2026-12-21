# NetMap

Live 3D picture of the home network on the JC1060F570C (ESP32-S31, 1024x600 touch).
Devices are balls around the router, packets fly between them, colored by type.

## What it can see

On a switched network the board only receives broadcasts and its own traffic.
To see everything that passes the router it uses the FRITZ!Box packet capture:
enter the router's web password under **Setup > FRITZ!Box capture**.

**While the capture runs, the internet connection is much slower** (measured on a FRITZ!Box 7530 AX:
about 260-315 Mbit/s without, 22-42 with). It is therefore off until started with **Start capture**
in the top bar, and **Stop capture** gives the full speed back. The choice survives restarts, so stop it
before unplugging the board or leaving it unattended.

The password is stored **unencrypted** in the board's flash (NVS `netmap/fzpass`).
Traffic switched directly between two LAN devices may never reach the router and then does not show.

## Views

Tap the button top left to switch; the last one is remembered.

| View | Shows |
|---|---|
| Planets | devices as balls around the router, packets arc between them |
| Radar | top-down dial with a sweeping beam, packets run along the spokes |
| Towers | each device is a tower that grows with its traffic |
| Warp | a tunnel with the router far away, packets streak in and out |

## Touch

| Action | Result |
|---|---|
| Drag | turn the view |
| Two fingers | zoom and move |
| Tap a device | details, **Rename**, **Hide** |
| Tap a type in the bottom bar | filter that type |
| Setup > Hidden devices | unhide one or all |
| BOOT button | panel clock 40 / 34 MHz |

Names and hidden devices are kept across restarts, keyed by MAC address
(a phone that changes its MAC counts as a new device).

## Build and flash

ESP-IDF v6.1 (`esp32s31` preview target).

```powershell
.\build.ps1          # build
.\build.ps1 COM5     # build and flash
```

On Linux / macOS use `./build.sh`, with the serial port (for example `/dev/ttyACM0`) to flash.

## Debugging over USB serial

`view 0..3`, `capture 0|1`, `shot`, `tap X Y`, `drag DX DY`, `sel N`, `zoom PERCENT`, `demo 0|1|2`, `devs`, `lcd` (underrun count).
`tools/shot.py` saves screenshots, `tools/perf.py 2 20` measures speed under made-up heavy traffic.

## Things learned

- The ESP32-S31 RGB driver cannot restart itself: one DMA underrun shifts the picture for good.
  `board.c` counts underruns and re-initialises the panel; 40 MHz pixel clock avoids them.
- External RAM is too slow to draw into. Frames are composed in 24-row bands in internal RAM on both cores.
- `esp_random()` waits between reads; use a software generator for visual jitter.
