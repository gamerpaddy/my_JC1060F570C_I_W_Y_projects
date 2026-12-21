# PC hardware monitor (JC1060F570C / ESP32-S31)

The 7" board shows what the PC is doing: CPU, GPU, RAM, disks, network, processes and USB devices
(including recently connected and disconnected ones). A small app on the PC sends about 40 updates per
second over Ethernet or Wi-Fi.

## Run the PC app

```
pip install -r pc/requirements.txt
pc\run_gui.bat
```

It finds the board by itself. If it does not, type the board's IP (shown on the Setup page) into the
window. "Start with Windows" adds it to autostart. Only one copy runs at a time.

Command line: `python pc/hwmon.py [--host IP] [--rate N] [--verbose] [--dump]`.

## On the board

Tabs: Overview, CPU, GPU, Disks, USB, System, Setup.

Setup holds the Wi-Fi manager (up to 6 saved networks, German keyboard, reconnects by itself) and the
screen brightness. Networks and brightness are kept across restarts.

## CPU temperature

`cputemp/` reads the Intel package temperature and power through [PawnIO](https://pawnio.eu), a signed driver, with
its signed `IntelMSR` module. A small program (`hwmoncpu.exe`, in Program Files, scheduled task `HwmonCpu` running
as SYSTEM) puts the two numbers into shared memory; the tray app reads them without administrator rights.
No restart and no boot setting is needed.

```
powershell -ExecutionPolicy Bypass -File cputemp\build.ps1
```

`build.ps1` expects `PawnIO_setup.exe` (from the PawnIO.Setup releases) and `release_0_2_12.zip` (from the
PawnIO.Modules releases) in `cputemp\download\`. Then, in an administrator PowerShell:

```
powershell -ExecutionPolicy Bypass -File cputemp\install.ps1      # PawnIO + reader
powershell -ExecutionPolicy Bypass -File cputemp\uninstall.ps1    # remove both
```

HWiNFO64 with "Shared Memory Support" enabled works too. With neither, the temperature is left blank.

## Build and flash

```
powershell -File flash.ps1            # build and flash, default port COM59
powershell -File flash.ps1 none       # build only
```

ESP-IDF v6.1 with the `esp32s31` preview target; `flash.ps1` takes the environment from
`../thermalview/idf-env.ps1`.

## Debugging

`python tools/log.py [seconds] [port] [--reset]` prints the board's log.

`python tools/shot.py tap X Y wait S shot file.png` taps and takes screenshots over USB serial.
The board also accepts `eth off` / `eth on` there, to try Wi-Fi alone.

## Network protocol

TCP 5005 for data, UDP 5006 for discovery; framing in the header of `main/net.c`, records in `main/data.c`.
There is no authentication: anyone on the same network can send to the board.
