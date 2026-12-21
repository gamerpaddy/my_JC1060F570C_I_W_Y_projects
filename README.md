# My JC1060F570C_I_W_Y projects

Projects for the JC1060F570C_I_W_Y touch display board: ESP32-S31 (16 MB flash, 16 MB PSRAM), 7" 1024x600 RGB
screen with touch. The firmware is built with ESP-IDF v6.1 (preview target).

This repository currently holds only this list. The source code has not been uploaded yet.

## Projects

| Project | What it does | State (December 2026) |
|---|---|---|
| `screenstream` | Shows a PC monitor on the board over Ethernet or Wi-Fi; touch works as the mouse | Streaming, tap and drag confirmed; long-press and two-finger scroll not yet confirmed on the screen |
| `hwmonitor` | PC hardware monitor: CPU, GPU, RAM, disks, network, processes and USB devices | Working over Ethernet and Wi-Fi; finger touch not tested |
| `netmap` | Live 3D picture of the home network, using the FRITZ!Box packet capture | Working |
| `wifiscope` | 3D Wi-Fi monitor using the board's own radio (2.4 GHz only) | Working; pinch zoom not tried |
| `zigsocket` | Zigbee coordinator for smart sockets, with Wi-Fi setup and IP camera tabs | Zigbee pairing and camera view not tested on hardware |
| `sdrplay` | Touch SDR receiver for the SDRplay RSP1 with spectrum, waterfall and audio | The RSP1 streams; screen and audio not verified |
| `thermalview` | Viewer for a USB thermal camera with false colors, SD card saving and a web page | Running |
| `camview` | Network viewer for a Dali IP thermal camera (raw stream) | Running |

## Tools and tests

| Folder | What it does |
|---|---|
| `hwtest` | Hardware test console for the board (display, touch, audio, SD, Ethernet, USB, Wi-Fi) |
| `lanspeed` | Ethernet throughput test, board firmware plus PC script |
| `lancam` | PC viewer for the IP thermal camera |
