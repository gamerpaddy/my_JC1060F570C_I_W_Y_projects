# My JC1060F570C_I_W_Y projects

Projects for the JC1060F570C_I_W_Y touch display board: ESP32-S31 (16 MB flash, 16 MB PSRAM), 7" 1024x600 RGB
screen with touch. The firmware is built with ESP-IDF v6.1 (preview target).

## Projects

| Project | What it does |
|---|---|
| [screenstream](screenstream) | Shows a PC monitor on the board over Ethernet or Wi-Fi; touch works as the mouse |
| [hwmonitor](hwmonitor) | PC hardware monitor: CPU, GPU, RAM, disks, network, processes and USB devices |
| [netmap](netmap) | Live 3D picture of the home network, using the FRITZ!Box packet capture |
| [wifiscope](wifiscope) | 3D Wi-Fi monitor using the board's own radio (2.4 GHz only) |
| [zigsocket](zigsocket) | Zigbee coordinator for smart sockets, with Wi-Fi setup and IP camera tabs |
| [sdrplay](sdrplay) | Touch SDR receiver for the SDRplay RSP1 with spectrum, waterfall and audio |
| [thermalview](thermalview) | Viewer for a [USB thermal camera](https://github.com/gamerpaddy/esp32p4-uvc-framegrabber) with false colors, SD card saving and a web page |
| [camview](camview) | Network viewer for a Dali IP thermal camera (raw stream) |

## Tools and tests

| Folder | What it does |
|---|---|
| [hwtest](hwtest) | Hardware test console for the board (display, touch, audio, SD, Ethernet, USB, Wi-Fi) |
| [lanspeed](lanspeed) | Ethernet throughput test, board firmware plus PC script |


## Building

Every firmware folder has a `build.ps1` (Windows) and a `build.sh` (Linux / macOS). Install
[ESP-IDF v6.1](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32s31/get-started/index.html), then run the
script in the project folder. Add the serial port to flash the board as well:

```powershell
.\build.ps1 COM5
```

```sh
./build.sh /dev/ttyACM0
```

The PC side of `hwmonitor` needs `hwmonitor/cputemp/build.ps1` for the CPU temperature (Visual Studio C++ tools).

## Board documents

* [JC1060F570C.mxref](JC1060F570C.mxref): pinout and hardware reference
* [JC1060F570C-howto.mxref](JC1060F570C-howto.mxref): working recipes and pitfalls
* [JC1060F570C_I_W_Y](JC1060F570C_I_W_Y): the manufacturer's manuals, schematic and drawing



hwmonitor:
<img width="1600" height="900" alt="grafik" src="https://github.com/user-attachments/assets/4acc200a-2f78-4ccf-9f2f-4ae4cfa56ed3" />
