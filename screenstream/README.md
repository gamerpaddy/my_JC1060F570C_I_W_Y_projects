# screenstream: PC monitor -> JC1060F570C (ESP32-S31) 1024x600 screen over the network

```
PC (pc/screen_stream.py)                         Board (main/main.c)
 mss capture -> scale to 1024x600 -> JPEG  --TCP:5000-->  hardware JPEG decoder -> LCD frame buffer (flip, no copy)
 UDP broadcast "SCREENSTREAM?" ----UDP:5001---->  answers with its port; PC then connects
```

## Use
1. Flash the board (once): from this folder, with the IDF 6.1 environment active
   `python "$Env:IDF_PATH\tools\idf.py" --preview -p COM59 flash`
2. Connect the board to your network with the RJ45 cable, or set up Wi-Fi on its screen (see below). The screen shows its IP and
   "Waiting for the PC app...".
3. On the PC: `pip install -r pc/requirements.txt`, then either
   - `pc\run_gui.bat`: settings window + tray icon (closing the window keeps streaming in the tray; "Start with Windows" option), or
   - `pc\run.bat`: command line version.

It streams the first non-primary monitor, letterboxed (aspect ratio kept) to 1024x600, with the mouse cursor drawn in.
CLI options: `--list` `--monitor N` `--host IP` `--fps 60` `--quality 80` `--mode fit|fill|stretch` `--subsampling 444|420`
`--no-cursor` `--no-touch` `--no-right-click` `--no-scroll` `--reverse-scroll` `--scroll-gain 2.2` `--long-press-ms 550`.
The app reconnects by itself if the board or the link drops.

## Touch (on the board's screen -> mouse on the PC)
tap = left click, drag = drag, hold still ~0.5 s = right click, two fingers = scroll (both axes, natural direction).
Windows ignores injected input for elevated (admin) windows unless the app runs as admin too.

## Speed
Only the rows that changed are encoded and sent (bands of 16 rows, up to 3 per update, one band when most of the screen changed),
at the same JPEG quality as a full frame. The board keeps the rest of the picture itself (three frame buffers; rows a buffer is
missing are copied from the one on screen), so a moving cursor or typing is a few KB and a couple of ms, ~60 updates/s;
full-screen video is whole frames at ~40+ fps. Capture uses DXGI desktop duplication (~7 ms incl. scaling).

## Wi-Fi (no cable needed)
On the board's waiting screen tap **Wi-Fi setup**: it scans, you tap a network, type the password on the on-screen keyboard
(Show/Hide, shift, symbols; "Hidden net" for hidden SSIDs) and tap OK. On success the credentials are saved in the board's
flash (NVS) and it reconnects by itself at every boot. "Forget saved" in the network list removes them.
Then just run the PC app on the same network: UDP discovery works over Wi-Fi too. While a PC is connected, touch controls the
mouse instead of the menu; the wizard is only available while waiting.
Optional compile-time default: `WIFI_SSID` / `WIFI_PASSWORD` in `main/stream_config.h` (used only when nothing is saved).
Ethernet keeps working alongside.

## Notes
- A static desktop costs no bandwidth. A full frame is ~80 KB (4:4:4, q80); the PC keeps at most 3 JPEGs in flight, so latency
  stays low and the link never queues up.
- Frame format: baseline JPEG, exactly 1024 px wide, height a multiple of 16 at a row offset y0 that is a multiple of 8
  (progressive JPEG is not supported by the hardware decoder). Protocol details are in the header of main/main.c.
- The firmware allocates three 1024x608 buffers that serve as both JPEG output and LCD frame buffers (the engine writes whole
  16-row MCU rows, hence 608); the panel flips between them, so there is no tearing and no pixel copying. If the panel refuses
  user buffers it falls back to copying (logged at boot as "copy-fallback").
- Serial log (USB-Serial-JTAG, COM59) prints link/IP events and `fps / KB/s / decode ms` every 2 s while streaming.
