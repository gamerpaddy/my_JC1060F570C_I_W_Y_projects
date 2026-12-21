# RSP1 touch SDR on the JC1060F570C (ESP32-S31)

SDRplay RSP1 on the **USB2 Type-C "High Speed" port** (USB host, HS) -> spectrum/waterfall + demodulation on the 1024x600 touch screen,
audio on the board speaker (ES8389 + NS4150). No Wi-Fi, no web interface.

## Hardware
* The HS port is wired sink-only (VBUS goes *into* the board, CC = 5.1k pull-down): the board cannot power the RSP1.
  Use an OTG adapter/cable that injects external 5 V into VBUS (the RSP1 takes ~300-400 mA), or a self-powered arrangement.
  No hub support is compiled in - connect the RSP1 directly.
* Antenna on the RSP1. Speaker on CN1.

## Use
Power up; with the RSP1 attached it starts automatically (last settings are restored from flash).
* Tap/drag on spectrum or waterfall: tune (snaps to STEP). Tap the big frequency: keypad (MHz / kHz). `<< < > >>` = +-10/1 steps.
* Modes WFM NFM AM USB LSB CW, sliders VOL / SQL (0 = off) / IF GAIN, LNA, MIXER, SPAN (ADC rate 1.5/3/6 MS/s), DEEMP (50/75 us), PRESETS.
* START/STOP, MUTE, LIGHT (backlight). Header: S-meter (dBFS of the channel) and stream counters (lost/drop/err).

## Build / flash (ESP-IDF v6.1, preview target)
```powershell
$env:IDF_TOOLS_PATH='C:\Espressif\tools'; . C:\esp\v6.1\esp-idf\export.ps1
python "$Env:IDF_PATH\tools\idf.py" --preview -p COM59 flash
```

## Code
* `main/rsp1.c` USB host driver (from the usbotg project), `dsp.c` DDC (NCO+CIC4+FIR -> 192 kS/s IQ), `spectrum.c` 1024-pt FFT rows.
* `main/demod.c` 192k IQ -> WFM (discriminator, 50/75us), NFM/AM/SSB/CW (48 k channel filter, AGC), adaptive resampler to the I2S clock, squelch.
* `main/gui.c` GUI, tuning logic, NVS settings, controller task. `main/board.c` LCD/touch/audio init (from hwtest).
* `components/usb`: espressif/usb 1.5.0 + the high-bandwidth isochronous patch (needed for the RSP1's 3x1024 B/micro-frame).
