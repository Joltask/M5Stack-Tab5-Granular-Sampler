Tab5 Granular Sampler
M5Stack Tab5 (ESP32-P4, 1280x720 touch, ES8388 codec, SD slot)

- WAV files (8/16/24-bit PCM, 32-bit float, mono/stereo) from SD card,
  with a folder browser
- Sample is held entirely in PSRAM
- LOOP mode : varispeed loop with start/length
- GRAIN mode: granular synthesis (position, size, density, pitch, spray,
  pan spread, scan, reverse-grain probability)
- L/G MIX   : equal-power crossfade between the loop and grain engines
- 2 LFOs    : modulate POS, PITCH, CUTOFF, grain SIZE or LEVEL
- FX: drive -> SVF filter (LP/BP/HP) -> ping-pong delay -> reverb
- 16 presets stored on the SD card (/presets/pNN.txt)
- Battery indicator (level, charging state) sitting flush on top of the level meter,
  in a panel to the right of the waveform display
- Retro UI in grayscale: 80s hardware-sampler look (bevelled panels, LED buttons,
  LCD readouts, CRT-style display with scanlines, shaded label stripes)
- Battery charging: the IP2326 charger is enabled explicitly, so the battery charges
  whenever USB-C power is connected (see CHARGE_ENABLE)
- Output routing: speaker is muted while headphones are plugged in
  (or always off, see SPEAKER_POLICY)

Requires: M5Unified + M5GFX (recent version with Tab5 support),
arduino-esp32 3.3.x (ESP32-P4), PSRAM enabled.

FLASH with Arduino IDE

<img width="1280" height="720" alt="retro_ui_preview" src="https://github.com/user-attachments/assets/2c0f6180-e822-454b-b229-924b639f99dc" />
