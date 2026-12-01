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

Requires: M5Unified + M5GFX (recent version with Tab5 support),
  arduino-esp32 3.3.x (ESP32-P4), PSRAM enabled.

FLASH with Arduino IDE

<img width="3745" height="2425" alt="Tab5GranularSamplerPreview" src="https://github.com/user-attachments/assets/e43a5eff-ade5-4d6c-aaa1-273492c05bee" />
