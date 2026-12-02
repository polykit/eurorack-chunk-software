# CHUNK – 4-Voice WAV Player

CHUNK plays your own WAV samples from a microSD card. Four trigger inputs fire four voices, each with its own sample, and two gate inputs add accent and reverse playback to every hit. The samples are organised in ten banks that you can switch by knob or CV. A second layer of controls behind the ALT button sets the decay and the start point of the samples. The module is built around a Raspberry Pi Pico 2 and a PCM5102A audio DAC. This repository contains its open-source firmware.

[Find more details on my website](https://polykit.rocks/chunk)

![CHUNK 4-Voice WAV Player](eurorack-chunk-module.jpg)

## Key features

- 4 voices, one sample per trigger input
- Samples from a microSD card, 10 banks of 4 samples
- Bank select by knob, also per CV
- Pitch control for voices 1+2 and 3+4 (0.5× to 2×, one octave each way), also per CV
- Accent gate input (+6 dB) and reverse gate input, sampled with every trigger
- ALT layer: decay for voices 1+2 and 3+4, sample start point
- CV inputs 0-3.3V, attenuated by the knob
- Trigger LEDs
- Two audio outputs: voices 1+2 on OUT A, voices 3+4 on OUT B
- Low latency: samples start from RAM, without waiting for the SD card
- Raspberry Pi Pico 2 (RP2350), open-source firmware in C
- PCM5102A 32-bit stereo audio DAC
- 10HP wide

## SD card

CHUNK needs a microSDHC card (4-32 GB, FAT32). The samples go into `samples/bank1` to `samples/bank10`, named `t1.wav` to `t4.wav` (one per trigger input). Upper or lower case doesn't matter, and a missing file just leaves that voice silent.

### Recommended sample format

- WAV, 16-bit PCM, mono, 44.1 kHz (other sample rates play at the wrong pitch)
- Peaks around -3 dBFS, so that two voices and the +6 dB accent have some headroom
- No silence at the start, so the hit sounds right on the trigger
- Any length: the first ~0.3 s play from RAM, the rest is streamed from the card

`convert_wav.sh` converts any audio file that [ffmpeg](https://ffmpeg.org) can read:

```
$ ./convert_wav.sh input.mp3 t1.wav
```

The `samples` folder contains a basic sample library of 10 banks, free to use in your music, royalty-free. Copy the folder to the root of the SD card. `samples/README.TXT` lists every sound.

## Flashing the firmware

Download the firmware file (for example `polykit_chunk_1.0.0.uf2`) from the [latest release](https://github.com/polykit/eurorack-chunk-software/releases/latest).

1. Disconnect the module from the Eurorack power supply.
2. Hold the BOOTSEL button on the Pico 2 while connecting it to your computer via USB.
3. The Pico shows up as a USB drive named `RP2350`. Copy the `.uf2` file onto it.
4. The Pico restarts with the new firmware, and the drive disappears. Disconnect the USB cable.

To check the version, open the Pico's USB serial port with any serial monitor (for example `screen /dev/ttyACM0` on Linux, or the Arduino IDE serial monitor). CHUNK prints its name and firmware version when the port is opened.

## Build

You need the [Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk) (with `PICO_SDK_PATH` set), CMake and the `arm-none-eabi` GCC toolchain. pico-extras (I2S audio) and FatFs are git submodules:

```
$ git clone --recursive https://github.com/polykit/eurorack-chunk-software.git
$ cd eurorack-chunk-software
$ make
```

If you cloned without `--recursive`, run `make submodules` first. The firmware ends up in `build/polykit_chunk_<version>.uf2` (for example `polykit_chunk_1.0.0.uf2`); the version is set in the Makefile.

The firmware supports only the Raspberry Pi Pico 2 (RP2350). The original Pico (RP2040) doesn't have enough RAM for it.

For debug output over USB serial (trigger hits, input levels, SD card init), configure with `cmake -DCHUNK_DEBUG=ON ..` in `build/`.

## Upload

After building, the Makefile can flash the Pico 2 for you. Put it into BOOTSEL mode as described in [Flashing the firmware](#flashing-the-firmware), then run `make upload`:

```
$ make help
Available targets:
  all        - Build the project (default)
  build      - Same as 'all'
  clean      - Remove build directory
  rebuild    - Clean and rebuild from scratch
  submodules - Update git submodules (init and recursive)
  release    - Clean build, tag v1.0.0 and publish a GitHub release with the UF2
  upload     - Build and copy the UF2 to a Pico 2 in BOOTSEL mode (UF2_MOUNT=/media/$USER/RP2350)
  upload-picotool - Build and flash with picotool
  help       - Show this help message

Override the mount point: make upload UF2_MOUNT=/Volumes/RP2350
```

## License

This work is licensed under the [Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License](https://creativecommons.org/licenses/by-nc-sa/4.0/), see [LICENSE.txt](LICENSE.txt).
