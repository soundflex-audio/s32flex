# S32flex

Open-source SoundGrid FPGA and MCU firmware for the Behringer S32 and Midas DL32 stageboxes. Run SoundGrid, AES67 and AES50 on the same device!

## Important: Under Development

This dev branch contains **untested, in-development code** designed to support three protocols (SG, AES67, and AES50) running on the same firmware.

The code in the `main` branch has undergone at least 3 days of stability and field testing on actual hardware, but it supports only the SG protocol.

## Hardware

Verified on the hardware revision equipped with Lattice ECP5 `LFE5U-25F`, GigaDevice `GD32F303`, and 2x `KSZ8081` Ethernet PHYs. Other hardware revisions are untested.

### Interfaces & Mapping

| Interface | Status | SoundGrid / AES67 | AES50 |
| --- | :---: | --- | --- |
| XLR In 1-32 | ✅ | In 1-32 | TX 1-32 |
| XLR Out 1-16 | ✅ | Out 1-16 | RX 1-16 |
| ADAT OUT 1 | ✅ | DSPro AES Out 1-8 / AES67 17-24, 1x only | RX 17-24 |
| ADAT OUT 2 | ✅ | Silent | RX 25-32 |
| AES/EBU OUT A / B | ✅ | DSPro Phones 1-4 / AES67 25-28 | Mirror RX 13-16 |
| ULTRANET A / B | ✅ | Mirror Out 1-16, 1x only | RX 33-48 |
| EtherCON A / B | ✅ | SG, AES67, LACP, LAG, Switch | 48 kHz + Aux |
| Sync LEDs A / B | ✅ | Yellow, Red, Identify | Green, Red |
| MUTE ALL | ✅ | Hold to mute inputs and outputs | Hold to mute inputs and outputs |
| USB | ✅ | Bootloader, CDC console | Bootloader, CDC console |
| MIDI IN / OUT | ❌ | - | - |
| 44.1 / 88.2 / 96 kHz | ✅ | SG 44.1 / 48 / 88.2 / 96 kHz | 48 kHz only |

## Layout

- `fpga/`: ECP5 RTL, integrated testbench, and Yosys / `nextpnr-ecp5` / `ecppack` build script (`run.py`).
- `mcu/s32-core/`: Control-plane, preamp/48V, clock servo, and FPGA register logic.
- `mcu/s32-fw/`: Bare-metal `GD32F303` firmware (`thumbv7m-none-eabi`).
- `mcu/tools/s32_image.py`: Firmware image header CRC and XOR packer/verifier.

## Build

FPGA simulation and bitstream (requires `iverilog`, `yosys`, `nextpnr-ecp5`, `ecppack`):

```bash
python fpga/run.py sim
python fpga/run.py synth
```

MCU tests and bare-metal firmware:

```bash
cd mcu
cargo test --locked -p s32-core
python3 -B -m unittest discover -s tools
cargo build --locked -p s32-fw --target thumbv7m-none-eabi --release
llvm-objcopy -O binary target/thumbv7m-none-eabi/release/s32-fw s32.template
python3 -B tools/compact.py s32.template s32-fw.bin
```

The ELF and `s32.template` contain an expanded RAM initializer. **Only use
`s32-fw.bin` as input to the flasher or image packer.** The compacting step
checks the initialization records against the original bytes, including the
Flash routines that must run from SRAM. The release budget is 112 KiB after
padding, with 8 KiB each for the stock loader and settings on a 128 KiB MCU.

The MCU build uses 20 KiB of RAM and the optional indexed SoundGrid tables.
The console command `w` reports the chip's Flash density in KiB. The 128 KiB
layout uses record bases 0x0801E000 and 0x0801F000. Supported larger parts
keep the previous addresses 0x0803F000 and 0x0803F800. Unrecognized density
disables configuration reads and writes. The smaller layout still needs
hardware validation on the corresponding board revision.

## Bench diagnostics

Send a single lowercase `q` to the console (38400 8N1 or USB CDC).
Wait for the newline before sending another command. The firmware samples
the counters on request and sends at most one byte per main loop iteration.
The twelve hexadecimal words, in order, are

1. Reset status register at application entry (before clearing reset flags)
2. Untouched stack paint in bytes (approximate minimum spare stack)
3. Longest main loop in CPU cycles since startup (divide by 72 for microseconds)
4. Sample clock stalls since startup
5. Sample timestamp
6. Active SoundGrid token
7. Accepted RX packets
8. Rejected RX packets
9. Playback misses
10. Lost TX packets on A
11. Lost TX packets on B
12. Dropped control packets

Uppercase `Q` adds two words with matching FPGA firmware. Word 13 packs
early (upper 16 bits) and late (lower 16 bits) SoundGrid packets that match
a configured audio stream but fall outside the playback window. Word 14 counts
SoundGrid audio token mismatches addressed to this device. Use wrapping
deltas for each field. Word 8 also includes unrelated network traffic.
The playback miss counter counts per-channel transitions to missing data.
An empty SoundGrid receive table or a clock-only route ends playback
intentionally and suppresses this counter while no audio is expected.

Compare counter deltas across a run. A stopped sample timestamp on two
consecutive 50 ms checks forces mute even if PLL lock remains asserted.
Recovery requires converter initialization and the usual 500 ms stable period.

With matching FPGA firmware, planned rate, primary protocol and clock mode
changes request a 128-sample output fade via TRI_CTRL bit 22. MUTE ALL
interrupts the wait. Button presses and fault handling bypass the fade.

## Flashing

Use [s32flasher](https://github.com/soundflex-audio/s32flasher) to flash it in your chromium/Edge browser. Both official Behringer/Midas firmware and s32flex firmware is needed.

## Firmware Assets

This repository does not include stock Behringer firmware binaries or bootloader XOR keys. Provide your own key file when packing images with `mcu/tools/s32_image.py`.

## License

GPL-3.0-only ([LICENSE](LICENSE)).

## Credit

- [WavesProtocol](https://github.com/shaneyake/WavesProtocol)
- [SoundFlex](https://github.com/soundflex-audio/soundflex)
- [OpenStagebox](https://github.com/OpenMixerProject/OpenStagebox)
- [AES50v2](https://github.com/DrEVILish/AES50v2)
