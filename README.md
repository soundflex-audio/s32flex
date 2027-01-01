# S32flex

**Run SoundGrid, AES67 and AES50 on the same device!**

Open-source FPGA and MCU firmware for the Behringer S32 and Midas DL32 stageboxes.

Send **all 32 inputs at 96 kHz** to one SoundGrid computer over the two built-in 100 Mb/s ports with LACP.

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
| Sample rates | ✅ | SoundGrid 44.1 / 48 / 88.2 / 96 kHz · AES67 48 kHz | 48 kHz only |
| **96 kHz with LACP** | ✅ | **32 SoundGrid channels to one computer** (11 + 11 + 10, 32 frames per packet)¹ | — |
| **96 kHz full duplex with LACP** | ✅ | **47 TX / 28 RX** over SoundGrid¹ | — |

¹ Both LACP configurations were tested on an S32 running `357cc68`. In the full-duplex test,
the S32 sent all 32 inputs to a computer, duplicated 15 of them to a second device
and received 28 channels from that device. TX and RX count network channels.

<sub>Under development. Use MCU and FPGA images from the same build. The <code>main</code> branch supports SoundGrid only.</sub>

## Ethernet and routing

Start with one Ethernet cable and the default `auto` port policy. Each port
is 100BASE-TX. For two connections to the same managed switch, use one
dynamic LACP group with both members on the same audio VLAN. Check that
both members are selected and forwarding. The console command `w` shows
the current role, including `probing`, `standby` or `lacp`.

- Yellow indicates Ethernet link or activity. During automatic standby a
  steady red secondary LED can indicate that the port is held in reserve.
  Red can also indicate a fault. An active, locked AES50 link shows green.
- Link-up can precede forwarding. Wait for the replacement link to forward
  traffic before removing the other cable. On managed switches, check
  spanning tree on the logical aggregate as well as member selection.
  Only use an edge port for an endpoint that cannot bridge the network.
- For management, DHCP requests advertise `S32flex-XXXXXX` using the last
  three bytes of the main MAC in uppercase hex. If DHCP is unavailable,
  use `w` to find the link-local address.

### SoundGrid bandwidth

Each transmitted sample occupies four bytes. At 96 kHz, 32 channels use
98.304 Mb/s before framing. Use two active links for this load. The device
places whole streams on ports. The switch independently selects the link
for traffic arriving at the stagebox.

The scheduler allows up to eight transmit streams and budgets 85 Mb/s per
port, with additional reservations for control traffic on the primary
port, AES67 and bridging. At 8, 16 and 32 frames per packet, the maximum
channel counts per stream are 40, 22 and 11 respectively. Clock streams
and additional destinations also consume capacity. A route that fits on
two ports may exceed the capacity of one after a failure.

If a patch is silent, check `s` for a nonzero `rej` and verify reception at
the destination. A controller can list a configured route with zero errors
even when the transmitter has no room for that stream. Reduce the number
of destinations or channels, or restore both aggregate members.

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

## Console diagnostics

The USB CDC console accepts single characters. Use `w` for the active
port role and management address, and `s` for control-plane statistics.
In `s`, `rej` counts streams excluded from the current transmit plan and
`drop` counts failed control transmissions. These differ from the FPGA
packet counters below. Use `d` for an extended diagnostic report when
idle. It runs in steps and a mute request can interrupt the report.
Wait for completion before sending another command. Prefer `Q` for routine
monitoring during audio.

### Counter snapshots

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

Disconnect or mute downstream amplification before updating. Use
[s32flasher](https://github.com/soundflex-audio/s32flasher) in Chromium or
Edge with the original firmware for your model and a matching S32flex
firmware pair. Verify clock lock, routing, preamp gain and phantom power
before reconnecting amplification.

## Firmware Assets

This repository does not include stock Behringer firmware binaries or bootloader XOR keys. Provide your own key file when packing images with `mcu/tools/s32_image.py`.

## License

GPL-3.0-only ([LICENSE](LICENSE)).

## Credit

- [WavesProtocol](https://github.com/shaneyake/WavesProtocol)
- [SoundFlex](https://github.com/soundflex-audio/soundflex)
- [OpenStagebox](https://github.com/OpenMixerProject/OpenStagebox)
- [AES50v2](https://github.com/DrEVILish/AES50v2)
