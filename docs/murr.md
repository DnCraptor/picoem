# Testing Murr firmware in picoem

This audit used [Murr 0.2.0 at ab96d22](https://github.com/rh1tech/murr/tree/ab96d22af6042be3d3b16b9b188bed094955b189), Pico SDK 2.2.0 and the serial [rp2350-run](../crates/rp2350-run/README.md) runner. The tests ran firmware built from the SDK examples in picoem. We compared separate register and timing probes with an [RP2350B A2](rp2350-a2.md).

The [board catalogue](https://github.com/rh1tech/murr/blob/ab96d22af6042be3d3b16b9b188bed094955b189/boards/gen/boards.json) has 17 RP2350B, 9 RP2350A and 4 RP2040 targets. These counts include generic and paired targets. The table below lists the paths that were tested. The RP2350 runner reports a QFN80 chip. An image built for QFN60 can run, but that does not test automatic package identification.

## Verified paths

| Interface | Firmware and options | Observed result |
|---|---|---|
| QMI PSRAM | M2 `hello`, `PSRAM=8` and `PSRAM_CS=47`, `8` or `0`. M1 with `PSRAM_CS=19` | The SDK found 8192 KiB on the requested GPIO, read ID 0D 5D and passed its memory test. GPIO0 is a valid CS. |
| Boot flash | M2 `flash`, `FLASH=16`, no flash file | JEDEC EF 40 18. The virtual sector test verified firmware protection, erase, page programming, rejection of a 0-to-1 write and core 1 recovery. |
| Watchdog | M2 `hello`, UART and `~RST~` | A second boot banner identified a forced watchdog reset. The new session accepted a command and found PSRAM again. |
| microSD | Murr `sd`, five configurations below | Each wrote, read and removed a 1 MiB file. The M2 PIO SPI test also ran with `TIMING=1`. Zero bad words, CRC errors, token errors or retries. |
| HDMI / VGA | M2 `diag` with `SCREEN=HDMI` and M2 `video` with `FRANK_VIDEO_OUT=vga`, `SCREEN=VGA` | HSTX produced a colour grid and a test pattern respectively. HDMI audio packets are outside this check. |
| PWM / I2S | M2 `audio`, build with `FRANK_TEST_AUDIO_OUT=pwm` or `i2s` and use matching `SOUND=PWM` or `I2S` | Both channels contained the test tone near 440 Hz. The WAV headers reported 44102 and 44100 Hz respectively. |
| PS/2 | M2 `input`, `USB=COMPUTER KEYBOARD=1 MOUSE=1` | Both key events arrived. The mouse completed its reset and wheel negotiation. A move of 12,7 produced 12,−7 in the SDK's coordinates. |
| NES | M2 `input`, `PAD=1` | A + Right produced 0x28 on pad 1, then zero after release. |
| Native USB | M2 `input` with the native host and UART console | A virtual keyboard sent press and release events. A separate mouse run delivered motion and wheel events. |
| USB storage | M2 `diag` with `FRANK_USB_MSC=ON`, native host and `USB=STICK` | The SDK enumerated a virtual mass-storage device and read its capacity. This does not establish filesystem write coverage. |

### Reproduce the SD checks

Configure [examples/sd](https://github.com/rh1tech/murr/tree/ab96d22af6042be3d3b16b9b188bed094955b189/examples/sd) with `FRANK_BOARD` set to the board ID below, `FRANK_CONSOLE=uart` and `FRANK_USB_HOST=none`. The M2 PIO variant also sets the C preprocessor definition `FRANK_SD_FORCE_PIO=1`. For a clean test use a disposable directory for `SD`. An image file would receive real writes.

| Board | PSRAM CS | SD controller | SD CS |
|---|---:|---|---:|
| M2 | 8 | SPI0 | 5 |
| M1 | 19 | SPI0 | 5 |
| OL | 8 | SPI1 | 9 |
| Z0 | 47 | SPI1 | 43 |
| M2 with PIO SPI | 47 | PIO | 5 |

After building the runner, create a file named `sd.script` with these lines.

```text
until sdstat:
console ~C sdtest WRITE~
until OK sdtest
```

For example, from the picoem checkout in PowerShell, run the Z0 test with the UF2 in the current directory.

```powershell
cargo build --release --locked -p rp2350-run
New-Item -ItemType Directory -Force virtual-card | Out-Null
./target/release/rp2350-run.exe z0_sd.uf2 FLASH=16 PSRAM=8 PSRAM_CS=47 SD=virtual-card SD_BUS=SPI1 SD_CS=43 MS=2250 SCRIPT=sd.script
```

Require `sdtest: PASS`, 1048576 bytes in each direction and zero error counters. The final command acknowledgement alone does not prove success. The hardware SPI model checks the controller and chip select. It does not check the mux of each SPI data pin. The PIO card in the CLI uses GPIO6, 7 and 4 for SCK, MOSI and MISO.

## What still needs a model

| Priority | Missing part | Evidence and first useful test |
|---|---|---|
| 1 | Board wiring and package selection | The runner fixes several connections to M2. The OL HSTX firmware ran, but its HDMI pairs are D0, clock, D2, D1 with the opposite polarity. The M2 monitor could not recover an image. Import a small board profile from the catalogue, including package, pin signature, UART, PS/2, I2S, PWM and HDMI pairs. Require the OL and M2 colour bars to decode correctly. |
| 1 | PIO video and HDMI audio capture | The M1 and M2 PIO video examples reached the video backend but produced no image in the HSTX monitor. Feed serial PIO pin edges into a TMDS receiver. Decode audio data islands and verify sample counts and channel order across picture changes. This is the main audio gap for Pico PlayStation. |
| 1 | Native four-bit SDIO | AF, NA, NB and ZX use SDIO. NB repeatedly received no CMD8 or ACMD41 response. SPI mode cannot answer a native SD command. Start with CMD, clock and DAT0–3, initialization and block CRCs. Verify both mount and a write/read test. |
| 2 | USB hubs, PIO-USB and gamepads | Eleven RP2350 targets declare a hub. Five declare a PIO-USB port. The runner connects one native USB peer. It cannot attach a USB device to the PIO pins, enumerate a hub tree or provide the HID gamepad and XInput descriptors used by Murr. Test a keyboard and mouse together, hot unplug, then pad axes and buttons. |
| 2 | I2C devices | The controller has no responding slave on the default bus. DS3231 at 0x68 and RV-3032 at 0x51 need BCD time and status flags. TLV320DAC3100 and ES8311 share 0x18 on different boards. PCM5122 uses 0x4c. Select devices per board and verify codec reset, mute and routing alongside I2S. NB also has a PCF8574. |
| 2 | Other display and input devices | The M2 TFT example reached its backend. The existing character LCD decoder cannot receive ST7789 or ILI9341 commands. Composite video needs a sampled DAC waveform and sync decoder. The NES model has one eight-button shift register. A second pad and SNES buttons need independent data and longer reports. |
| 3 | Multiple chips and external buses | NA/SL and NB/SB need two independently clocked chips connected by PIO, DMA and frame sync. Rev B reverses the link wiring. XT needs an external 8086 bus peer, including clock, reset and ready. Running a second MCU core cannot represent these devices. |

Other boundaries include PIO v1 neighbour IRQ operations and random RX FIFO access, partial watchdog reset domains, BOOTSEL transitions, USB isochronous traffic, electrical timing and simultaneous bus contention. The threaded runtime has separate limits, including incomplete PIO register readback and DMA scheduling. Use the serial runtime for these checks.

## Where to look

- [Murr board definitions](https://github.com/rh1tech/murr/tree/ab96d22af6042be3d3b16b9b188bed094955b189/boards) and [driver sources](https://github.com/rh1tech/murr/tree/ab96d22af6042be3d3b16b9b188bed094955b189/drivers)
- [Runner wiring](../crates/rp2350-run/src/outside.rs), [device selection](../crates/rp2350-run/src/keys.rs) and [USB peers](../crates/rp2350-run/src/usb.rs)
- [Monitor](../crates/picoem-devices/src/monitor.rs), [SD model](../crates/rp2350-emu/src/peripherals/sdcard.rs) and [I2C controller](../crates/rp2350-emu/src/peripherals/i2c.rs)
