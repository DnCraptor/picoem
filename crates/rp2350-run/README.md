# rp2350-run

Runs a firmware image on the emulated RP2350: from the boot ROM on, both
cores, with UART0 on the console. The emulator is `rp2350-emu`; this is what
stands around the chip: memory, a card, a monitor, a listener, a keyboard, a
mouse, a pad, what is in the USB port and what is at a serial line, and a
script that uses them.

```bash
cargo run --release -p rp2350-run -- firmware.uf2 FLASH=4 PSRAM=8 SD=card
```

The image is a `.uf2`, an `.elf` or a `.bin` for the start of the flash.

See [tested Murr configurations](../../docs/murr.md) for peripheral examples and
[RP2350B A2 measurements](../../docs/rp2350-a2.md) for timing limits.

## Keys

Omit the device key to leave that device disconnected. `PSRAM_CS=0` and `SD_CS=0` both select GPIO0.

| Key | |
|---|---|
| `BOARD=M1` | which pins all below is at, see Boards; `M2` if not given |
| `FLASH=4` | a flash chip on chip select 0: 1, 2, 4, 8 or 16 MB. It can be erased and programmed; the file is not changed |
| `FLASH_FILE=FILE` | what the flash holds from one run to the next: read at the start if the file is there, the image over it, and written at the end |
| `PSRAM=8` | a PSRAM chip on chip select 1: 2, 4, 8 or 16 MB |
| `PSRAM_CS=47` | GPIO wired to PSRAM CS1n. Valid pins are 0, 8, 19 and 47. Omit this key to connect CS1n directly. |
| `SD=PATH` | an SD card on the board's SPI. An image file is read and written. Of a folder, a FAT32 card is made in memory: what the firmware writes there is gone at the end |
| `SD_BUS=SPI1` | `SPI0`, `SPI1`, or `PIO` for a firmware that drives the card at the board's pins by a PIO program. The board's SPI if not given |
| `TIMING=64` | Model flash and PSRAM wait states from the QMI registers, in steps of 1 to 1024 clocks. The default omits these wait states. |
| `SD_CS=5` | GPIO 0 through 47 for chip select, the board's if not given |
| `SCREEN=HDMI` | a monitor on the HDMI socket or, `SCREEN=VGA`, on the VGA one; from HSTX or from a PIO block, whichever the board has there |
| `SOUND=PWM` | a listener at the sound's pins: two PWM outputs or, `SOUND=I2S`, a DAC |
| `KEYBOARD=1` | a PS/2 keyboard |
| `MOUSE=1` | a PS/2 mouse with a wheel. A console on UART0 has the same pins as this or the keyboard |
| `PAD=1` | an NES pad at the board's pins, or at others with `PAD=CLK,LATCH,DATA`, such as `PAD=20,26,21` for Pico PlayStation |
| `USB=KEYBOARD` | what is in the USB port at the start: `KEYBOARD`, `MOUSE`, `STICK`, `COMPUTER`, or a serial adapter, `ACM` or `CH340`. A script can change it |
| `STICK=PATH` | what the USB stick holds: an image or a folder, as with `SD` |
| `USB_SERIAL=PORT` | what is at the other end of the serial adapter in the USB port: a program at that TCP port of this computer |
| `SERIAL=38:PORT` | the same for a UART of the chip: TX is GPIO 38, RX the next one |

Use `PSRAM=8 PSRAM_CS=8` for the M2P2 or `PSRAM=8 PSRAM_CS=47` for the
WeAct RP2350B board wired as in RP8086. The firmware must route function 9
to the selected pad and enable its output. A disconnected chip does not
answer the ID command or receive writes. Cached reads can still hit, so
verify the wiring through the uncached window at `0x15000000`.

With `TIMING=1`, the runner advances peripherals every system clock.
This costs more host time. DMA reads can remain in flight while the CPU
continues to run. The model tracks one outstanding beat at a time.

Use `TIMING=64` to run a firmware for many seconds. Both cores still pay
for each flash and PSRAM transfer, but SRAM contention is not modeled and
a core can see the other core or a peripheral up to 64 clocks late. In a
dual-core firmware that runs from SRAM and PSRAM, the busy time of core 0
in steps of 8, 64 and 256 clocks differed by less than 0.2%. Six seconds
took 210, 109 and 90 seconds. Without `TIMING` the same firmware runs up to
2.3 times faster than on the board, so it can miss faults that need a late
core.

Firmware writes to either window's TIMING, RFMT and
WFMT registers change the cost of later transfers. The model uses the
divider, command and address widths, suffix, dummy clocks, data width,
DTR and the actual transfer size. It accounts for receive delay, chip
select setup, hold, deselect, cooldown, maximum select and page breaks.
Cache hits do not start a transfer. This estimates digital timing and
does not predict whether a board can operate at a given clock rate.

The runner honors SDK watchdog restarts through the boot ROM when
PSM.WDSEL selects both cores and the peripheral reset controller.
The watchdog uses the TICKS divider. SRAM, watchdog scratch words,
external memories and attached devices survive the reboot. A script
can wait for a second banner without starting another process. Selective
domain resets and a ROM request to enter BOOTSEL remain separate cases.

With `SCREEN` and `SOUND` a firmware's detection by the pins works too: the
first two pins of the video are held low with `VGA`, the sound's with `PWM`.

## Boards

| `BOARD` | Board | Video | SD: SCK MOSI MISO CS | Keyboard, mouse: CLK, DAT | Pad: CLK LATCH DATA | I2S: data BCLK LRCK | PWM |
|---|---|---|---|---|---|---|---|
| `M2` | Murmulator 2.0 | HSTX 12-19 | SPI0 6 7 4 5 | 2 3, 0 1 | 20 21 26 | 9 10 11 | 10 11 |
| `M1` | Murmulator 1.x | PIO 6-13 | SPI0 2 3 4 5 | 0 1, 14 15 | 14 15 16 | 26 27 28 | 26 27 |
| `PC` | Olimex RP2040-PICO-PC | HSTX 12-19 | SPI0 6 7 4 22 | 0 1, 2 3 | 5 9 20 | | 27 28 |
| `RP2350PC` | Olimex RP2350pc | HSTX 12-19 | SPI1 10 11 24 9 | | | 31 30 29 | |
| `PIZERO` | Waveshare RP2350-PiZero | PIO 32-39 | SPI1 30 31 40 43 | 2 3, 0 1 | 4 5 7 | 10 11 12 | 10 11 |
| `CORE2` | FRANK Core 2 | HSTX 12-19 | SPI0 6 7 4 5 | | | 9 10 11 | |

`RP2350PC` and `CORE2` have HDMI only. The RP2350pc's sound chip, an ES8311,
takes what is written by I2C and has no effect on the samples that are recorded.

The run:

| Key | |
|---|---|
| `MS=1000` | simulated time limit in milliseconds, including the boot ROM and time in WFI |
| `UNTIL=TEXT` | stop when UART0 sends this nonempty text. Exit with code 1 if the deadline expires first |
| `INPUT=TEXT` | typed on the console, `\r` and `\n` as in C |
| `SCRIPT=FILE` | what the user does, see below. Without `UNTIL` the run ends with the script; if `MS` is over before, the exit code is 1 |
| `PICTURE=FILE` | at the end, the screen as a PNG |
| `RECORD=FILE` | the sound, from the start to the end, as a WAV of 16 bits, two channels, at the rate that the firmware plays |
| `DUMP=FILE` | at the end, the SRAM as from 0x20000000 |
| `BOOTROM=FILE` | another boot ROM than the one inside, `roms/rp2350/bootrom-combined.bin` |

What the UART says goes to the standard output, all else to the standard
error. `RUST_LOG=warn` shows what the emulator does not model and the
firmware touches. The exit code is 2 if the run could not start.

The runner checks UART0 at the end of each emulator step. It counts the
cycles that elapsed at the current system clock rate. A step that ends
after the deadline cannot satisfy `UNTIL`.

## A test

pico-pxa's console takes commands as `~C command~` and answers `OK command`:

```bash
rp2350-run pico-pxa-UART.uf2 FLASH=16 PSRAM=8 SD=card MS=20000 'INPUT=~C run files.exe~' 'UNTIL=OK run'
```

The same as a user sees it, with a build that has its console on the screen:

```
# start.txt
wait 4500
type run window.exe\r
wait 1000
picture before.png
mouse 60 40
hold
mouse 40 40
drop
picture after.png
key Esc
```

```bash
rp2350-run pico-pxa.uf2 FLASH=16 PSRAM=8 SD=card MS=20000 SCREEN=HDMI KEYBOARD=1 MOUSE=1 SCRIPT=start.txt
```

## Scripts

One command a line, one after the other; `#` begins a line that is skipped.

| Command | |
|---|---|
| `wait MS` | so long of the chip's time |
| `until TEXT` | until the console says that, after what the last `until` found |
| `console TEXT` | typed on the console, `\r` and `\n` as in C |
| `type TEXT` | typed on the keyboard, a US one, 20 keys a second |
| `key Win+F11` | keys pressed together and released |
| `press NAME`, `release NAME` | one key: `A`, `7`, `F1`, `Esc`, `Enter`, `Space`, `Left`, `PgUp`, `Num5`, `Shift`, `Ctrl`, `Alt`, `Win`, ... |
| `mouse DX DY` | the mouse moves by that many counts, to the right and down |
| `wheel N` | the wheel turns, towards the user if `N` is above 0 |
| `click`, `click right`, `click middle` | a button down and up |
| `hold`, `drop` | the button down, the button up; `right` and `middle` as with `click` |
| `plug WHAT`, `unplug` | `keyboard`, `mouse`, `stick`, `acm`, `ch340` or `computer` goes into the USB port, or what is there goes. The firmware sees one device go before the next one comes, 150 ms later |
| `disk read BLOCK COUNT FILE` | the computer in the USB port reads blocks of 512 bytes from the board's disk into a file |
| `disk write BLOCK FILE` | it writes a file there |
| `disk eject` | it ejects the disk |
| `noise N` | the serial adapter in the USB port does not hear the next N acknowledgements, and sends the same data again |
| `pad A+Right` | what is held on the pad from now on: `A`, `B`, `Select`, `Start`, `Up`, `Down`, `Left`, `Right`; `pad` alone releases all |
| `picture FILE` | the screen as it is, as a PNG |

A command for something whose key is not given is an error at the start. The
next command waits until the device has sent all of the last. The firmware may
still add moves up that come one after the other: put a `wait` after
`mouse -999 -999`, which is to bring the pointer to the corner.

Keys go to the keyboard in the USB port, if there is one, and else to the PS/2
one; so do the mouse's moves. What is typed before the firmware has set a USB
keyboard up is lost.

## How the screen and the sound are taken

The monitor reads what a real one would: the symbols that HSTX shifts out,
with the sync in them, and not the firmware's frame buffer. So `picture`
fails if there is no picture a monitor could show. Its size is that of the
signal: with `HDMI` the active pixels; with `VGA`, which does not say where
they are, those of the standard mode with that many lines, or else all between
the syncs.

The recording has the samples as they come to the pins. With `I2S` they are
the ones the firmware has sent, bit by bit; with `PWM` the levels of the two
channels, in 16 bits.

## The USB port

The bus is modelled packet by packet, for both roles of the controller. A
keyboard and a mouse are low-speed devices, the stick is a full-speed one, and
all have the product id 1209:0001. The computer enumerates what it finds. A
serial port (CDC) becomes its terminal: what the firmware says there is on the
standard output, and `UNTIL`, `until`, `INPUT` and `console` are for it, too. A
disk (MSC) it reads, writes and ejects as the script says. Its own words are in
brackets, for `until`:

| The computer | |
|---|---|
| `[computer: 2e8a:0009 Pico]` | has found a device: its ids and its name |
| `[computer: a serial port]` | has opened it |
| `[computer: a disk of 534528 blocks]` | there is a medium in the disk |
| `[computer: the disk is empty]` | it has gone |
| `[computer: 8 blocks read]`, `8 blocks written`, `ejected` | a `disk` command is done |
| `[computer: the device is gone]` | the firmware has left the bus |
| `[computer: WRONG: ...]` | the device has not answered as it should |

## Serial lines

What is at a serial line, a modem or a Wi-Fi module, is a program of its own,
which listens at a TCP port of this computer before the run starts. The runner
connects to it, and the bytes go both ways as they are. In the chip's time they
go at the baud rate that the firmware has set, so a UART's FIFO can overflow,
and so can the 128 bytes that the USB adapter keeps for the host. The program
itself has the computer's time, which is faster: do not let it give up early.

A line has more than bytes. If the program listens at the next port too, it is
told there, one order a line: `speed 115384` when the baud rate changes, as the
divider makes it, and `reset` when the adapter's RTS goes off while DTR is off,
which starts an ESP32 at the usual circuit anew.

`SERIAL` is connected while both pins are given to the UART, function 2 or 11.
With UART0 there, the console is only at the USB port.

## Not there

USB hubs, isochronous transfers, remote wake-up, errors on the wire but for
`noise`; a restart by the watchdog; images for the SRAM; HSTX in coupled mode;
the time that HSTX's expander takes to get a word from its FIFO.
