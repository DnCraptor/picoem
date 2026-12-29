# rp2350-run

Runs a firmware image on the emulated RP2350: from the boot ROM on, both
cores, with UART0 on the console. The emulator is `rp2350-emu`; this is what
stands around the chip.

```bash
cargo run --release -p rp2350-run -- firmware.uf2 FLASH=4 PSRAM=8 SD=card
```

The image is a `.uf2`, an `.elf` or a `.bin` for the start of the flash.

## Keys

What a board has outside the chip is off if its key is not given, or 0:

| Key | |
|---|---|
| `FLASH=4` | a flash chip on chip select 0: 1, 2, 4, 8 or 16 MB. It can be erased and programmed; the file is not changed |
| `FLASH_FILE=FILE` | what the flash holds from one run to the next: read at the start if the file is there, the image over it, and written at the end |
| `PSRAM=8` | a PSRAM chip on chip select 1: 2, 4, 8 or 16 MB |
| `SD=PATH` | an SD card on SPI0. An image file is read and written. Of a folder, a FAT32 card is made in memory: what the firmware writes there is gone at the end |
| `SD_CS=5` | the GPIO of the card's chip select, 5 if not given |

The run:

| Key | |
|---|---|
| `MS=1000` | how much of the chip's time, 1000 ms if not given |
| `UNTIL=TEXT` | the end comes with this text on the console; without it in `MS` the exit code is 1 |
| `INPUT=TEXT` | typed on the console, `\r` and `\n` as in C |
| `DUMP=FILE` | at the end, the SRAM as from 0x20000000 |
| `BOOTROM=FILE` | another boot ROM than the one inside, `roms/rp2350/bootrom-combined.bin` |

What the UART says goes to the standard output, all else to the standard
error. `RUST_LOG=warn` shows what the emulator does not model and the
firmware touches. The exit code is 2 if the run could not start.

## A test

pico-pxa's console takes commands as `~C command~` and answers `OK command`:

```bash
rp2350-run pico-pxa-UART.uf2 FLASH=16 PSRAM=8 SD=card MS=20000 'INPUT=~C run files.exe~' 'UNTIL=OK run'
```

## Not there

A screen, sound, USB, a keyboard and a mouse; the UART's receive interrupts;
a restart by the watchdog; images for the SRAM.
