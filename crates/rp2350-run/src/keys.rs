//! Parse the firmware image and optional device settings.

use rp2350_emu::peripherals::io_bank0::GPIO_COUNT;

pub const USAGE: &str = "usage: rp2350-run IMAGE [KEY=VALUE]...
  IMAGE        .uf2, .elf or .bin (for the start of the flash)
External devices are optional. GPIO0 is a valid chip select.
  BOARD=M2     whose pins all that follows is at: M2 (Murmulator 2.0, also if
               not given), M1 (Murmulator 1.x), PC (Olimex PICO-PC),
               RP2350PC (Olimex), PIZERO (Waveshare), CORE2 (FRANK)
  FLASH=4      a flash chip of 4 MB on chip select 0 (1, 2, 4, 8, 16)
  FLASH_FILE=FILE
               what the flash holds, from the last run: read at the start if
               the file is there, the image over it, and written at the end
  PSRAM=8      a PSRAM chip of 8 MB on chip select 1 (2, 4, 8, 16)
  PSRAM_CS=47  check CS1n wiring on GPIO 0, 8, 19 or 47 (omit to skip the check)
  SD=PATH      an SD card: an image, which is written to as well, or
               a folder, whose files are copied to a FAT32 card in memory
  SD_BUS=SPI0  SPI0, SPI1, or PIO at the same pins; the board's SPI if not given
  SD_CS=5      chip-select GPIO 0 to 47, the board's if not given
  TIMING=1     follow the QMI registers and step peripherals every clock, or
               every N clocks with TIMING=N (up to 1024), which is faster
  SCREEN=HDMI  a monitor (HDMI, VGA)
  SOUND=PWM    a listener at the sound (PWM, I2S)
  KEYBOARD=1   a PS/2 keyboard
  MOUSE=1      a PS/2 mouse
  PAD=1        an NES pad, or PAD=CLK,LATCH,DATA at other pins
  USB=KEYBOARD what is in the USB port at the start (KEYBOARD, MOUSE, STICK,
               COMPUTER, and the serial adapters ACM and CH340); a script can
               change it
  STICK=PATH   what the USB stick holds: an image or a folder, as with SD
  USB_SERIAL=PORT
               what is behind the USB port's serial adapter: a program at
               that TCP port of this computer
  SERIAL=38:PORT
               the same at the chip's pins: TX is GPIO 38, RX the next one
the run:
  MS=1000      so much of the chip's time, 1000 if not given
  UNTIL=TEXT   until the console says that; exit code 1 if it does not in MS
  INPUT=TEXT   typed on the console, \\r and \\n as in C
  SCRIPT=FILE  what is done with keyboard, mouse and pad, line by line (see
               README.md); without UNTIL the run ends with it
  PICTURE=FILE at the end, the screen's picture as PNG
  RECORD=FILE  the sound as WAV
  DUMP=FILE    at the end, the SRAM as from 0x20000000
  BOOTROM=FILE another boot ROM than the one inside, of roms/rp2350";

use crate::board::{BOARDS, Board};

/// The cable that is plugged in, of the two that a board has.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Screen {
    Hdmi,
    Vga,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sound {
    Pwm,
    I2s,
}

/// What can be in the USB port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Usb {
    Keyboard,
    Mouse,
    Stick,
    Acm,
    Ch340,
    Computer,
}

pub const USB: [(&str, Usb); 6] = [
    ("KEYBOARD", Usb::Keyboard),
    ("MOUSE", Usb::Mouse),
    ("STICK", Usb::Stick),
    ("ACM", Usb::Acm),
    ("CH340", Usb::Ch340),
    ("COMPUTER", Usb::Computer),
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SdBus {
    Spi(usize),
    Pio,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PadPins {
    pub clock: u32,
    pub latch: u32,
    pub data: u32,
}

impl PadPins {
    fn parse(value: &str, here: Option<Self>) -> Result<Option<Self>, String> {
        let pins = match value {
            "0" => return Ok(None),
            "1" => return Ok(here),
            pins => pins,
        };
        let invalid =
            || format!("PAD={value} needs 0, 1 or three distinct GPIOs CLK,LATCH,DATA (0..47)");
        let mut values = pins.split(',');
        let mut pin = || gpio_number(values.next()?).map(u32::from);
        let clock = pin().ok_or_else(invalid)?;
        let latch = pin().ok_or_else(invalid)?;
        let data = pin().ok_or_else(invalid)?;
        if values.next().is_some() || clock == latch || latch == data || clock == data {
            return Err(invalid());
        }
        Ok(Some(Self { clock, latch, data }))
    }
}

#[derive(Debug)]
pub struct Keys {
    pub board: &'static Board,
    pub image: String,
    pub bootrom: Option<String>,
    /// MB
    pub flash: usize,
    pub flash_file: Option<String>,
    pub psram: usize,
    pub psram_cs: Option<u8>,
    pub sd: Option<String>,
    pub sd_cs: u8,
    pub sd_bus: SdBus,
    /// Clocks in a step with the wait states of the flash and the PSRAM, by the QMI registers. 0: without them.
    pub timing: u32,
    pub screen: Option<Screen>,
    pub sound: Option<Sound>,
    pub keyboard: bool,
    pub mouse: bool,
    pub pad: Option<PadPins>,
    pub usb: Option<Usb>,
    pub stick: Option<String>,
    pub usb_serial: Option<u16>,
    /// The GPIO of TX, and the TCP port.
    pub serial: Option<(u32, u16)>,
    pub ms: u64,
    pub until: Option<Vec<u8>>,
    pub input: Vec<u8>,
    pub script: Option<String>,
    pub picture: Option<String>,
    pub record: Option<String>,
    pub dump: Option<String>,
}

fn gpio_number(value: &str) -> Option<u8> {
    value
        .parse()
        .ok()
        .filter(|&pin| usize::from(pin) < GPIO_COUNT)
}

fn number(key: &str, value: &str) -> Result<u64, String> {
    value
        .parse()
        .map_err(|_| format!("{key}={value}: not a number"))
}

fn megabytes(key: &str, value: &str, sizes: &[u64]) -> Result<usize, String> {
    match number(key, value)? {
        0 => Ok(0),
        n if sizes.contains(&n) => Ok(n as usize),
        _ => Err(format!("{key}={value}: one of {sizes:?} MB, or 0 for none")),
    }
}

/// A TCP port; 0: none.
fn tcp(key: &str, value: &str) -> Result<Option<u16>, String> {
    let port: u16 = value
        .parse()
        .map_err(|_| format!("{key}={value}: a TCP port, or 0 for none"))?;
    Ok((port != 0).then_some(port))
}

fn on(key: &str, value: &str) -> Result<bool, String> {
    match value {
        "0" => Ok(false),
        "1" => Ok(true),
        _ => Err(format!("{key}={value}: 1, or 0 for none")),
    }
}

/// One of the names in `of`; `0` or nothing: none.
pub fn one_of<T: Copy>(key: &str, value: &str, of: &[(&str, T)]) -> Result<Option<T>, String> {
    if matches!(value, "" | "0") {
        return Ok(None);
    }
    let known = of.iter().find(|(n, _)| n.eq_ignore_ascii_case(value));
    known.map(|(_, t)| Some(*t)).ok_or_else(|| {
        let names: Vec<_> = of.iter().map(|(n, _)| *n).collect();
        format!("{key}={value}: {}, or 0 for none", names.join(" or "))
    })
}

pub fn text(value: &str) -> Vec<u8> {
    value.replace("\\r", "\r").replace("\\n", "\n").into_bytes()
}

impl Keys {
    pub fn parse(args: &[String]) -> Result<Self, String> {
        // Other keys' defaults are the board's, wherever it stands
        let mut board = &BOARDS[0];
        for value in args.iter().filter_map(|arg| arg.strip_prefix("BOARD=")) {
            let boards = BOARDS.each_ref().map(|b| (b.name, b));
            board = one_of("BOARD", value, &boards)?.unwrap_or(&BOARDS[0]);
        }
        let mut no_pad = false;
        let mut keys = Keys {
            board,
            image: String::new(),
            bootrom: None,
            flash: 0,
            flash_file: None,
            psram: 0,
            psram_cs: None,
            sd: None,
            sd_cs: board.sd.cs,
            sd_bus: SdBus::Spi(board.sd_spi),
            timing: 0,
            screen: None,
            sound: None,
            keyboard: false,
            mouse: false,
            pad: None,
            usb: None,
            stick: None,
            usb_serial: None,
            serial: None,
            ms: 1000,
            until: None,
            input: Vec::new(),
            script: None,
            picture: None,
            record: None,
            dump: None,
        };
        for arg in args {
            let Some((key, value)) = arg.split_once('=') else {
                if !keys.image.is_empty() {
                    return Err(format!("{arg}: a second image\n{USAGE}"));
                }
                keys.image = arg.clone();
                continue;
            };
            let chip_select = || {
                gpio_number(value).ok_or_else(|| format!("{key}={value} needs a GPIO from 0 to 47"))
            };
            match key {
                "BOARD" => {}
                "FLASH" => keys.flash = megabytes(key, value, &[1, 2, 4, 8, 16])?,
                "FLASH_FILE" => {
                    keys.flash_file = (!matches!(value, "" | "0")).then(|| value.into())
                }
                "PSRAM" => keys.psram = megabytes(key, value, &[2, 4, 8, 16])?,
                "PSRAM_CS" => keys.psram_cs = Some(chip_select()?),
                "SD" => keys.sd = (!matches!(value, "" | "0")).then(|| value.into()),
                "SD_CS" => keys.sd_cs = chip_select()?,
                "TIMING" => {
                    keys.timing = number(key, value)?
                        .try_into()
                        .ok()
                        .filter(|&clocks| clocks <= 1024)
                        .ok_or_else(|| format!("{key}={value} needs 0 to 1024 clocks"))?
                }
                "SD_BUS" => {
                    keys.sd_bus = one_of(
                        key,
                        value,
                        &[
                            ("SPI", SdBus::Spi(board.sd_spi)),
                            ("SPI0", SdBus::Spi(0)),
                            ("SPI1", SdBus::Spi(1)),
                            ("PIO", SdBus::Pio),
                        ],
                    )?
                    .unwrap_or(SdBus::Spi(board.sd_spi));
                }
                "SCREEN" => {
                    keys.screen =
                        one_of(key, value, &[("HDMI", Screen::Hdmi), ("VGA", Screen::Vga)])?
                }
                "SOUND" => {
                    keys.sound = one_of(key, value, &[("PWM", Sound::Pwm), ("I2S", Sound::I2s)])?
                }
                "KEYBOARD" => keys.keyboard = on(key, value)?,
                "MOUSE" => keys.mouse = on(key, value)?,
                "PAD" => {
                    keys.pad = PadPins::parse(value, board.pad)?;
                    no_pad = value == "1" && board.pad.is_none();
                }
                "USB" => keys.usb = one_of(key, value, &USB)?,
                "STICK" => keys.stick = (!matches!(value, "" | "0")).then(|| value.into()),
                "USB_SERIAL" => keys.usb_serial = tcp(key, value)?,
                "SERIAL" if matches!(value, "" | "0") => keys.serial = None,
                "SERIAL" => {
                    let wrong = || format!("{key}={value}: GPIO:PORT, and TX's GPIO is even");
                    let (tx, port) = value.split_once(':').ok_or_else(wrong)?;
                    let tx = tx.parse().map_err(|_| wrong())?;
                    if tx % 2 != 0 || tx > 46 {
                        return Err(wrong());
                    }
                    keys.serial = tcp(key, port)?.map(|port| (tx, port));
                }
                "SCRIPT" => keys.script = Some(value.into()),
                "PICTURE" => keys.picture = Some(value.into()),
                "RECORD" => keys.record = Some(value.into()),
                "MS" => keys.ms = number(key, value)?,
                "UNTIL" if value.is_empty() => return Err("UNTIL needs nonempty text".into()),
                "UNTIL" => keys.until = Some(text(value)),
                "INPUT" => keys.input = text(value),
                "DUMP" => keys.dump = Some(value.into()),
                "BOOTROM" => keys.bootrom = Some(value.into()),
                _ => return Err(format!("{key}: no such key\n{USAGE}")),
            }
        }
        if keys.image.is_empty() {
            return Err(format!("no image\n{USAGE}"));
        }
        if keys.flash_file.is_some() && keys.flash == 0 {
            return Err("FLASH_FILE without FLASH".into());
        }
        if keys.psram_cs.is_some() && keys.psram == 0 {
            return Err("PSRAM_CS without PSRAM".into());
        }
        let lacks = [
            (
                "SCREEN=VGA",
                keys.screen == Some(Screen::Vga) && !board.video.vga,
            ),
            (
                "SOUND=I2S",
                keys.sound == Some(Sound::I2s) && board.i2s.is_none(),
            ),
            (
                "SOUND=PWM",
                keys.sound == Some(Sound::Pwm) && board.pwm.is_none(),
            ),
            ("KEYBOARD", keys.keyboard && board.keyboard.is_none()),
            ("MOUSE", keys.mouse && board.mouse.is_none()),
            ("PAD", no_pad),
        ];
        if let Some((key, _)) = lacks.iter().find(|(_, lacks)| *lacks) {
            return Err(format!("{key}: BOARD={} has no such socket", board.name));
        }
        if keys.picture.is_some() && keys.screen.is_none() {
            return Err("PICTURE without SCREEN".into());
        }
        if keys.record.is_some() && keys.sound.is_none() {
            return Err("RECORD without SOUND".into());
        }
        if keys.usb == Some(Usb::Stick) && keys.stick.is_none() {
            return Err("USB=STICK without STICK".into());
        }
        if matches!(keys.usb, Some(Usb::Acm | Usb::Ch340)) && keys.usb_serial.is_none() {
            return Err("a serial adapter without USB_SERIAL".into());
        }
        Ok(keys)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(args: &[&str]) -> Result<Keys, String> {
        Keys::parse(&args.iter().map(|s| s.to_string()).collect::<Vec<_>>())
    }

    #[test]
    fn nothing_outside_the_chip_unless_asked_for() {
        let k = parse(&["a.uf2"]).unwrap();
        assert_eq!((k.flash, k.psram, k.sd), (0, 0, None));
        assert_eq!((k.screen, k.sound), (None, None));
        assert!(!k.keyboard && !k.mouse && k.pad.is_none());
        let k = parse(&["a.uf2", "FLASH=16", "PSRAM=0", "SD=0"]).unwrap();
        assert_eq!((k.flash, k.psram, k.sd), (16, 0, None));
        assert_eq!(
            parse(&["a.uf2", "SD=c:\\card"]).unwrap().sd.unwrap(),
            "c:\\card"
        );
        assert_eq!((k.board.name, k.board.sd.cs), ("M2", 5));
        let k = parse(&["a.uf2", "BOARD=PIZERO"]).unwrap();
        assert_eq!((k.sd_bus, k.sd_cs), (SdBus::Spi(1), 43));
        let k = parse(&["a.uf2", "SCREEN=vga", "SOUND=0", "MOUSE=1"]).unwrap();
        assert_eq!((k.screen, k.sound), (Some(Screen::Vga), None));
        assert!(k.mouse && k.usb.is_none());
        let k = parse(&["a.uf2", "USB=stick", "STICK=files"]).unwrap();
        assert_eq!(
            (k.usb, k.stick.as_deref()),
            (Some(Usb::Stick), Some("files"))
        );
        assert_eq!((k.serial, k.usb_serial), (None, None));
        let k = parse(&["a.uf2", "SERIAL=38:5000", "USB=ch340", "USB_SERIAL=5002"]).unwrap();
        assert_eq!((k.serial, k.usb_serial), (Some((38, 5000)), Some(5002)));
    }

    #[test]
    fn psram_cs_zero_is_a_pin() {
        assert_eq!(parse(&["a.bin", "PSRAM=8"]).unwrap().psram_cs, None);
        assert_eq!(
            parse(&["a.bin", "PSRAM_CS=0", "PSRAM=8"]).unwrap().psram_cs,
            Some(0)
        );
        assert!(parse(&["a.bin", "PSRAM_CS=47"]).is_err());
        assert!(parse(&["a.bin", "PSRAM=8", "PSRAM_CS=48"]).is_err());
        assert!(parse(&["a.bin", "PSRAM=8", "PSRAM_CS=256"]).is_err());
    }

    #[test]
    fn pad_wiring_uses_clock_latch_data_order() {
        assert_eq!(parse(&["a.uf2", "PAD=0"]).unwrap().pad, None);
        let pad = |keys: &[&str]| {
            let pad = parse(&[&["a.uf2"], keys].concat()).unwrap().pad.unwrap();
            (pad.clock, pad.latch, pad.data)
        };
        assert_eq!(pad(&["PAD=1"]), (20, 21, 26));
        assert_eq!(pad(&["PAD=1", "BOARD=M1"]), (14, 15, 16));
        assert_eq!(pad(&["PAD=1,2,3", "BOARD=CORE2"]), (1, 2, 3));
        let pad = parse(&["test.uf2", "PAD=20,26,21"]).unwrap().pad.unwrap();
        assert_eq!((pad.clock, pad.latch, pad.data), (20, 26, 21));
        assert!(PadPins::parse("32,45,47", None).is_ok());
        for pins in ["20,21", "20,21,22,23", "20,20,21", "0,48,1", "clk,1,2"] {
            assert!(PadPins::parse(pins, None).is_err());
        }
    }

    #[test]
    fn sd_bus_and_chip_select_are_independent() {
        for key in ["SD_BUS=SPI", "SD_BUS=SPI0"] {
            assert_eq!(parse(&["a.bin", key]).unwrap().sd_bus, SdBus::Spi(0));
        }
        let board = parse(&["a.bin", "SD_BUS=SPI1", "SD_CS=43"]).unwrap();
        assert_eq!((board.sd_bus, board.sd_cs), (SdBus::Spi(1), 43));
        assert_eq!(parse(&["a.bin", "SD_BUS=PIO"]).unwrap().sd_bus, SdBus::Pio);
        assert!(parse(&["a.bin", "SD_BUS=SPI2"]).is_err());
        assert_eq!(parse(&["a.bin", "SD_CS=0"]).unwrap().sd_cs, 0);
        assert!(parse(&["a.bin", "SD_CS=48"]).is_err());
    }

    #[test]
    fn timing_gives_the_clocks_of_a_step() {
        for (key, clocks) in [("TIMING=0", 0), ("TIMING=1", 1), ("TIMING=64", 64)] {
            assert_eq!(parse(&["a.bin", key]).unwrap().timing, clocks);
        }
        assert!(parse(&["a.bin", "TIMING=1025"]).is_err());
    }

    #[test]
    fn what_no_chip_has_is_refused() {
        assert!(parse(&["a.uf2", "FLASH=5"]).is_err());
        assert!(parse(&["a.uf2", "PSRAM=x"]).is_err());
        assert!(parse(&["a.uf2", "FLSH=4"]).is_err());
        assert!(parse(&["a.uf2", "SD_CS=48"]).is_err());
        assert!(parse(&["FLASH=4"]).is_err());
        assert!(parse(&["a.uf2", "BOARD=M3"]).is_err());
        assert!(parse(&["a.uf2", "BOARD=CORE2", "PAD=1"]).is_err());
        assert!(parse(&["a.uf2", "BOARD=PC", "SOUND=I2S"]).is_err());
        assert!(parse(&["a.uf2", "FLASH_FILE=f"]).is_err());
        assert!(parse(&["a.uf2", "SCREEN=CGA"]).is_err());
        assert!(parse(&["a.uf2", "KEYBOARD=yes"]).is_err());
        assert!(parse(&["a.uf2", "PICTURE=p.png"]).is_err());
        assert!(parse(&["a.uf2", "SOUND=0", "RECORD=s.wav"]).is_err());
        assert!(parse(&["a.uf2", "UNTIL="]).is_err());
        assert!(parse(&["a.uf2", "USB=HUB"]).is_err());
        assert!(parse(&["a.uf2", "USB=STICK"]).is_err());
        assert!(parse(&["a.uf2", "USB=ACM"]).is_err());
        assert!(parse(&["a.uf2", "SERIAL=5000"]).is_err());
        assert!(parse(&["a.uf2", "SERIAL=39:5000"]).is_err());
    }
}
