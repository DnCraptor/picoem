//! The command line: an image and KEY=VALUE. Everything outside the chip is
//! off if its key is not given, or 0.

pub const USAGE: &str = "usage: rp2350-run IMAGE [KEY=VALUE]...
  IMAGE        .uf2, .elf or .bin (for the start of the flash)
outside the chip, off if not given or 0:
  FLASH=4      a flash chip of 4 MB on chip select 0 (1, 2, 4, 8, 16)
  FLASH_FILE=FILE
               what the flash holds, from the last run: read at the start if
               the file is there, the image over it, and written at the end
  PSRAM=8      a PSRAM chip of 8 MB on chip select 1 (2, 4, 8, 16)
  SD=PATH      an SD card on SPI0: an image, which is written to as well, or
               a folder, whose files are copied to a FAT32 card in memory
  SD_CS=5      the GPIO of its chip select, 5 if not given
the run:
  MS=1000      so much of the chip's time, 1000 if not given
  UNTIL=TEXT   until the console says that; exit code 1 if it does not in MS
  INPUT=TEXT   typed on the console, \\r and \\n as in C
  DUMP=FILE    at the end, the SRAM as from 0x20000000
  BOOTROM=FILE another boot ROM than the one inside, of roms/rp2350";

#[derive(Debug)]
pub struct Keys {
    pub image: String,
    pub bootrom: Option<String>,
    /// MB
    pub flash: usize,
    pub flash_file: Option<String>,
    pub psram: usize,
    pub sd: Option<String>,
    pub sd_cs: u8,
    pub ms: u64,
    pub until: Option<Vec<u8>>,
    pub input: Vec<u8>,
    pub dump: Option<String>,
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

fn text(value: &str) -> Vec<u8> {
    value.replace("\\r", "\r").replace("\\n", "\n").into_bytes()
}

impl Keys {
    pub fn parse(args: &[String]) -> Result<Self, String> {
        let mut keys = Keys {
            image: String::new(),
            bootrom: None,
            flash: 0,
            flash_file: None,
            psram: 0,
            sd: None,
            sd_cs: 5,
            ms: 1000,
            until: None,
            input: Vec::new(),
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
            match key {
                "FLASH" => keys.flash = megabytes(key, value, &[1, 2, 4, 8, 16])?,
                "FLASH_FILE" => {
                    keys.flash_file = (!matches!(value, "" | "0")).then(|| value.into())
                }
                "PSRAM" => keys.psram = megabytes(key, value, &[2, 4, 8, 16])?,
                "SD" => keys.sd = (!matches!(value, "" | "0")).then(|| value.into()),
                "SD_CS" => {
                    keys.sd_cs = match number(key, value)? {
                        n @ 0..32 => n as u8,
                        _ => return Err(format!("{key}={value}: a GPIO from 0 to 31")),
                    }
                }
                "MS" => keys.ms = number(key, value)?,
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
        let k = parse(&["a.uf2", "FLASH=16", "PSRAM=0", "SD=0"]).unwrap();
        assert_eq!((k.flash, k.psram, k.sd), (16, 0, None));
        assert_eq!(
            parse(&["a.uf2", "SD=c:\\card"]).unwrap().sd.unwrap(),
            "c:\\card"
        );
    }

    #[test]
    fn what_no_chip_has_is_refused() {
        assert!(parse(&["a.uf2", "FLASH=5"]).is_err());
        assert!(parse(&["a.uf2", "PSRAM=x"]).is_err());
        assert!(parse(&["a.uf2", "FLSH=4"]).is_err());
        assert!(parse(&["a.uf2", "SD_CS=48"]).is_err());
        assert!(parse(&["FLASH=4"]).is_err());
        assert!(parse(&["a.uf2", "FLASH_FILE=f"]).is_err());
    }
}
