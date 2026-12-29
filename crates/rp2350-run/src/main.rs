//! Runs a firmware image on the emulated RP2350, from the boot ROM on, with
//! its UART on the console. What a board has around the chip is off unless
//! its key says otherwise. See README.md.

mod card;
mod image;
mod keys;

use std::io::Write;
use std::process::ExitCode;

use keys::Keys;
use rp2350_emu::{Config, Emulator, EmulatorBuilder};

const MB: usize = 1 << 20;

/// The chip's own boot ROM; its license is in NOTICE.
const BOOTROM: &[u8] = include_bytes!("../../../roms/rp2350/bootrom-combined.bin");

/// How often the console is looked at, in cycles.
const SLICE: u64 = 100_000;

fn main() -> ExitCode {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "error".into()),
        )
        .with_writer(std::io::stderr)
        .init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    match Keys::parse(&args).and_then(|k| run(&k)) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(e) => {
            eprintln!("rp2350-run: {e}");
            ExitCode::from(2)
        }
    }
}

fn read(path: &str) -> Result<Vec<u8>, String> {
    std::fs::read(path).map_err(|e| format!("{path}: {e}"))
}

/// The board: the chip and what the keys put around it.
fn board(keys: &Keys) -> Result<Emulator, String> {
    let mut emu = EmulatorBuilder::new(Config::default())
        .build()
        .map_err(|e| format!("{e:?}"))?;
    match &keys.bootrom {
        Some(path) => emu.load_bootrom(&read(path)?),
        None => emu.load_bootrom(BOOTROM),
    }
    if keys.flash != 0 {
        emu.attach_flash(keys.flash * MB);
        if let Some(path) = keys
            .flash_file
            .as_deref()
            .filter(|p| std::path::Path::new(p).exists())
        {
            let held = read(path)?;
            if held.len() != keys.flash * MB {
                return Err(format!(
                    "{path}: {} bytes, and FLASH={}",
                    held.len(),
                    keys.flash
                ));
            }
            emu.program_flash(0, &held);
        }
    }
    if keys.psram != 0 {
        emu.attach_psram(keys.psram * MB);
    }
    let parts = image::parts(&keys.image, &read(&keys.image)?)?;
    if parts.iter().any(|(addr, _)| addr >> 28 == 2) {
        return Err(format!(
            "{}: a program for the SRAM needs a debugger to start it",
            keys.image
        ));
    }
    let end = parts
        .iter()
        .map(|(addr, data)| (addr - image::FLASH) as usize + data.len())
        .max()
        .unwrap_or(0);
    if end > keys.flash * MB {
        return Err(format!(
            "{} needs {} KB of flash, and FLASH={}",
            keys.image,
            end.div_ceil(1024),
            keys.flash
        ));
    }
    for (addr, data) in &parts {
        emu.program_flash(addr - image::FLASH, data);
    }
    if let Some(path) = &keys.sd {
        emu.attach_sd(0, keys.sd_cs, card::open(path)?);
    }
    emu.uart_listen(0);
    emu.reset();
    Ok(emu)
}

fn run(keys: &Keys) -> Result<bool, String> {
    let mut emu = board(keys)?;
    let mut out = std::io::stdout();
    let mut said: Vec<u8> = Vec::new();
    let mut input = keys.input.iter().copied().peekable();
    let started = std::time::Instant::now();
    let mut us = 0.0;
    let mut found = keys.until.is_none();
    while us < keys.ms as f64 * 1000.0 {
        let hz = emu.sys_clk_hz() as f64;
        emu.run(SLICE).map_err(|e| format!("{e:?}"))?;
        us += SLICE as f64 / hz * 1e6;
        let heard = emu.uart_take_heard(0);
        out.write_all(&heard)
            .and_then(|_| out.flush())
            .map_err(|e| e.to_string())?;
        said.extend(heard);
        if let Some(text) = &keys.until
            && said.windows(text.len()).any(|w| w == text)
        {
            found = true;
            break;
        }
        while let Some(&b) = input.peek() {
            if !emu.uart_receive(0, b) {
                break;
            }
            input.next();
        }
        if emu.core(0).is_halted() && emu.core(1).is_halted() {
            eprintln!("\nrp2350-run: both cores are halted");
            break;
        }
    }
    eprintln!(
        "\nrp2350-run: {:.0} ms of the chip's time in {:.1} s; core 0 at {:08x}{}, core 1 at {:08x}{}",
        us / 1000.0,
        started.elapsed().as_secs_f64(),
        emu.core(0).regs.pc(),
        if emu.core(0).is_halted() {
            " (halted)"
        } else {
            ""
        },
        emu.core(1).regs.pc(),
        if emu.core(1).is_halted() {
            " (halted)"
        } else {
            ""
        },
    );
    if let Some(path) = &keys.flash_file {
        std::fs::write(path, emu.flash()).map_err(|e| format!("{path}: {e}"))?;
    }
    if let Some(path) = &keys.dump {
        let sram: Vec<u8> = (0x2000_0000..0x2008_2000)
            .step_by(4)
            .flat_map(|a| emu.peek(a).to_le_bytes())
            .collect();
        std::fs::write(path, sram).map_err(|e| format!("{path}: {e}"))?;
    }
    Ok(found)
}
