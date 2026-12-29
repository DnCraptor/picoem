//! Firmware images: .uf2, .elf, .bin.

pub const FLASH: u32 = 0x1000_0000;

const UF2_MAGIC: [u32; 2] = [0x0A32_4655, 0x9E5D_5157];
/// The block picotool puts first for RP2350-E10; not a part of the program.
const UF2_ABSOLUTE: u32 = 0xE48B_FF57;
const UF2_NOT_MAIN_FLASH: u32 = 1;

fn u32_at(d: &[u8], at: usize) -> Result<u32, String> {
    let b = d.get(at..at + 4).ok_or("the file is cut short")?;
    Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}
fn u16_at(d: &[u8], at: usize) -> Result<usize, String> {
    let b = d.get(at..at + 2).ok_or("the file is cut short")?;
    Ok(u16::from_le_bytes([b[0], b[1]]) as usize)
}
fn slice(d: &[u8], at: u32, n: u32) -> Result<Vec<u8>, String> {
    let at = at as usize;
    Ok(d.get(at..at + n as usize)
        .ok_or("the file is cut short")?
        .to_vec())
}

/// The addresses in the flash or the SRAM, and what goes there.
pub fn parts(name: &str, d: &[u8]) -> Result<Vec<(u32, Vec<u8>)>, String> {
    let r = if d.starts_with(b"UF2\n") {
        uf2(d)
    } else if d.starts_with(b"\x7fELF") {
        elf(d)
    } else {
        Ok(vec![(FLASH, d.to_vec())])
    };
    let r = r.map_err(|e| format!("{name}: {e}"))?;
    match r
        .iter()
        .find(|(a, _)| a >> 24 != FLASH >> 24 && a >> 28 != 2)
    {
        Some((a, _)) => Err(format!("{name}: data for {a:08x}, neither flash nor SRAM")),
        None => Ok(r),
    }
}

fn uf2(d: &[u8]) -> Result<Vec<(u32, Vec<u8>)>, String> {
    let mut r = Vec::new();
    for b in d.chunks(512) {
        if [u32_at(b, 0)?, u32_at(b, 4)?] != UF2_MAGIC {
            return Err("a block that is not UF2's".into());
        }
        if u32_at(b, 8)? & UF2_NOT_MAIN_FLASH == 0 && u32_at(b, 28)? != UF2_ABSOLUTE {
            r.push((u32_at(b, 12)?, slice(b, 32, u32_at(b, 16)?)?));
        }
    }
    Ok(r)
}

fn elf(d: &[u8]) -> Result<Vec<(u32, Vec<u8>)>, String> {
    let (table, size, count) = (u32_at(d, 28)? as usize, u16_at(d, 42)?, u16_at(d, 44)?);
    let mut r = Vec::new();
    for i in 0..count {
        let h = table + i * size;
        // PT_LOAD, with bytes in the file; at its load address
        if u32_at(d, h)? == 1 && u32_at(d, h + 16)? != 0 {
            r.push((
                u32_at(d, h + 12)?,
                slice(d, u32_at(d, h + 4)?, u32_at(d, h + 16)?)?,
            ));
        }
    }
    Ok(r)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block(addr: u32, family: u32, byte: u8) -> Vec<u8> {
        let mut b = vec![0u8; 512];
        for (i, w) in [UF2_MAGIC[0], UF2_MAGIC[1], 0x2000, addr, 256, 0, 1, family]
            .iter()
            .enumerate()
        {
            b[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        b[32..32 + 256].fill(byte);
        b
    }

    #[test]
    fn uf2_blocks_without_the_errata_block() {
        let mut f = block(0x10FF_FF00, UF2_ABSOLUTE, 0xEF);
        f.extend(block(FLASH, 0xE48B_FF59, 1));
        let p = parts("x", &f).unwrap();
        assert_eq!(p.len(), 1);
        assert_eq!((p[0].0, p[0].1.len(), p[0].1[0]), (FLASH, 256, 1));
    }

    #[test]
    fn a_bin_is_the_start_of_the_flash() {
        assert_eq!(
            parts("x", &[1, 2, 3]).unwrap(),
            vec![(FLASH, vec![1, 2, 3])]
        );
    }
}
