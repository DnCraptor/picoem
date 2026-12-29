//! A picture as a PNG file.

use std::io::Write;

use flate2::{Compression, Crc, write::ZlibEncoder};
use picoem_devices::Picture;

fn chunk(file: &mut Vec<u8>, name: &[u8; 4], data: &[u8]) {
    file.extend((data.len() as u32).to_be_bytes());
    file.extend(name);
    file.extend(data);
    let mut crc = Crc::new();
    crc.update(name);
    crc.update(data);
    file.extend(crc.sum().to_be_bytes());
}

pub fn encode(picture: &Picture) -> std::io::Result<Vec<u8>> {
    let mut packed = ZlibEncoder::new(Vec::new(), Compression::default());
    for line in picture.rgb.chunks(3 * picture.width) {
        // Filter 0: the bytes as they are
        packed.write_all(&[0])?;
        packed.write_all(line)?;
    }
    let mut header = Vec::new();
    header.extend((picture.width as u32).to_be_bytes());
    header.extend((picture.height as u32).to_be_bytes());
    // Eight bits a channel, RGB, the only compression and filters, not
    // interlaced
    header.extend([8, 2, 0, 0, 0]);
    let mut file = b"\x89PNG\r\n\x1a\n".to_vec();
    chunk(&mut file, b"IHDR", &header);
    chunk(&mut file, b"IDAT", &packed.finish()?);
    chunk(&mut file, b"IEND", &[]);
    Ok(file)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;

    #[test]
    fn two_by_two() {
        let rgb: Vec<u8> = (1..=12).collect();
        let file = encode(&Picture {
            width: 2,
            height: 2,
            rgb,
        })
        .unwrap();
        // The header chunk as other programs write it
        assert_eq!(
            file[..33],
            *b"\x89PNG\r\n\x1a\n\0\0\0\x0dIHDR\0\0\0\x02\0\0\0\x02\x08\x02\0\0\0\xfd\xd4\x9a\x73"
        );
        assert!(file.ends_with(b"\0\0\0\0IEND\xae\x42\x60\x82"));
        let mut raw = Vec::new();
        flate2::read::ZlibDecoder::new(&file[41..])
            .read_to_end(&mut raw)
            .unwrap();
        assert_eq!(raw, [0, 1, 2, 3, 4, 5, 6, 0, 7, 8, 9, 10, 11, 12]);
    }
}
