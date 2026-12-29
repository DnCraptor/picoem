//! What an SD card holds: an image file, or a FAT32 volume made of a folder.

use std::fs::File;
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::Path;

use rp2350_emu::SdBlockStore;
use rp2350_emu::peripherals::sdcard::{BLOCK as SECTOR, CSD_BLOCKS_PER_UNIT};

const PER_CLUSTER: usize = 8;
const CLUSTER: usize = SECTOR * PER_CLUSTER;
/// A volume with less is a FAT16 one to its reader.
const LEAST_CLUSTERS: usize = 65525 + 16;
/// Room for what the firmware writes.
const FREE_CLUSTERS: usize = (64 << 20) / CLUSTER;
/// The first sector of the partition, where new cards have it.
const PARTITION: usize = 8192;
const RESERVED: usize = 32;
const END: u32 = 0x0FFF_FFFF;
/// 1980-01-01
const DATE: u16 = 0x0021;

struct Image(File, u32);

impl SdBlockStore for Image {
    fn blocks(&self) -> u32 {
        self.1
    }

    fn read(&mut self, block: u32, data: &mut [u8; SECTOR]) -> bool {
        self.0
            .seek(SeekFrom::Start(block as u64 * SECTOR as u64))
            .is_ok()
            && self.0.read_exact(data).is_ok()
    }

    fn write(&mut self, block: u32, data: &[u8; SECTOR]) -> bool {
        self.0
            .seek(SeekFrom::Start(block as u64 * SECTOR as u64))
            .is_ok()
            && self.0.write_all(data).is_ok()
    }
}

pub fn open(path: &str) -> Result<Box<dyn SdBlockStore>, String> {
    let say = |e: std::io::Error| format!("{path}: {e}");
    let meta = std::fs::metadata(path).map_err(say)?;
    if meta.is_dir() {
        return Ok(Box::new(volume(&scan(Path::new(path))?)));
    }
    let file = File::options()
        .read(true)
        .write(true)
        .open(path)
        .map_err(say)?;
    Ok(Box::new(Image(
        file,
        (meta.len() / SECTOR as u64).min(u32::MAX as u64) as u32,
    )))
}

pub struct Entry {
    name: String,
    content: Content,
}

enum Content {
    File(Vec<u8>),
    Folder(Vec<Entry>),
}

fn scan(folder: &Path) -> Result<Vec<Entry>, String> {
    let say = |e: std::io::Error| format!("{}: {e}", folder.display());
    let mut entries = Vec::new();
    for item in std::fs::read_dir(folder).map_err(say)? {
        let path = item.map_err(say)?.path();
        let name = path
            .file_name()
            .unwrap_or_default()
            .to_string_lossy()
            .into_owned();
        let content = if path.is_dir() {
            Content::Folder(scan(&path)?)
        } else {
            Content::File(std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?)
        };
        entries.push(Entry { name, content });
    }
    // The same card on every run
    entries.sort_by(|a, b| a.name.cmp(&b.name));
    Ok(entries)
}

/// The 8.3 name: as it is if it fits and has no small letters, else the
/// `n`th of its kind, which needs a long name beside it.
fn short_name(name: &str, taken: &[[u8; 11]]) -> ([u8; 11], bool) {
    let fits =
        |c: char| c.is_ascii_uppercase() || c.is_ascii_digit() || "!#$%&'()-@^_`{}~".contains(c);
    let (stem, ext) = match name.rfind('.') {
        Some(dot) if dot > 0 => (&name[..dot], &name[dot + 1..]),
        _ => (name, ""),
    };
    let field = |part: &str, len: usize, tail: &str| {
        let upper = part.chars().filter(|c| !" .".contains(*c)).map(|c| {
            let c = c.to_ascii_uppercase();
            if fits(c) { c as u8 } else { b'_' }
        });
        let mut field: Vec<u8> = upper.take(len - tail.len()).collect();
        field.extend(tail.bytes());
        field.resize(len, b' ');
        field
    };
    let make = |tail: &str| -> [u8; 11] {
        [field(stem, 8, tail), field(ext, 3, "")]
            .concat()
            .try_into()
            .expect("8 and 3")
    };
    let plain = stem.len() <= 8 && ext.len() <= 3 && stem.chars().chain(ext.chars()).all(fits);
    if plain && !taken.contains(&make("")) {
        return (make(""), false);
    }
    let alias = (1..)
        .map(|n| make(&format!("~{n}")))
        .find(|a| !taken.contains(a));
    (alias.expect("some number is free"), true)
}

/// The entries of the long name, the last part first, as they are stored.
fn long_name(name: &str, short: &[u8; 11]) -> Vec<u8> {
    let sum = short
        .iter()
        .fold(0u8, |s, &b| s.rotate_right(1).wrapping_add(b));
    let mut units: Vec<u16> = name.encode_utf16().collect();
    if units.len() % 13 != 0 {
        units.push(0);
        units.resize(units.len().next_multiple_of(13), 0xFFFF);
    }
    let parts = units.len() / 13;
    let mut out = Vec::new();
    for (i, part) in units.chunks(13).enumerate().rev() {
        let mut entry = [0u8; 32];
        entry[0] = (i + 1) as u8 | if i + 1 == parts { 0x40 } else { 0 };
        entry[11] = 0x0F;
        entry[13] = sum;
        let places = (1..11)
            .step_by(2)
            .chain((14..26).step_by(2))
            .chain((28..32).step_by(2));
        for (at, unit) in places.zip(part) {
            entry[at..at + 2].copy_from_slice(&unit.to_le_bytes());
        }
        out.extend(entry);
    }
    out
}

fn short_entry(name: &[u8; 11], folder: bool, cluster: u32, size: usize) -> [u8; 32] {
    let mut entry = [0; 32];
    entry[..11].copy_from_slice(name);
    entry[11] = if folder { 0x10 } else { 0x20 };
    entry[16..18].copy_from_slice(&DATE.to_le_bytes());
    entry[18..20].copy_from_slice(&DATE.to_le_bytes());
    entry[20..22].copy_from_slice(&((cluster >> 16) as u16).to_le_bytes());
    entry[24..26].copy_from_slice(&DATE.to_le_bytes());
    entry[26..28].copy_from_slice(&(cluster as u16).to_le_bytes());
    entry[28..].copy_from_slice(&(size as u32).to_le_bytes());
    entry
}

struct Writer {
    fat: Vec<u32>,
    /// The clusters from the second on.
    data: Vec<u8>,
}

impl Writer {
    /// Puts `data` in clusters that follow each other; the first, 0 for none.
    fn put(&mut self, data: &[u8]) -> u32 {
        let first = self.fat.len() as u32;
        let count = data.len().div_ceil(CLUSTER) as u32;
        if count == 0 {
            return 0;
        }
        self.fat.extend((1..count).map(|i| first + i));
        self.fat.push(END);
        self.data.extend(data);
        self.data
            .resize(self.data.len().next_multiple_of(CLUSTER), 0);
        first
    }

    /// `parent`: its cluster, 0 for the root; `None`: this is the root.
    fn folder(&mut self, entries: &[Entry], parent: Option<u32>) -> u32 {
        let mut table = Vec::new();
        let mut taken = Vec::new();
        if let Some(parent) = parent {
            table.extend(short_entry(b".          ", true, 0, 0));
            table.extend(short_entry(b"..         ", true, parent, 0));
        }
        let mut places = Vec::new();
        for entry in entries {
            let (short, long) = short_name(&entry.name, &taken);
            taken.push(short);
            if long {
                table.extend(long_name(&entry.name, &short));
            }
            places.push(table.len());
            table.extend(match &entry.content {
                Content::File(data) => short_entry(&short, false, 0, data.len()),
                Content::Folder(_) => short_entry(&short, true, 0, 0),
            });
        }
        // An end mark, also where it just fits
        table.extend([0; 32]);
        // The folder comes before what is in it: that names its cluster
        let own = self.put(&table);
        let base = (own as usize - 2) * CLUSTER;
        let link = |w: &mut Self, at: usize, cluster: u32| {
            let entry = &mut w.data[base + at..][..32];
            entry[20..22].copy_from_slice(&((cluster >> 16) as u16).to_le_bytes());
            entry[26..28].copy_from_slice(&(cluster as u16).to_le_bytes());
        };
        if parent.is_some() {
            link(self, 0, own);
        }
        for (entry, at) in entries.iter().zip(places) {
            let cluster = match &entry.content {
                Content::File(data) => self.put(data),
                Content::Folder(inner) => {
                    self.folder(inner, Some(if parent.is_some() { own } else { 0 }))
                }
            };
            link(self, at, cluster);
        }
        own
    }
}

/// A card with one FAT32 partition.
pub fn volume(root: &[Entry]) -> Vec<u8> {
    let mut w = Writer {
        fat: vec![0x0FFF_FFF8, END],
        data: Vec::new(),
    };
    let root_cluster = w.folder(root, None);
    let used = w.fat.len() - 2;
    let clusters = (used + FREE_CLUSTERS).max(LEAST_CLUSTERS);
    let fat_sectors = ((clusters + 2) * 4).div_ceil(SECTOR);
    let sectors = RESERVED + 2 * fat_sectors + clusters * PER_CLUSTER;

    let capacity = (PARTITION + sectors).next_multiple_of(CSD_BLOCKS_PER_UNIT as usize);
    let mut card = vec![0u8; capacity * SECTOR];
    let mut put = |at: usize, bytes: &[u8]| card[at..at + bytes.len()].copy_from_slice(bytes);
    // The partition table: one entry, FAT32 with LBA
    put(450, &[0x0C]);
    put(454, &(PARTITION as u32).to_le_bytes());
    put(458, &(sectors as u32).to_le_bytes());
    put(510, &[0x55, 0xAA]);

    let start = PARTITION * SECTOR;
    for boot in [start, start + 6 * SECTOR] {
        put(boot, b"\xEB\x58\x90MSWIN4.1");
        put(boot + 11, &(SECTOR as u16).to_le_bytes());
        put(boot + 13, &[PER_CLUSTER as u8]);
        put(boot + 14, &(RESERVED as u16).to_le_bytes());
        put(boot + 16, &[2, 0, 0, 0, 0, 0xF8]);
        put(boot + 24, &[63, 0, 255, 0]);
        put(boot + 28, &(PARTITION as u32).to_le_bytes());
        put(boot + 32, &(sectors as u32).to_le_bytes());
        put(boot + 36, &(fat_sectors as u32).to_le_bytes());
        put(boot + 44, &root_cluster.to_le_bytes());
        put(boot + 48, &[1, 0, 6, 0]);
        put(boot + 64, &[0x80, 0, 0x29, 1, 2, 3, 4]);
        put(boot + 71, b"NO NAME    FAT32   ");
        put(boot + 510, &[0x55, 0xAA]);
        // FSInfo: how many clusters are free and where to look
        let info = boot + SECTOR;
        put(info, b"RRaA");
        put(info + 484, b"rrAa");
        put(info + 488, &((clusters - used) as u32).to_le_bytes());
        put(info + 492, &(w.fat.len() as u32).to_le_bytes());
        put(info + 510, &[0x55, 0xAA]);
    }
    let fat: Vec<u8> = w.fat.iter().flat_map(|c| c.to_le_bytes()).collect();
    let fats = start + RESERVED * SECTOR;
    put(fats, &fat);
    put(fats + fat_sectors * SECTOR, &fat);
    put(fats + 2 * fat_sectors * SECTOR, &w.data);
    card
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn short_names() {
        let short = |n: &str| short_name(n, &[]);
        assert_eq!(short("README.TXT"), (*b"README  TXT", false));
        assert_eq!(short("readme.txt"), (*b"README~1TXT", true));
        assert_eq!(short("PocketSCUMM.exe"), (*b"POCKET~1EXE", true));
        assert_eq!(short(".git"), (*b"GIT~1      ", true));
        let taken = [*b"POCKET~1EXE"];
        assert_eq!(short_name("PocketPC.exe", &taken).0, *b"POCKET~2EXE");
    }

    #[test]
    fn long_names_are_stored_from_their_end() {
        // 15 letters: two parts
        let e = long_name("PocketSCUMM.exe", b"POCKET~1EXE");
        assert_eq!(e.len(), 64);
        assert_eq!((e[0], e[32]), (0x42, 0x01));
        assert_eq!((e[1], e[3], e[5], e[7]), (b'x', b'e', 0, 0xFF));
        assert_eq!((e[33], e[35], e[32 + 28]), (b'P', b'o', b'.'));
        // 13 letters need no end mark
        assert_eq!(long_name("abcdefghi.txt", b"ABCDEF~1TXT").len(), 32);
    }

    #[test]
    fn a_file_in_a_folder_can_be_found() {
        let file = |name: &str, data: Vec<u8>| Entry {
            name: name.into(),
            content: Content::File(data),
        };
        let inner = vec![
            file("A.BIN", (0..9000).map(|i| i as u8).collect()),
            file("EMPTY", vec![]),
        ];
        let card = volume(&[Entry {
            name: "PXA".into(),
            content: Content::Folder(inner),
        }]);
        let u32_at = |at: usize| u32::from_le_bytes(card[at..at + 4].try_into().unwrap()) as usize;
        let start = u32_at(454) * SECTOR;
        let partition_end = start + u32_at(458) * SECTOR;
        assert_eq!(card.len() % (1024 * SECTOR), 0);
        assert!(partition_end <= card.len());
        assert_eq!(u32_at(start + 32), u32_at(458));
        let fat = start + RESERVED * SECTOR;
        let data = fat + 2 * u32_at(start + 36) * SECTOR;
        let cluster = |c: usize| data + (c - 2) * CLUSTER;
        let first = |e: usize| card[e + 26] as usize;

        let root = cluster(u32_at(start + 44));
        assert_eq!(&card[root..root + 12], b"PXA        \x10");
        let folder = cluster(first(root));
        assert_eq!(&card[folder..folder + 2], b". ");
        assert_eq!(first(folder), first(root));
        assert_eq!(first(folder + 32), 0, "the root is 0 in ..");
        let a = folder + 64;
        assert_eq!(&card[a..a + 12], b"A       BIN\x20");
        assert_eq!(u32_at(a + 28), 9000);
        let c = first(a);
        assert_eq!(
            (u32_at(fat + c * 4), u32_at(fat + c * 4 + 8)),
            (c + 1, END as usize)
        );
        assert_eq!(card[cluster(c) + 8999], 8999u32 as u8);
        assert_eq!(first(a + 32), 0, "an empty file has no cluster");
    }
}
