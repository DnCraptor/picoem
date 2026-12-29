//! RP2350 BOOTRAM (datasheet §4.3): 1 KB of memory that the boot ROM keeps
//! its state in, two write-once words and eight boot locks.
//!
//! The pico-sdk takes boot lock 7 around its own spin locks' set-up
//! (`bootrom_acquire_lock_blocking`) and before every flash call, once the
//! locks are switched on (`bootrom_try_acquire_lock` reads the lock's
//! register: nonzero means taken). Without them a program built with the
//! SDK waits here for ever.

pub const BOOTRAM_BASE: u32 = 0x400E_0000;

const MEMORY_WORDS: usize = 256;
const WRITE_ONCE0: u32 = 0x800;
const WRITE_ONCE1: u32 = 0x804;
const BOOTLOCK_STAT: u32 = 0x808;
const BOOTLOCK0: u32 = 0x80C;
const BOOTLOCK7: u32 = 0x828;

pub struct BootRam {
    memory: [u32; MEMORY_WORDS],
    write_once: [u32; 2],
    /// 1: the lock is free. All are after a reset.
    locks: u32,
}

impl Default for BootRam {
    fn default() -> Self {
        Self {
            memory: [0; MEMORY_WORDS],
            write_once: [0; 2],
            locks: 0xFF,
        }
    }
}

impl BootRam {
    /// Reading a lock takes it: nonzero, its bit, if it was free.
    pub fn read32(&mut self, offset: u32) -> u32 {
        match offset {
            WRITE_ONCE0 | WRITE_ONCE1 => self.write_once[(offset - WRITE_ONCE0) as usize / 4],
            BOOTLOCK_STAT => self.locks,
            BOOTLOCK0..=BOOTLOCK7 => {
                let bit = 1 << ((offset - BOOTLOCK0) / 4);
                let was_free = self.locks & bit;
                self.locks &= !bit;
                was_free
            }
            _ => self.memory.get(offset as usize / 4).copied().unwrap_or(0),
        }
    }

    /// The memory is written by bytes and halfwords too: the boot ROM keeps
    /// its flash's size (`FLASH_DEVINFO`) and other small fields there.
    pub fn write_narrow(&mut self, offset: u32, value: u32, width: u32, alias: u32) {
        let shift = (offset & 3) * 8;
        let mask = (if width == 1 { 0xFF } else { 0xFFFF }) << shift;
        let word = offset as usize / 4;
        let lanes = (value << shift) & mask;
        if alias == 0 && word < MEMORY_WORDS {
            self.memory[word] = (self.memory[word] & !mask) | lanes;
        } else {
            self.write32(offset & !3, lanes, alias);
        }
    }

    /// Writing a lock, whatever the value, frees it.
    pub fn write32(&mut self, offset: u32, value: u32, alias: u32) {
        match offset {
            WRITE_ONCE0 | WRITE_ONCE1 => {
                self.write_once[(offset - WRITE_ONCE0) as usize / 4] |= value
            }
            BOOTLOCK_STAT => super::apply_alias_rmw(&mut self.locks, value & 0xFF, alias),
            BOOTLOCK0..=BOOTLOCK7 => self.locks |= 1 << ((offset - BOOTLOCK0) / 4),
            _ => {
                if let Some(word) = self.memory.get_mut(offset as usize / 4) {
                    super::apply_alias_rmw(word, value, alias);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_lock_is_taken_by_a_read_and_freed_by_a_write() {
        let mut b = BootRam::default();
        assert_eq!(b.read32(BOOTLOCK7), 0x80);
        assert_eq!(b.read32(BOOTLOCK7), 0);
        assert_eq!(b.read32(BOOTLOCK_STAT), 0x7F);
        b.write32(BOOTLOCK7, 0, 0);
        assert_eq!(b.read32(BOOTLOCK7), 0x80);
    }

    #[test]
    fn bytes_and_halfwords_leave_their_neighbours() {
        let mut b = BootRam::default();
        b.write32(0x33C, 0x1122_3344, 0);
        b.write_narrow(0x33D, 0xC0, 1, 0);
        b.write_narrow(0x33E, 0xABCD, 2, 0);
        assert_eq!(b.read32(0x33C), 0xABCD_C044);
        b.write_narrow(0x33F, 0x0F, 1, 2);
        assert_eq!(b.read32(0x33C), 0xAFCD_C044);
    }

    #[test]
    fn write_once_bits_stay() {
        let mut b = BootRam::default();
        b.write32(WRITE_ONCE1, 5, 0);
        b.write32(WRITE_ONCE1, 2, 0);
        assert_eq!(b.read32(WRITE_ONCE1), 7);
    }
}
