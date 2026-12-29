//! RP2350 SHA-256 hardware accelerator — HLD V5 §7.D.6.
//!
//! The block is a 16-word block compressor: firmware handles message
//! padding + length. It initiates a new hash by writing `CSR.START`,
//! streams the message into `WDATA`, 16 words (one 512-bit block) after
//! another, then reads the 256-bit digest from `SUM0..7`.
//!
//! Backed by `sha2::compress256` (the non-padding compression-only
//! entry point in the `sha2` crate), which matches the hardware's
//! role exactly — one `compress256` call per 64-byte block, driving
//! the internal `H[0..8]` state.
//!
//! # Register map (HLD V5 §7.D.6)
//!
//! | Offset | Name                 | Access | Notes                                    |
//! |--------|----------------------|--------|------------------------------------------|
//! | `0x00` | `CSR`                | RW/RO  | `START` (W, self-clearing), `WDATA_RDY` (RO), `SUM_VLD` (RO), `ERR_WDATA_NOT_RDY` (W1C), `DMA_SIZE`, `BSWAP` |
//! | `0x04` | `WDATA`              | W      | Block-input word; one compression on every 16th |
//! | `0x08` | `SUM0`               | RO     | Digest H[0]                              |
//! | `0x0C` | `SUM1`               | RO     | Digest H[1]                              |
//! | `0x10` | `SUM2`               | RO     | Digest H[2]                              |
//! | `0x14` | `SUM3`               | RO     | Digest H[3]                              |
//! | `0x18` | `SUM4`               | RO     | Digest H[4]                              |
//! | `0x1C` | `SUM5`               | RO     | Digest H[5]                              |
//! | `0x20` | `SUM6`               | RO     | Digest H[6]                              |
//! | `0x24` | `SUM7`               | RO     | Digest H[7]                              |
//!
//! # Word order
//!
//! `CSR.BSWAP`, set at reset, swaps the bytes of each word, so that a
//! byte buffer copied word by word on a little-endian CPU is hashed in its
//! own order. With `BSWAP` clear a `WDATA` write is a message word as
//! FIPS-180-4 has it. Bytes and halfwords written to `WDATA` are gathered
//! into words, the first the lowest.
//!
//! # Simplification
//!
//! Silicon takes 57 cycles for a block. Here the digest is ready at once:
//! `WDATA_RDY` never reads 0 and `ERR_WDATA_NOT_RDY` is never set.
//!
//! # Base address
//!
//! `SHA256_BASE = 0x400F_8000` — RP2350 datasheet §9. Step-1 warn-once
//! testing confirmed this address is reached by unmodelled firmware.

use sha2::compress256;

use super::apply_alias_rmw;

/// SHA-256 base. Datasheet §9.
pub const SHA256_BASE: u32 = 0x400F_8000;

const CSR_OFFSET: u32 = 0x00;
const WDATA_OFFSET: u32 = 0x04;
const SUM0_OFFSET: u32 = 0x08;
const SUM7_OFFSET: u32 = 0x24;

/// `CSR.START` — W, self-clearing. Resets the accumulator and H-state.
const CSR_START_BIT: u32 = 1 << 0;
/// `CSR.WDATA_RDY` — RO.
const CSR_WDATA_READY_BIT: u32 = 1 << 1;
/// `CSR.SUM_VLD` — RO. 0 while a block is only partly written.
const CSR_SUM_VALID_BIT: u32 = 1 << 2;
/// `CSR.DMA_SIZE` and `CSR.BSWAP`.
const CSR_STORED_BITS: u32 = 3 << 8 | CSR_BSWAP_BIT;
const CSR_BSWAP_BIT: u32 = 1 << 12;
const CSR_STORED_RESET: u32 = 0x1200;

/// SHA-256 initial hash values (FIPS-180-4 §5.3.3).
const SHA256_IV: [u32; 8] = [
    0x6a09_e667,
    0xbb67_ae85,
    0x3c6e_f372,
    0xa54f_f53a,
    0x510e_527f,
    0x9b05_688c,
    0x1f83_d9ab,
    0x5be0_cd19,
];

/// SHA-256 register block.
pub struct Sha256Regs {
    /// Working hash state H[0..8]. Initialised from [`SHA256_IV`] on
    /// START; updated by [`compress256`] on each full block.
    state: [u32; 8],
    /// Words of the current block so far (0..=15).
    word_count: u8,
    /// Pending 16-word block buffer.
    block: [u32; 16],
    /// `CSR.DMA_SIZE` and `CSR.BSWAP`.
    csr: u32,
    /// A word that narrow writes are filling, and its bytes so far.
    partial: (u32, u8),
}

impl Sha256Regs {
    pub fn new() -> Self {
        Self {
            state: SHA256_IV,
            word_count: 0,
            block: [0u32; 16],
            csr: CSR_STORED_RESET,
            partial: (0, 0),
        }
    }

    /// Reset all SHA state — used by [`crate::Emulator::reset`].
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// `CSR.START`: a new hash.
    fn start(&mut self) {
        self.state = SHA256_IV;
        self.word_count = 0;
        self.partial = (0, 0);
    }

    /// Read a SHA-256 register word.
    pub fn read32(&self, offset: u32) -> u32 {
        match offset {
            CSR_OFFSET => {
                let valid = self.word_count == 0 && self.partial.1 == 0;
                self.csr | CSR_WDATA_READY_BIT | if valid { CSR_SUM_VALID_BIT } else { 0 }
            }
            WDATA_OFFSET => 0, // W-only
            _ if (SUM0_OFFSET..=SUM7_OFFSET).contains(&offset) && (offset & 3) == 0 => {
                let idx = ((offset - SUM0_OFFSET) >> 2) as usize;
                self.state[idx]
            }
            _ => 0,
        }
    }

    /// Write a SHA-256 register word.
    pub fn write32(&mut self, offset: u32, value: u32, alias: u32) {
        match offset {
            CSR_OFFSET => {
                // START reads as 0, so under every alias but CLR a 1 is a 1.
                apply_alias_rmw(&mut self.csr, value, alias);
                if self.csr & CSR_START_BIT != 0 {
                    self.start();
                }
                self.csr &= CSR_STORED_BITS;
            }
            WDATA_OFFSET => {
                // Alias ignored on WDATA (hardware feeds the word into
                // a block pipeline; XOR/SET/CLR semantics would corrupt
                // the message). Plain write only.
                let _ = alias;
                self.push_word(value);
            }
            _ if (SUM0_OFFSET..=SUM7_OFFSET).contains(&offset) => {
                // RO — ignore.
            }
            _ => {
                // Out-of-range — drop.
            }
        }
    }
}

impl Sha256Regs {
    /// A byte (`size` 1) or a halfword (`size` 2) written to `WDATA`.
    pub fn write_narrow_data(&mut self, value: u32, size: u8) {
        let (word, bytes) = self.partial;
        let word = word | value << (8 * bytes);
        if bytes + size < 4 {
            self.partial = (word, bytes + size);
        } else {
            self.partial = (0, 0);
            self.push_word(word);
        }
    }

    fn push_word(&mut self, value: u32) {
        let swap = self.csr & CSR_BSWAP_BIT != 0;
        self.block[self.word_count as usize] = if swap { value.swap_bytes() } else { value };
        self.word_count += 1;
        if self.word_count == 16 {
            let mut bytes = [0u8; 64];
            for (i, w) in self.block.iter().enumerate() {
                bytes[i * 4..i * 4 + 4].copy_from_slice(&w.to_be_bytes());
            }
            compress256(&mut self.state, &[bytes.into()]);
            self.word_count = 0;
        }
    }
}

impl Default for Sha256Regs {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Start a new hash by writing CSR.START (alias = 0, plain write —
    /// START self-clears so no need to write 0 after).
    fn start(sha: &mut Sha256Regs) {
        sha.write32(CSR_OFFSET, CSR_START_BIT, 0);
    }

    /// Feed a 64-byte message block as 16 big-endian u32 words.
    fn feed_block(sha: &mut Sha256Regs, block: &[u8; 64]) {
        for i in 0..16 {
            let w = u32::from_be_bytes([
                block[i * 4],
                block[i * 4 + 1],
                block[i * 4 + 2],
                block[i * 4 + 3],
            ]);
            sha.write32(WDATA_OFFSET, w, 0);
        }
    }

    /// Collect the 8-word digest.
    fn digest(sha: &Sha256Regs) -> [u32; 8] {
        let mut d = [0u32; 8];
        for i in 0..8 {
            d[i] = sha.read32(SUM0_OFFSET + (i as u32) * 4);
        }
        d
    }

    /// Render a [u32; 8] digest as a 64-char lowercase hex string.
    fn hex(d: &[u32; 8]) -> String {
        let mut s = String::with_capacity(64);
        for w in d {
            s.push_str(&format!("{:08x}", w));
        }
        s
    }

    /// FIPS-180-4 Appendix A.1 — empty string. One pre-padded block.
    #[test]
    fn sha256_empty_string() {
        let mut block = [0u8; 64];
        // Padding: 0x80 followed by zeros, then 64-bit length in bits
        // at the end. Length = 0.
        block[0] = 0x80;
        // length bytes already zero.

        let mut sha = Sha256Regs::new();
        start(&mut sha);
        feed_block(&mut sha, &block);
        assert_eq!(
            sha.read32(CSR_OFFSET) & CSR_SUM_VALID_BIT,
            CSR_SUM_VALID_BIT,
            "CSR.SUM_VALID must read back as 1"
        );
        assert_eq!(
            hex(&digest(&sha)),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
        );
    }

    /// FIPS-180-4 Appendix A.1 — "abc". One pre-padded block.
    #[test]
    fn sha256_abc() {
        let msg = b"abc";
        let mut block = [0u8; 64];
        block[..3].copy_from_slice(msg);
        block[3] = 0x80; // padding sentinel
        let bit_len: u64 = (msg.len() as u64) * 8;
        block[56..64].copy_from_slice(&bit_len.to_be_bytes());

        let mut sha = Sha256Regs::new();
        start(&mut sha);
        feed_block(&mut sha, &block);
        assert_eq!(
            hex(&digest(&sha)),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
        );
    }

    /// FIPS-180-4 Appendix A.2 — 56-byte "abcdbcde…nopq" (two blocks,
    /// 448 message bits + 0x80 + 56 zero bits in block 0, 56 zero bits
    /// then 64-bit length at end of block 1).
    #[test]
    fn sha256_two_block_message() {
        let msg = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
        assert_eq!(msg.len(), 56);
        // Padded message is 64 + 64 = 128 bytes (448 + 64 bits of
        // padding + length spill into a second block).
        let mut padded = [0u8; 128];
        padded[..56].copy_from_slice(msg);
        padded[56] = 0x80;
        let bit_len: u64 = (msg.len() as u64) * 8;
        padded[120..128].copy_from_slice(&bit_len.to_be_bytes());

        let mut sha = Sha256Regs::new();
        start(&mut sha);
        let (b0, b1) = padded.split_at(64);
        let b0: &[u8; 64] = b0.try_into().unwrap();
        let b1: &[u8; 64] = b1.try_into().unwrap();
        feed_block(&mut sha, b0);
        feed_block(&mut sha, b1);
        assert_eq!(
            hex(&digest(&sha)),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1",
        );
    }

    /// START clears accumulator and state.
    #[test]
    fn start_resets_state() {
        let mut sha = Sha256Regs::new();
        // Feed a partial block, then START — state + word_count wipe.
        sha.write32(WDATA_OFFSET, 0xDEAD_BEEF, 0);
        sha.write32(WDATA_OFFSET, 0xCAFE_F00D, 0);
        assert_eq!(sha.word_count, 2);
        start(&mut sha);
        assert_eq!(sha.word_count, 0);
        assert_eq!(sha.state, SHA256_IV);
    }

    /// As reset leaves CSR, a buffer is hashed in its own byte order, whatever
    /// the size of the writes.
    #[test]
    fn buffers_are_hashed_in_their_byte_order() {
        let mut block = [0u8; 64];
        block[..4].copy_from_slice(b"abc\x80");
        block[63] = 24;
        let abc = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";
        const SET: u32 = 2;

        let mut sha = Sha256Regs::new();
        assert_eq!(sha.read32(CSR_OFFSET), 0x1206, "CSR's reset value");
        sha.write32(CSR_OFFSET, CSR_START_BIT, SET);
        for w in block.chunks(4) {
            sha.write32(WDATA_OFFSET, u32::from_le_bytes(w.try_into().unwrap()), 0);
        }
        assert_eq!(hex(&digest(&sha)), abc);

        sha.write32(CSR_OFFSET, CSR_START_BIT, SET);
        for h in block.chunks(2) {
            sha.write_narrow_data(u16::from_le_bytes(h.try_into().unwrap()) as u32, 2);
        }
        assert_eq!(hex(&digest(&sha)), abc);

        sha.write32(CSR_OFFSET, CSR_START_BIT, SET);
        for b in &block[..63] {
            sha.write_narrow_data(*b as u32, 1);
        }
        assert_eq!(sha.read32(CSR_OFFSET) & CSR_SUM_VALID_BIT, 0);
        sha.write_narrow_data(block[63] as u32, 1);
        assert_ne!(sha.read32(CSR_OFFSET) & CSR_SUM_VALID_BIT, 0);
        assert_eq!(hex(&digest(&sha)), abc);
    }
}
