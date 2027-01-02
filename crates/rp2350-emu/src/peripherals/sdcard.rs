//! An SDHC card on an SPI bus: the SPI mode of the SD Physical Layer
//! Simplified Specification, section 7, as far as FAT drivers use it.
//!
//! The card is always ready: a block that is read follows its R1 after one
//! byte, one that is written keeps the card busy for one byte. High speed
//! (CMD6) is granted and changes nothing.

use std::collections::VecDeque;

use super::spi::SpiDevice;

pub const BLOCK: usize = 512;
/// CSD v2 encodes capacity in units of 512 KiB.
pub const CSD_BLOCKS_PER_UNIT: u32 = 1024;

/// What the card keeps its blocks in.
pub trait BlockStore: Send {
    fn blocks(&self) -> u32;
    /// `false`: the block could not be read.
    fn read(&mut self, block: u32, data: &mut [u8; BLOCK]) -> bool;
    fn write(&mut self, block: u32, data: &[u8; BLOCK]) -> bool;
}

/// A card in memory. A last part that is no whole block is not there.
impl BlockStore for Vec<u8> {
    fn blocks(&self) -> u32 {
        (self.len() / BLOCK) as u32
    }

    fn read(&mut self, block: u32, data: &mut [u8; BLOCK]) -> bool {
        data.copy_from_slice(&self[block as usize * BLOCK..][..BLOCK]);
        true
    }

    fn write(&mut self, block: u32, data: &[u8; BLOCK]) -> bool {
        self[block as usize * BLOCK..][..BLOCK].copy_from_slice(data);
        true
    }
}

// R1
const IDLE: u8 = 1 << 0;
const ERASE_RESET: u8 = 1 << 1;
const ILLEGAL_COMMAND: u8 = 1 << 2;
const CRC_ERROR: u8 = 1 << 3;
const ERASE_SEQ_ERROR: u8 = 1 << 4;
const ADDRESS_ERROR: u8 = 1 << 5;
const R2_ERROR: u8 = 1 << 2;

// Tokens
const START_BLOCK: u8 = 0xFE;
const START_MULTIPLE_WRITE: u8 = 0xFC;
const STOP_MULTIPLE_WRITE: u8 = 0xFD;
const READ_ERROR: u8 = 0x01;
const OUT_OF_RANGE: u8 = 0x08;

// Data response
const ACCEPTED: u8 = 0x05;
const WRITE_ERROR: u8 = 0x0D;

const OCR: u32 = 0x00FF_8000; // 2.7 to 3.6 V
const OCR_POWERED_UP: u32 = 1 << 31;
const OCR_CCS: u32 = 1 << 30; // addresses are blocks

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum State {
    Command,
    /// Blocks follow each other until CMD12.
    Reading(u32),
    /// Waits for a token; `multiple`: until the stop token.
    Writing {
        block: u32,
        multiple: bool,
    },
}

#[derive(Default, PartialEq, Eq)]
enum Erase {
    #[default]
    Idle,
    Start(u32),
    Range(u32, u32),
}

pub struct SdCard {
    store: Box<dyn BlockStore>,
    /// Left the idle state by ACMD41.
    ready: bool,
    /// The next command is an application-specific one.
    app: bool,
    high_speed: bool,
    state: State,
    command: Vec<u8>,
    /// The block that comes in and its CRC; empty: no token yet.
    data: Vec<u8>,
    receiving: bool,
    out: VecDeque<u8>,
    erase: Erase,
    status2: u8,
}

fn crc16(data: &[u8]) -> u16 {
    data.iter().fold(0, |crc, &b| {
        (0..8).fold(crc ^ (b as u16) << 8, |c, _| {
            if c & 0x8000 != 0 {
                c << 1 ^ 0x1021
            } else {
                c << 1
            }
        })
    })
}

fn crc7(data: &[u8]) -> u8 {
    data.iter().fold(0, |crc, &b| {
        (0..8).fold(
            crc ^ b,
            |c, _| {
                if c & 0x80 != 0 { c << 1 ^ 0x12 } else { c << 1 }
            },
        )
    }) | 1
}

impl SdCard {
    pub fn new(store: Box<dyn BlockStore>) -> Self {
        Self {
            store,
            ready: false,
            app: false,
            high_speed: false,
            state: State::Command,
            command: Vec::with_capacity(6),
            data: Vec::with_capacity(BLOCK + 2),
            receiving: false,
            out: VecDeque::with_capacity(BLOCK + 8),
            erase: Erase::Idle,
            status2: 0,
        }
    }

    fn data_block(&mut self, data: &[u8]) {
        self.out.extend([0xFF, START_BLOCK]);
        self.out.extend(data);
        self.out.extend(crc16(data).to_be_bytes());
    }

    fn send_block(&mut self, block: u32) {
        let mut data = [0; BLOCK];
        if block >= self.store.blocks() {
            self.out.extend([0xFF, OUT_OF_RANGE]);
        } else if self.store.read(block, &mut data) {
            self.data_block(&data);
        } else {
            self.out.extend([0xFF, READ_ERROR]);
        }
    }

    /// CSD version 2.0: a card with block addresses, 25 or 50 MHz.
    fn csd(&self) -> [u8; 16] {
        let size = (self.store.blocks() / CSD_BLOCKS_PER_UNIT).max(1) - 1;
        let mut csd = [
            0x40,
            0x0E,
            0x00,
            if self.high_speed { 0x5A } else { 0x32 },
            0x5B,
            0x59,
            0x00,
            (size >> 16) as u8 & 0x3F,
            (size >> 8) as u8,
            size as u8,
            0x7F,
            0x80,
            0x0A,
            0x40,
            0x00,
            0x00,
        ];
        csd[15] = crc7(&csd[..15]);
        csd
    }

    fn cid(&self) -> [u8; 16] {
        let mut cid = *b"\0EMPICOE\x10\0\0\0\x01\x01\x01\0";
        cid[15] = crc7(&cid[..15]);
        cid
    }

    /// SWITCH_FUNC: of group 1 the functions 0 and 1 (high speed), of the
    /// others only the function 0.
    fn switch(&mut self, arg: u32) -> [u8; 64] {
        let mut status = [0; 64];
        status[1] = 200; // mA
        for group in 0..6 {
            status[13 - 2 * group] = 0x01;
        }
        status[13] = 0x03;
        let access = match arg & 0xF {
            0xF => self.high_speed as u8,
            n @ (0 | 1) => n as u8,
            _ => 0xF,
        };
        status[16] = access;
        if arg >> 31 != 0 && access != 0xF {
            self.high_speed = access == 1;
        }
        status
    }

    fn execute(&mut self) {
        let c: [u8; 6] = self.command[..].try_into().expect("six bytes");
        self.command.clear();
        tracing::info!("SD card: {c:02x?}");
        let (index, arg) = (c[0] & 0x3F, u32::from_be_bytes([c[1], c[2], c[3], c[4]]));
        let app = std::mem::take(&mut self.app);
        let mut r1 = if self.ready { 0 } else { IDLE };
        // SEND_STATUS is the only command allowed to interrupt an erase sequence.
        if self.erase != Erase::Idle && !matches!(index, 13 | 32 | 33 | 38) {
            self.erase = Erase::Idle;
            r1 |= ERASE_RESET;
        }
        // A byte of N_CR before the response
        self.out.push_back(0xFF);

        // Only these two have their CRC checked in SPI mode by default
        if matches!(index, 0 | 8) && c[5] != crc7(&c[..5]) {
            return self.out.push_back(r1 | CRC_ERROR);
        }
        let in_range = arg < self.store.blocks();
        match (index, app) {
            (0, _) => {
                self.ready = false;
                self.high_speed = false;
                self.status2 = 0;
                self.out.push_back(IDLE);
            }
            (8, _) => self.out.extend([r1, 0, 0, c[3] & 0x0F, c[4]]),
            (55, _) => {
                self.app = true;
                self.out.push_back(r1);
            }
            (41, true) => {
                self.ready = true;
                self.out.push_back(0);
            }
            (58, _) => {
                self.out.push_back(r1);
                let up = if self.ready {
                    OCR_POWERED_UP | OCR_CCS
                } else {
                    0
                };
                self.out.extend((OCR | up).to_be_bytes());
            }
            (59, _) => self.out.push_back(r1),
            _ if !self.ready => self.out.push_back(IDLE | ILLEGAL_COMMAND),

            (6, false) => {
                self.out.push_back(r1);
                let status = self.switch(arg);
                self.data_block(&status);
            }
            (9, _) => {
                self.out.push_back(r1);
                let csd = self.csd();
                self.data_block(&csd);
            }
            (10, _) => {
                self.out.push_back(r1);
                let cid = self.cid();
                self.data_block(&cid);
            }
            // A stuff byte before the response, a busy one after it
            (12, _) => {
                self.state = State::Command;
                self.out.clear();
                self.out.extend([0xFF, 0xFF, r1, 0]);
            }
            (13, false) => self.out.extend([r1, std::mem::take(&mut self.status2)]),
            (13, true) => {
                self.out.extend([0, 0]);
                self.data_block(&[0; 64]);
            }
            (16, _) | (23, _) => self.out.push_back(r1),
            (17 | 18 | 24 | 25 | 32 | 33, _) if !in_range => {
                self.erase = Erase::Idle;
                self.out.push_back(r1 | ADDRESS_ERROR);
            }
            (17, _) => {
                self.out.push_back(r1);
                self.send_block(arg);
            }
            (18, _) => {
                self.out.push_back(r1);
                self.state = State::Reading(arg);
            }
            (24 | 25, _) => {
                self.out.push_back(r1);
                self.state = State::Writing {
                    block: arg,
                    multiple: index == 25,
                };
            }
            (32 | 33 | 38, false) => self.erase_command(index, arg),
            _ => self.out.push_back(r1 | ILLEGAL_COMMAND),
        }
    }

    fn erase_command(&mut self, index: u8, arg: u32) {
        match (index, std::mem::take(&mut self.erase)) {
            (32, Erase::Idle) => self.erase = Erase::Start(arg),
            (33, Erase::Start(first)) if first <= arg => self.erase = Erase::Range(first, arg),
            (38, Erase::Range(first, last)) => {
                for block in first..=last {
                    if !self.store.write(block, &[0; BLOCK]) {
                        self.status2 |= R2_ERROR;
                        break;
                    }
                }
                self.out.extend([0, 0]);
                return;
            }
            _ => return self.out.push_back(ERASE_SEQ_ERROR),
        }
        self.out.push_back(0);
    }

    /// A byte of the data that is written to the card.
    fn receive(&mut self, byte: u8, block: u32, multiple: bool) {
        if !self.receiving {
            match byte {
                START_BLOCK if !multiple => self.receiving = true,
                START_MULTIPLE_WRITE if multiple => self.receiving = true,
                STOP_MULTIPLE_WRITE if multiple => {
                    self.state = State::Command;
                    self.out.extend([0xFF, 0]);
                }
                _ => {}
            }
            return;
        }
        self.data.push(byte);
        if self.data.len() < BLOCK + 2 {
            return;
        }
        self.receiving = false;
        let data: [u8; BLOCK] = self.data[..BLOCK].try_into().expect("a block");
        self.data.clear();
        let written = block < self.store.blocks() && self.store.write(block, &data);
        if !written {
            self.status2 |= R2_ERROR;
        }
        self.out
            .extend([if written { ACCEPTED } else { WRITE_ERROR }, 0]);
        self.state = if multiple {
            State::Writing {
                block: block.wrapping_add(1),
                multiple,
            }
        } else {
            State::Command
        };
    }
}

impl SpiDevice for SdCard {
    fn select(&mut self, selected: bool) {
        // The card gives up what it was saying; what it is told to do, stays
        if !selected {
            self.command.clear();
            self.data.clear();
            self.receiving = false;
            self.out.clear();
        }
    }

    fn exchange(&mut self, byte: u8) -> u8 {
        let out = self.send();
        self.take(byte);
        out
    }
}

impl SdCard {
    /// The byte that goes out while the next one comes in.
    fn send(&mut self) -> u8 {
        if self.out.is_empty()
            && let State::Reading(block) = self.state
        {
            self.send_block(block);
            self.state = State::Reading(block.wrapping_add(1));
        }
        self.out.pop_front().unwrap_or(0xFF)
    }

    fn take(&mut self, byte: u8) {
        if let State::Writing { block, multiple } = self.state
            && self.command.is_empty()
            && (self.receiving || byte >> 6 != 1)
        {
            // While the card says something it does not listen for a token
            if self.receiving || self.out.is_empty() {
                self.receive(byte, block, multiple);
            }
        } else if !self.command.is_empty() || byte >> 6 == 1 {
            self.command.push(byte);
            if self.command.len() == 6 {
                self.execute();
            }
        }
    }
}

/// Physical GPIOs of a card connected to a PIO block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SdPins {
    pub sck: u8,
    pub mosi: u8,
    pub miso: u8,
    pub cs: u8,
}

/// The card by its edges, SPI mode 0: it takes a bit when SCK rises and shows
/// the next one when SCK falls.
pub(crate) struct SdAtPins {
    card: SdCard,
    pub(crate) pins: SdPins,
    selected: bool,
    clock: bool,
    bits: u8,
    incoming: u8,
    outgoing: u8,
}

impl SdAtPins {
    pub(crate) fn new(card: SdCard, pins: SdPins) -> Self {
        assert!(
            [pins.sck, pins.mosi, pins.miso, pins.cs]
                .iter()
                .all(|&pin| usize::from(pin) < super::io_bank0::GPIO_COUNT)
        );
        Self {
            card,
            pins,
            selected: false,
            clock: false,
            bits: 0,
            incoming: 0,
            outgoing: 0xFF,
        }
    }

    /// The pins before the clocks to come. Is its chip select low?
    pub(crate) fn select(&mut self, pins: u64) -> bool {
        let on = pins >> self.pins.cs & 1 == 0;
        if on != self.selected {
            tracing::info!("SD card: selected {on}, {} bits", self.bits);
            self.selected = on;
            self.card.select(on);
            self.bits = 0;
            // (It may still be high from a byte that was for nobody)
            self.clock = pins >> self.pins.sck & 1 != 0;
            self.outgoing = if on { self.card.send() } else { 0xFF };
        }
        on
    }

    /// SCK and MOSI as they are now.
    pub(crate) fn see(&mut self, pins: u64) {
        let clock = pins >> self.pins.sck & 1 != 0;
        if clock == self.clock {
            return;
        }
        self.clock = clock;
        if clock {
            self.incoming = self.incoming << 1 | (pins >> self.pins.mosi & 1) as u8;
            self.bits += 1;
        } else if self.bits == 8 {
            self.bits = 0;
            self.card.take(self.incoming);
            self.outgoing = self.card.send();
        } else if self.bits != 0 {
            self.outgoing = self.outgoing << 1 | 1;
        }
    }

    /// What it puts on MISO, in its place.
    pub(crate) fn level(&self) -> u64 {
        u64::from(self.outgoing >> 7) << self.pins.miso
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Host(SdCard);

    impl Host {
        fn new() -> Self {
            let mut image = vec![0; 4096 * BLOCK];
            for (i, b) in image.iter_mut().enumerate() {
                *b = (i / BLOCK) as u8 ^ i as u8;
            }
            Host(SdCard::new(Box::new(image)))
        }

        fn command(&mut self, index: u8, arg: u32) -> u8 {
            let mut c = vec![0x40 | index];
            c.extend(arg.to_be_bytes());
            c.push(crc7(&c));
            for b in c {
                self.0.exchange(b);
            }
            (0..10)
                .map(|_| self.0.exchange(0xFF))
                .find(|r| r & 0x80 == 0)
                .expect("no response")
        }

        fn started() -> Self {
            let mut h = Self::new();
            assert_eq!(h.command(0, 0), IDLE);
            assert_eq!(h.command(8, 0x1AA), IDLE);
            assert_eq!(h.bytes(4), [0, 0, 1, 0xAA]);
            assert_eq!(h.command(17, 0), IDLE | ILLEGAL_COMMAND);
            assert_eq!(h.command(55, 0), IDLE);
            assert_eq!(h.command(41, 1 << 30), 0);
            assert_eq!(h.command(58, 0), 0);
            assert_eq!(h.bytes(4), (OCR | OCR_POWERED_UP | OCR_CCS).to_be_bytes());
            h
        }

        fn bytes(&mut self, n: usize) -> Vec<u8> {
            (0..n).map(|_| self.0.exchange(0xFF)).collect()
        }

        fn block(&mut self, n: usize) -> Vec<u8> {
            let token = (0..10).map(|_| self.0.exchange(0xFF)).find(|&t| t != 0xFF);
            assert_eq!(token, Some(START_BLOCK));
            let data = self.bytes(n);
            assert_eq!(self.bytes(2), crc16(&data).to_be_bytes());
            data
        }

        fn send(&mut self, token: u8, fill: u8) {
            self.0.exchange(token);
            for _ in 0..BLOCK {
                self.0.exchange(fill);
            }
            self.bytes(2);
            assert_eq!(self.0.exchange(0xFF) & 0x1F, ACCEPTED);
            assert_eq!(self.0.exchange(0xFF), 0, "busy");
            assert_eq!(self.0.exchange(0xFF), 0xFF, "no longer");
        }
    }

    #[test]
    fn known_crcs() {
        assert_eq!(crc7(&[0x40, 0, 0, 0, 0]), 0x95);
        assert_eq!(crc7(&[0x48, 0, 0, 1, 0xAA]), 0x87);
        assert_eq!(crc16(b"123456789"), 0x31C3);
    }

    #[test]
    fn a_wrong_crc_is_noticed_in_cmd0() {
        let mut c = Host::new().0;
        for b in [0x40, 0, 0, 0, 0, 0x01, 0xFF] {
            c.exchange(b);
        }
        assert_eq!(c.exchange(0xFF), IDLE | CRC_ERROR);
    }

    #[test]
    fn reads_one_block_and_many() {
        let mut h = Host::started();
        assert_eq!(h.command(17, 3), 0);
        assert_eq!(h.block(BLOCK)[..3], [3, 2, 1]);
        assert_eq!(h.command(18, 7), 0);
        assert_eq!(h.block(BLOCK)[0], 7);
        assert_eq!(h.block(BLOCK)[0], 8);
        h.bytes(100);
        assert_eq!(h.command(12, 0), 0);
        h.bytes(1);
        assert_eq!(h.bytes(4), [0xFF; 4]);
        assert_eq!(h.command(17, 4096), ADDRESS_ERROR);
    }

    #[test]
    fn writes_one_block_and_many() {
        let mut h = Host::started();
        assert_eq!(h.command(24, 5), 0);
        // Data that looks like a command
        h.send(START_BLOCK, 0x51);
        assert_eq!(h.command(25, 9), 0);
        h.send(START_MULTIPLE_WRITE, 0xAB);
        h.send(START_MULTIPLE_WRITE, 0xCD);
        h.0.exchange(STOP_MULTIPLE_WRITE);
        h.bytes(2);
        for (block, value) in [(5, 0x51), (9, 0xAB), (10, 0xCD), (11, 11)] {
            assert_eq!(h.command(17, block), 0);
            assert_eq!(h.block(BLOCK)[0], value);
        }
    }

    #[test]
    fn erase_requires_a_fresh_ordered_range() {
        let mut h = Host::started();
        assert_eq!(h.command(38, 0), 0x10);
        assert_eq!(h.command(17, 0), 0);
        assert_eq!(h.block(BLOCK)[..3], [0, 1, 2]);
        assert_eq!(h.command(33, 5), ERASE_SEQ_ERROR);
        assert_eq!(h.command(32, 5), 0);
        assert_eq!(h.command(33, 4), ERASE_SEQ_ERROR);
        assert_eq!(h.command(38, 0), ERASE_SEQ_ERROR);
        assert_eq!(h.command(32, 3), 0);
        assert_eq!(h.command(33, 4096), ADDRESS_ERROR);
        assert_eq!(h.command(38, 0), ERASE_SEQ_ERROR);

        assert_eq!(h.command(32, 3), 0);
        assert_eq!(h.command(13, 0), 0);
        assert_eq!(h.bytes(1), [0]);
        assert_eq!(h.command(33, 4), 0);
        assert_eq!(h.command(38, 0), 0);
        assert_eq!(h.bytes(2), [0, 0xff]);
        assert_eq!(h.command(38, 0), ERASE_SEQ_ERROR);
        for block in 2..=5 {
            assert_eq!(h.command(17, block), 0);
            let data = h.block(BLOCK);
            assert_eq!(data.iter().all(|&b| b == 0), (3..=4).contains(&block));
        }
    }

    #[test]
    fn reset_and_unrelated_commands_cancel_erase() {
        let mut h = Host::started();
        for command in [0, 16] {
            assert_eq!(h.command(32, 0), 0);
            assert_eq!(h.command(33, 4), 0);
            if command == 0 {
                assert_eq!(h.command(0, 0), IDLE);
                assert_eq!(h.command(55, 0), IDLE);
                assert_eq!(h.command(41, 1 << 30), 0);
            } else {
                assert_eq!(h.command(16, BLOCK as u32), ERASE_RESET);
            }
            assert_eq!(h.command(38, 0), ERASE_SEQ_ERROR);
        }
    }

    #[test]
    fn erase_reports_a_store_failure_once_and_stops_writing() {
        struct ReadOnly;
        impl BlockStore for ReadOnly {
            fn blocks(&self) -> u32 {
                1024
            }
            fn read(&mut self, _: u32, _: &mut [u8; BLOCK]) -> bool {
                false
            }
            fn write(&mut self, block: u32, _: &[u8; BLOCK]) -> bool {
                assert_eq!(block, 5);
                false
            }
        }
        let mut h = Host::started();
        h.0.store = Box::new(ReadOnly);
        assert_eq!(h.command(32, 5), 0);
        assert_eq!(h.command(33, 7), 0);
        assert_eq!(h.command(38, 0), 0);
        h.bytes(1);
        for status in [0x04, 0] {
            assert_eq!(h.command(13, 0), 0);
            assert_eq!(h.bytes(1), [status]);
        }
    }

    #[test]
    fn grants_high_speed() {
        let mut h = Host::started();
        assert_eq!(h.command(6, 0x00FF_FFF1), 0);
        let status = h.block(64);
        assert_eq!((status[13] & 2, status[16] & 15), (2, 1));
        assert!(!h.0.high_speed);
        assert_eq!(h.command(6, 0x80FF_FFF1), 0);
        h.block(64);
        assert!(h.0.high_speed);
        assert_eq!(h.command(9, 0), 0);
        assert_eq!(h.block(16)[3], 0x5A);
    }

    #[test]
    fn tells_its_size() {
        let mut h = Host::started();
        assert_eq!(h.command(9, 0), 0);
        let csd = h.block(16);
        let size = u32::from_be_bytes([0, csd[7] & 0x3F, csd[8], csd[9]]);
        assert_eq!((size + 1) * 1024, 4096);
    }

    #[test]
    fn pio_card_follows_the_cs_output_with_input_disabled() {
        use crate::peripherals::{io_bank0::IO_BANK0_BASE, pads_bank0::PADS_BANK0_BASE};
        const GPIO_HI_OUT: u32 = 0xd000_0014;
        const GPIO_HI_OE: u32 = 0xd000_0034;
        const CS: u8 = 43;
        let mut emu = crate::Emulator::new(Default::default());
        let pins = SdPins {
            sck: 6,
            mosi: 7,
            miso: 4,
            cs: CS,
        };
        emu.attach_sd_pins(pins, Box::new(vec![0u8; BLOCK]));
        emu.bus.write32(IO_BANK0_BASE + 4 + 8 * u32::from(CS), 5, 0);
        emu.bus
            .write32(PADS_BANK0_BASE + 4 + 4 * u32::from(CS), 0, 0);
        let mask = 1 << (CS - 32);
        for (enable, output, selected) in [
            (0, 0, false),
            (mask, mask, false),
            (mask, 0, true),
            (mask, mask, false),
        ] {
            emu.bus.write32(GPIO_HI_OUT, output, 0);
            emu.bus.write32(GPIO_HI_OE, enable, 0);
            emu.tick_pio(1);
            assert!(!emu.gpio_read(CS));
            assert_eq!(emu.sd_at_pins.as_ref().unwrap().selected, selected);
        }
    }

    #[test]
    fn at_pins_a_byte_goes_out_from_its_top_bit_while_another_comes_in() {
        for base in [0, 32] {
            let pins = SdPins {
                sck: base + 6,
                mosi: base + 7,
                miso: base + 4,
                cs: base + 5,
            };
            check_pin_exchange(pins);
        }
    }

    fn check_pin_exchange(pins: SdPins) {
        let mut card = SdAtPins::new(Host::new().0, pins);
        assert!(!card.select(1 << pins.cs));
        let mut exchange = |byte: u8| {
            (0..8).rev().fold(0u8, |got, bit| {
                let data = u64::from(byte >> bit & 1) << pins.mosi;
                card.select(data);
                card.see(data);
                let got = got << 1 | (card.level() >> pins.miso & 1) as u8;
                card.see(data | 1 << pins.sck);
                card.see(data);
                got
            })
        };
        for b in [0x40, 0, 0, 0, 0, 0x95] {
            assert_eq!(exchange(b), 0xFF);
        }
        let answer = (0..10).map(|_| exchange(0xFF)).find(|r| *r != 0xFF);
        assert_eq!(answer, Some(IDLE));
    }
}
