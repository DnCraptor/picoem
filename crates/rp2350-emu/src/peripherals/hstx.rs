//! RP2350 HSTX (datasheet §12.11): the serialiser of GPIO 12 to 19.
//!
//! The control registers are at `0x400C_0000`, the FIFO at `0x5060_0000`.
//! Words come out of the FIFO, through the command expander with its TMDS
//! encoder if `CSR.EXPAND_EN` says so, into the output shift register, where
//! each stays for `CSR.N_SHIFTS` cycles of `clk_hstx`. A host that listens
//! ([`Hstx::listen`]) gets those words, and with [`HstxWiring::pins`] what
//! the eight pins do while one of them is there.
//!
//! Not modelled: the coupled mode (`CSR.COUPLED_MODE`), and the cycles the
//! expander takes to pop commands.

use super::apply_alias_rmw;

/// The control registers, on the APB.
pub const HSTX_CTRL_BASE: u32 = 0x400C_0000;
/// The FIFO, on the AHB.
pub const HSTX_FIFO_BASE: u32 = 0x5060_0000;

const CSR: u32 = 0x00;
const BIT0: u32 = 0x04;
const BIT7: u32 = 0x20;
const EXPAND_SHIFT: u32 = 0x24;
const EXPAND_TMDS: u32 = 0x28;

const CSR_EN: u32 = 1 << 0;
const CSR_EXPAND_EN: u32 = 1 << 1;
const CSR_RESET: u32 = 0x1005_0600;
const CSR_MASK: u32 = 0xFF1F_1F73;

const BIT_INV: u32 = 1 << 16;
const BIT_CLK: u32 = 1 << 17;
const BIT_MASK: u32 = 0x0003_1F1F;

const EXPAND_SHIFT_RESET: u32 = 0x0100_0100;
const EXPAND_SHIFT_MASK: u32 = 0x1F1F_1F1F;
const EXPAND_TMDS_MASK: u32 = 0x00FF_FFFF;

const STAT: u32 = 0x00;
const FIFO: u32 = 0x04;
const STAT_FULL: u32 = 1 << 8;
const STAT_EMPTY: u32 = 1 << 9;
const STAT_WOF: u32 = 1 << 10;

const DEPTH: usize = 8;

/// A count that never ends.
const ENDLESS: u32 = u32::MAX;

/// How the output shift register gets to the pins.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HstxWiring {
    /// `BIT0` to `BIT7`.
    pub bit: [u32; 8],
    /// Cycles of `clk_hstx` a word stays, 1 to 32.
    pub shifts: u8,
    /// How far the register rotates right in each of them.
    pub shift: u8,
    /// The period of the clock generator in cycles, 1 to 16.
    pub clkdiv: u8,
    /// Where in it the generator begins, in half cycles.
    pub clkphase: u8,
}

impl HstxWiring {
    /// The levels of GPIO 12 (bit 0) to 19 in each half cycle of `clk_hstx`
    /// that `word` is in the shift register. The clock is as if the generator
    /// had begun with the word, which is so if its period fits.
    pub fn pins(&self, word: u32) -> impl Iterator<Item = u8> + '_ {
        (0..2 * self.shifts as u32).map(move |half| {
            let held = word.rotate_right(half / 2 * self.shift as u32 & 31);
            let period = 2 * self.clkdiv as u32;
            let clock = (self.clkphase as u32 + half) % period >= period / 2;
            self.bit.iter().enumerate().fold(0, |pins, (i, bit)| {
                let select = if half & 1 == 0 { bit } else { &(bit >> 8) };
                let level = if bit & BIT_CLK != 0 {
                    clock
                } else {
                    held >> (select & 31) & 1 != 0
                };
                pins | u8::from(level != (bit & BIT_INV != 0)) << i
            })
        })
    }
}

/// Words that were in the output shift register one after the other.
#[derive(Debug, Clone)]
pub struct HstxSent {
    pub wiring: HstxWiring,
    pub words: Vec<u32>,
}

/// The command that the expander is at.
#[derive(Default)]
struct Run {
    encoded: bool,
    repeat: bool,
    /// Words it still puts out; 0: the next word of the FIFO is a command.
    left: u32,
    /// The expansion shift register, and how often it is still good.
    held: u32,
    uses: u32,
}

pub struct Hstx {
    csr: u32,
    bit: [u32; 8],
    expand_shift: u32,
    expand_tmds: u32,
    fifo: [u32; DEPTH],
    first: usize,
    level: usize,
    overflowed: bool,
    run: Run,
    disparity: [i32; 3],
    /// Time that the shift register has not used yet, in periods of
    /// `clk_sys` times `clk_hstx` in Hz.
    due: u64,
    sent: Option<Vec<HstxSent>>,
}

impl Hstx {
    pub fn new() -> Self {
        Self {
            csr: CSR_RESET,
            bit: [0; 8],
            expand_shift: EXPAND_SHIFT_RESET,
            expand_tmds: 0,
            fifo: [0; DEPTH],
            first: 0,
            level: 0,
            overflowed: false,
            run: Run::default(),
            disparity: [0; 3],
            due: 0,
            sent: None,
        }
    }

    /// The block's reset. A host that listens goes on.
    pub fn reset(&mut self) {
        let sent = self.sent.take();
        *self = Self {
            sent,
            ..Self::new()
        };
    }

    /// From now on the words that go out are kept for [`Self::take_sent`].
    pub fn listen(&mut self) {
        self.sent.get_or_insert_default();
    }

    /// The words since the last call; a new [`HstxSent`] where the wiring has
    /// changed.
    pub fn take_sent(&mut self) -> Vec<HstxSent> {
        self.sent.as_mut().map(std::mem::take).unwrap_or_default()
    }

    /// `CSR.EN`
    pub fn is_on(&self) -> bool {
        self.csr & CSR_EN != 0
    }

    /// The DMA may write one more word.
    pub fn dreq(&self) -> bool {
        self.level < DEPTH
    }

    pub fn wiring(&self) -> HstxWiring {
        HstxWiring {
            bit: self.bit,
            shifts: count(self.csr >> 16) as u8,
            shift: (self.csr >> 8 & 31) as u8,
            clkdiv: match self.csr >> 28 {
                0 => 16,
                n => n as u8,
            },
            clkphase: (self.csr >> 24 & 15) as u8,
        }
    }

    fn control(&mut self, offset: u32) -> Option<(&mut u32, u32)> {
        Some(match offset {
            CSR => (&mut self.csr, CSR_MASK),
            BIT0..=BIT7 => (&mut self.bit[(offset - BIT0) as usize / 4], BIT_MASK),
            EXPAND_SHIFT => (&mut self.expand_shift, EXPAND_SHIFT_MASK),
            EXPAND_TMDS => (&mut self.expand_tmds, EXPAND_TMDS_MASK),
            _ => return None,
        })
    }

    pub fn read_ctrl(&mut self, offset: u32) -> u32 {
        self.control(offset).map_or(0, |(register, _)| *register)
    }

    pub fn write_ctrl(&mut self, offset: u32, value: u32, alias: u32) {
        if let Some((register, mask)) = self.control(offset) {
            apply_alias_rmw(register, value, alias);
            *register &= mask;
        }
        if !self.is_on() {
            // The shift registers are empty, and the expander is before a
            // command again; the FIFO keeps what it has.
            self.run = Run::default();
            self.disparity = [0; 3];
            self.due = 0;
        }
    }

    pub fn read_fifo(&self, offset: u32) -> u32 {
        if offset != STAT {
            return 0;
        }
        let mut stat = self.level as u32;
        if self.level == DEPTH {
            stat |= STAT_FULL;
        }
        if self.level == 0 {
            stat |= STAT_EMPTY;
        }
        if self.overflowed {
            stat |= STAT_WOF;
        }
        stat
    }

    pub fn write_fifo(&mut self, offset: u32, value: u32) {
        match offset {
            STAT if value & STAT_WOF != 0 => self.overflowed = false,
            FIFO if self.level == DEPTH => self.overflowed = true,
            FIFO => {
                self.fifo[(self.first + self.level) % DEPTH] = value;
                self.level += 1;
            }
            _ => {}
        }
    }

    fn pop(&mut self) -> Option<u32> {
        if self.level == 0 {
            return None;
        }
        let word = self.fifo[self.first];
        self.first = (self.first + 1) % DEPTH;
        self.level -= 1;
        Some(word)
    }

    /// What the output shift register gets next; `None`: nothing yet.
    fn next_word(&mut self) -> Option<u32> {
        if self.csr & CSR_EXPAND_EN == 0 {
            return self.pop();
        }
        while self.run.left == 0 {
            let command = self.pop()?;
            let op = command >> 12 & 15;
            if op < 4 {
                self.run = Run {
                    encoded: op & 2 != 0,
                    repeat: op & 1 != 0,
                    left: match command & 0xFFF {
                        0 => ENDLESS,
                        n => n,
                    },
                    ..Run::default()
                };
            }
        }
        // The upper half of EXPAND_SHIFT is for encoded data
        let shifts = self.expand_shift >> if self.run.encoded { 16 } else { 0 };
        if self.run.uses == 0 {
            self.run.held = self.pop()?;
            self.run.uses = if self.run.repeat {
                ENDLESS
            } else {
                count(shifts >> 8)
            };
        }
        let held = self.run.held;
        self.run.held = held.rotate_right(shifts & 31);
        for counter in [&mut self.run.uses, &mut self.run.left] {
            if *counter != ENDLESS {
                *counter -= 1;
            }
        }
        if !self.run.encoded {
            self.disparity = [0; 3];
            return Some(held);
        }
        Some((0..3).fold(0, |word, lane| {
            let field = self.expand_tmds >> (8 * lane);
            let bits = (field >> 5 & 7) + 1;
            let data = held.rotate_right(field & 31) & (0xFF00 >> bits & 0xFF);
            word | tmds(data as u8, &mut self.disparity[lane as usize]) << (10 * lane)
        }))
    }

    /// `clocks` cycles of `clk_sys`.
    pub fn tick(&mut self, clocks: u32, sys_hz: u32, hstx_hz: u32) {
        if !self.is_on() || hstx_hz == 0 {
            return;
        }
        let word_time = count(self.csr >> 16) as u64 * sys_hz as u64;
        self.due += clocks as u64 * hstx_hz as u64;
        while self.due >= word_time {
            let Some(word) = self.next_word() else {
                // The register stays empty until there is data, and goes on
                // at once then
                self.due = word_time;
                break;
            };
            self.due -= word_time;
            let wiring = self.wiring();
            if let Some(sent) = &mut self.sent {
                match sent.last_mut() {
                    Some(last) if last.wiring == wiring => last.words.push(word),
                    _ => sent.push(HstxSent {
                        wiring,
                        words: vec![word],
                    }),
                }
            }
        }
    }
}

impl Default for Hstx {
    fn default() -> Self {
        Self::new()
    }
}

/// A count field of five bits, in which 0 is 32.
fn count(field: u32) -> u32 {
    match field & 31 {
        0 => 32,
        n => n,
    }
}

/// The TMDS encoder of DVI 1.0, §3.2.2: a symbol of ten bits, the lowest
/// first on the line.
pub(crate) fn tmds(data: u8, disparity: &mut i32) -> u32 {
    let ones = data.count_ones();
    let xnor = ones > 4 || ones == 4 && data & 1 == 0;
    let mut q = data & 1;
    for i in 1..8 {
        let next = (q >> (i - 1) ^ data >> i) & 1 ^ u8::from(xnor);
        q |= next << i;
    }
    let bit8 = i32::from(!xnor);
    let surplus = 2 * q.count_ones() as i32 - 8;
    let (inverted, change) = if *disparity == 0 || surplus == 0 {
        (xnor, if xnor { -surplus } else { surplus })
    } else if (*disparity > 0) == (surplus > 0) {
        (true, 2 * bit8 - surplus)
    } else {
        (false, surplus - 2 * (1 - bit8))
    };
    *disparity += change;
    u32::from(if inverted { !q } else { q }) | (bit8 as u32) << 8 | u32::from(inverted) << 9
}

#[cfg(test)]
mod tests {
    use super::*;

    const SYS: u32 = 504_000_000;
    const HSTX: u32 = 126_000_000;

    fn words(h: &mut Hstx) -> Vec<u32> {
        h.take_sent().into_iter().flat_map(|s| s.words).collect()
    }

    /// Gives it all of `data` as the DMA would, and time for `n` words.
    fn send(h: &mut Hstx, data: &[u32], n: usize) -> Vec<u32> {
        let mut data = data.iter();
        let mut out = Vec::new();
        for _ in 0..n {
            while h.dreq()
                && let Some(&word) = data.next()
            {
                h.write_fifo(FIFO, word);
            }
            h.tick(20, SYS, HSTX);
            out.extend(words(h));
        }
        assert!(data.next().is_none());
        out
    }

    fn untmds(symbol: u32) -> u8 {
        let q = (if symbol >> 9 & 1 != 0 {
            !symbol
        } else {
            symbol
        }) as u8;
        let flip = if symbol >> 8 & 1 != 0 { 0 } else { 0xFE };
        q ^ q << 1 ^ flip
    }

    #[test]
    fn registers_after_a_reset() {
        let mut h = Hstx::new();
        h.write_ctrl(CSR, !0, 0);
        h.write_ctrl(BIT7, !0, 0);
        assert_eq!(h.read_ctrl(CSR), CSR_MASK);
        assert_eq!(h.read_ctrl(BIT7), BIT_MASK);
        h.reset();
        assert_eq!(h.read_ctrl(CSR), 0x1005_0600);
        assert_eq!(h.read_ctrl(BIT7), 0);
        assert_eq!(h.read_ctrl(EXPAND_SHIFT), 0x0100_0100);
        assert_eq!(h.read_fifo(STAT), STAT_EMPTY);
    }

    #[test]
    fn the_fifo_says_when_it_is_full() {
        let mut h = Hstx::new();
        for i in 0..8 {
            assert!(h.dreq());
            h.write_fifo(FIFO, i);
        }
        assert!(!h.dreq());
        assert_eq!(h.read_fifo(STAT), STAT_FULL | 8);
        h.write_fifo(FIFO, 8);
        assert_eq!(h.read_fifo(STAT), STAT_WOF | STAT_FULL | 8);
        h.write_fifo(STAT, STAT_WOF);
        assert_eq!(h.read_fifo(STAT), STAT_FULL | 8);
    }

    /// Without the expander: a word in so many cycles, and none while it is
    /// off.
    #[test]
    fn a_word_stays_for_its_shifts() {
        let mut h = Hstx::new();
        h.listen();
        (0..8).for_each(|i| h.write_fifo(FIFO, i));
        h.tick(1000, SYS, HSTX);
        assert!(words(&mut h).is_empty());
        h.write_ctrl(CSR, 1 << 28 | 5 << 16 | 16 << 8 | CSR_EN, 0);
        h.tick(19, SYS, HSTX);
        assert!(words(&mut h).is_empty());
        h.tick(1, SYS, HSTX);
        assert_eq!(words(&mut h), [0]);
        h.tick(60, SYS, HSTX);
        assert_eq!(words(&mut h), [1, 2, 3]);
        // Dry, it does not catch up
        h.tick(10_000, SYS, HSTX);
        assert_eq!(words(&mut h), [4, 5, 6, 7]);
        h.write_fifo(FIFO, 8);
        h.write_fifo(FIFO, 9);
        h.tick(1, SYS, HSTX);
        assert_eq!(words(&mut h), [8]);
    }

    #[test]
    fn the_expander_s_commands() {
        let mut h = Hstx::new();
        h.listen();
        // Raw: once each; encoded: two of 16 bits
        h.write_ctrl(EXPAND_SHIFT, 2 << 24 | 16 << 16 | 1 << 8, 0);
        // Lane 0 the low byte, lane 1 five bits from bit 8, lane 2 nothing
        h.write_ctrl(EXPAND_TMDS, 7 << 5 | (4 << 5 | 8) << 8 | 31 << 16, 0);
        h.write_ctrl(CSR, CSR_RESET | CSR_EXPAND_EN | CSR_EN, 0);
        let out = send(
            &mut h,
            &[
                0x1003,
                0x354,  // RAW_REPEAT
                0xF000, // NOP
                0x0002,
                1,
                2, // RAW
                0x2003,
                0xFF12_0834,
                0xEEEE_AB56, // TMDS, half of the last word left
                0x3002,
                0x9900_7780, // TMDS_REPEAT rotates as well
                0x0001,
                7,
            ],
            12,
        );
        assert_eq!(out[..5], [0x354, 0x354, 0x354, 1, 2]);
        let pixels: Vec<_> = out[5..10]
            .iter()
            .map(|w| (untmds(w & 0x3FF), untmds(w >> 10 & 0x3FF)))
            .collect();
        assert_eq!(
            pixels,
            [
                (0x34, 0x08),
                (0x12, 0xF8),
                (0x56, 0xA8),
                (0x80, 0x70),
                (0x00, 0x98)
            ]
        );
        assert_eq!(out[10..], [7]);
    }

    /// Every byte comes back, and the line stays balanced.
    #[test]
    fn tmds_symbols() {
        let mut disparity = 0;
        let mut balance = 0;
        for i in 0..4096u32 {
            let data = (i * 73 >> 3) as u8;
            let symbol = tmds(data, &mut disparity);
            assert_eq!(untmds(symbol), data);
            balance += 2 * symbol.count_ones() as i32 - 10;
            assert_eq!(balance, disparity);
            assert!(balance.abs() <= 10);
        }
        // DVI 1.0: black at the beginning of a line
        assert_eq!(tmds(0, &mut 0), 0x100);
    }

    #[test]
    fn what_the_pins_do() {
        let select = |p: u32, n: u32| n << 8 | p;
        let mut wiring = HstxWiring {
            bit: [0; 8],
            shifts: 5,
            shift: 2,
            clkdiv: 5,
            clkphase: 0,
        };
        wiring.bit[0] = BIT_CLK | BIT_INV;
        wiring.bit[1] = BIT_CLK;
        wiring.bit[2] = select(10, 11) | BIT_INV;
        wiring.bit[3] = select(10, 11);
        let pins: Vec<u8> = wiring.pins(0x2AB << 10).collect();
        assert_eq!(pins.len(), 10);
        for (i, p) in pins.iter().enumerate() {
            assert_eq!(p >> 3 & 1, (0x2AB >> i & 1) as u8);
            assert_eq!(p >> 1 & 1, u8::from(i >= 5));
            assert_eq!((p ^ p >> 1) & 5, 5);
        }
    }

    #[test]
    fn off_it_forgets_the_command_and_keeps_the_fifo() {
        let mut h = Hstx::new();
        h.listen();
        h.write_ctrl(CSR, CSR_RESET | CSR_EXPAND_EN | CSR_EN, 0);
        assert_eq!(send(&mut h, &[0x1000, 5], 3), [5, 5, 5]);
        h.write_ctrl(CSR, CSR_EN, 3);
        h.write_fifo(FIFO, 0x1001);
        h.write_fifo(FIFO, 6);
        h.tick(1000, SYS, HSTX);
        h.write_ctrl(CSR, CSR_EN, 2);
        assert_eq!(send(&mut h, &[], 3), [6]);
    }
}
