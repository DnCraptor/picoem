//! RP2350 SIO interpolators, DS-4 §§3.1.10–11. Offsets are relative
//! to the per-core INTERP0 or INTERP1 register block.
//!
//! | Offset | Register    | Notes                                                     |
//! |--------|-------------|-----------------------------------------------------------|
//! | 0x00   | ACCUM0      | RW                                                        |
//! | 0x04   | ACCUM1      | RW                                                        |
//! | 0x08   | BASE0       | RW                                                        |
//! | 0x0C   | BASE1       | RW                                                        |
//! | 0x10   | BASE2       | RW                                                        |
//! | 0x14   | POP_LANE0   | RO — reads compute result **and** update ACCUM0/1         |
//! | 0x18   | POP_LANE1   | RO — as above                                             |
//! | 0x1C   | POP_FULL    | RO — as above                                             |
//! | 0x20   | PEEK_LANE0  | RO — computes result, no side effects                     |
//! | 0x24   | PEEK_LANE1  | RO — ditto                                                |
//! | 0x28   | PEEK_FULL   | RO — ditto                                                |
//! | 0x2C   | CTRL_LANE0  | RW — read returns CTRL + OVERF bits                       |
//! | 0x30   | CTRL_LANE1  | RW                                                        |
//! | 0x34   | ACCUM0_ADD  | Read shifted and masked lane 0, write adds to ACCUM0      |
//! | 0x38   | ACCUM1_ADD  | Read shifted and masked lane 1, write adds to ACCUM1      |
//! | 0x3C   | BASE_1AND0  | Write both bases with per-lane sign extension              |

use super::super::peripherals::apply_alias_rmw;

const LANE_CONFIG: u32 = (1 << 21) - 1;
const CTRL_OVERF0: u32 = 1 << 23;
const CTRL_OVERF1: u32 = 1 << 24;
const CTRL_OVERF: u32 = 1 << 25;

pub struct Interp {
    /// ACCUM0, ACCUM1.
    pub accum: [u32; 2],
    /// BASE0, BASE1, BASE2.
    pub base: [u32; 3],
    /// OVERF is a live readout and has no storage.
    pub ctrl_lane: [u32; 2],
}

// CTRL_LANE0 and CTRL_LANE1

const CTRL_SHIFT_SHIFT: u32 = 0;
const CTRL_SHIFT_MASK: u32 = 0x1F;
const CTRL_MASK_LSB_SHIFT: u32 = 5;
const CTRL_MASK_LSB_MASK: u32 = 0x1F;
const CTRL_MASK_MSB_SHIFT: u32 = 10;
const CTRL_MASK_MSB_MASK: u32 = 0x1F;
const CTRL_SIGNED: u32 = 1 << 15;
const CTRL_CROSS_INPUT: u32 = 1 << 16;
const CTRL_CROSS_RESULT: u32 = 1 << 17;
const CTRL_ADD_RAW: u32 = 1 << 18;
const CTRL_FORCE_MSB_SHIFT: u32 = 19;
const CTRL_FORCE_MSB_MASK: u32 = 0x3;
const CTRL_BLEND: u32 = 1 << 21;
const CTRL_CLAMP: u32 = 1 << 22;

impl Interp {
    /// Zero-initialised — all registers clear, no CTRL bits set.
    pub const fn new() -> Self {
        Self {
            accum: [0; 2],
            base: [0; 3],
            ctrl_lane: [0; 2],
        }
    }

    /// 32-bit read at `offset` (0x00..=0x3C, stride 4) — per the register
    /// map. POP_LANE* / POP_FULL have side effects on ACCUM0/1; PEEK
    /// variants are pure.
    pub fn read(&mut self, offset: u32, is_interp1: bool) -> u32 {
        match offset & 0x3F {
            0x00 => self.accum[0],
            0x04 => self.accum[1],
            0x08 => self.base[0],
            0x0C => self.base[1],
            0x10 => self.base[2],
            0x14 => {
                let v = self.compute_lane(0, is_interp1);
                self.commit_pop(is_interp1);
                v
            }
            0x18 => {
                let v = self.compute_lane(1, is_interp1);
                self.commit_pop(is_interp1);
                v
            }
            0x1C => {
                // POP_FULL: compute FULL result, then update both accumulators once.
                let v = self.compute_full(is_interp1);
                self.commit_pop(is_interp1);
                v
            }
            0x20 => self.compute_lane(0, is_interp1),
            0x24 => self.compute_lane(1, is_interp1),
            0x28 => self.compute_full(is_interp1),
            0x2C => {
                let mode = if is_interp1 { CTRL_CLAMP } else { CTRL_BLEND };
                (self.ctrl_lane[0] & (LANE_CONFIG | mode)) | self.overflow_flags()
            }
            0x30 => self.ctrl_lane[1] & LANE_CONFIG,
            0x34 => self.shifted_lane(0),
            0x38 => self.shifted_lane(1),
            _ => 0,
        }
    }

    /// 32-bit write at `offset`. `alias` is one of 0..=3 (see
    /// [`super::super::peripherals::apply_alias_rmw`]). SIO is in the
    /// 0xD bus region with no APB alias, so callers pass `alias = 0`;
    /// the parameter is preserved for symmetry with other peripherals.
    pub fn write(&mut self, offset: u32, value: u32, alias: u32) {
        match offset & 0x3F {
            0x00 => apply_alias_rmw(&mut self.accum[0], value, alias),
            0x04 => apply_alias_rmw(&mut self.accum[1], value, alias),
            0x08 => apply_alias_rmw(&mut self.base[0], value, alias),
            0x0C => apply_alias_rmw(&mut self.base[1], value, alias),
            0x10 => apply_alias_rmw(&mut self.base[2], value, alias),
            // POP_LANE*, POP_FULL, PEEK_LANE*, PEEK_FULL: writes ignored.
            0x14 | 0x18 | 0x1C | 0x20 | 0x24 | 0x28 => {}
            0x2C | 0x30 => {
                let lane = usize::from(offset & 0x3f == 0x30);
                let mask = if lane == 0 {
                    LANE_CONFIG | CTRL_BLEND | CTRL_CLAMP
                } else {
                    LANE_CONFIG
                };
                apply_alias_rmw(&mut self.ctrl_lane[lane], value & mask, alias);
            }
            0x34 | 0x38 => {
                // A2 adds the entire bus word, including bits 31:24.
                let lane = usize::from(offset & 0x3f == 0x38);
                self.accum[lane] = self.accum[lane].wrapping_add(value);
            }
            0x3C => {
                for lane in 0..2 {
                    let half = (value >> (16 * lane)) as u16;
                    self.base[lane] = if self.ctrl_lane[lane] & CTRL_SIGNED == 0 {
                        u32::from(half)
                    } else {
                        i32::from(half as i16) as u32
                    };
                }
            }
            _ => {}
        }
    }

    // --- Internals ---

    /// True when INTERP0 BLEND mode is active (bit 21 of CTRL_LANE0).
    #[inline]
    fn is_blend(&self, is_interp1: bool) -> bool {
        !is_interp1 && (self.ctrl_lane[0] & CTRL_BLEND) != 0
    }

    fn commit_pop(&mut self, is_interp1: bool) {
        // Measured A2 feedback includes FORCE_MSB, even through CROSS_RESULT.
        let r0 = self.compute_lane(0, is_interp1);
        let r1 = self.compute_lane(1, is_interp1);
        self.accum[0] = if self.ctrl_lane[0] & CTRL_CROSS_RESULT != 0 {
            r1
        } else {
            r0
        };
        self.accum[1] = if self.ctrl_lane[1] & CTRL_CROSS_RESULT != 0 {
            r0
        } else {
            r1
        };
    }

    /// Which value feeds into the shift/mask pipeline for `lane`.
    ///
    /// Default is `ACCUM<lane>`; `CROSS_INPUT=1` swaps to the other
    /// lane's accumulator.
    fn lane_raw_input(&self, lane: usize) -> u32 {
        let ctrl = self.ctrl_lane[lane];
        if ctrl & CTRL_CROSS_INPUT != 0 {
            self.accum[1 - lane]
        } else {
            self.accum[lane]
        }
    }

    fn rotated(&self, lane: usize) -> u32 {
        let shift = (self.ctrl_lane[lane] >> CTRL_SHIFT_SHIFT) & CTRL_SHIFT_MASK;
        self.lane_raw_input(lane).rotate_right(shift)
    }

    fn high_mask(&self, lane: usize) -> u32 {
        let msb = (self.ctrl_lane[lane] >> CTRL_MASK_MSB_SHIFT) & CTRL_MASK_MSB_MASK;
        u32::MAX >> (31 - msb)
    }

    fn overflow_flags(&self) -> u32 {
        // RP2350-E1 counts low bits rotated above MASK_MSB as overflow.
        let overflow = |lane| self.rotated(lane) & !self.high_mask(lane) != 0;
        match (overflow(0), overflow(1)) {
            (false, false) => 0,
            (true, false) => CTRL_OVERF | CTRL_OVERF0,
            (false, true) => CTRL_OVERF | CTRL_OVERF1,
            (true, true) => CTRL_OVERF | CTRL_OVERF0 | CTRL_OVERF1,
        }
    }

    fn shifted_lane(&self, lane: usize) -> u32 {
        let ctrl = self.ctrl_lane[lane];
        let lsb = (ctrl >> CTRL_MASK_LSB_SHIFT) & CTRL_MASK_LSB_MASK;
        let high = self.high_mask(lane);
        let value = self.rotated(lane) & high & (u32::MAX << lsb);
        if ctrl & CTRL_SIGNED != 0 && value > high >> 1 {
            value | !high
        } else {
            value
        }
    }

    /// FORCE_MSB applies to lane results and A2 feedback. FULL stays unmodified.
    fn apply_force_msb(&self, lane: usize, v: u32) -> u32 {
        let ctrl = self.ctrl_lane[lane];
        let force = (ctrl >> CTRL_FORCE_MSB_SHIFT) & CTRL_FORCE_MSB_MASK;
        v | (force << 28)
    }

    /// Internal 32-bit lane result before FORCE_MSB.
    fn compute_lane_internal(&self, lane: usize, is_interp1: bool) -> u32 {
        if self.is_blend(is_interp1) {
            let sm1 = self.shifted_lane(1);
            let alpha = sm1 & 0xFF;
            if lane == 0 {
                return alpha;
            }
            return self.blend_result(alpha);
        }

        let raw = self.lane_raw_input(lane);
        let sm = self.shifted_lane(lane);

        // CLAMP on INTERP1 lane 0: clamp shifted+masked ACCUM0 to [BASE0, BASE1].
        if is_interp1 && lane == 0 && (self.ctrl_lane[0] & CTRL_CLAMP) != 0 {
            let lo = self.base[0];
            let hi = self.base[1];
            let signed = (self.ctrl_lane[0] & CTRL_SIGNED) != 0;
            return if signed {
                let vi = sm as i32;
                if vi < lo as i32 {
                    lo
                } else if vi > hi as i32 {
                    hi
                } else {
                    sm
                }
            } else if sm < lo {
                lo
            } else if sm > hi {
                hi
            } else {
                sm
            };
        }

        let contrib = if self.ctrl_lane[lane] & CTRL_ADD_RAW != 0 {
            raw
        } else {
            sm
        };
        self.base[lane].wrapping_add(contrib)
    }

    /// Bus-visible lane result (applies FORCE_MSB into bits [29:28]).
    fn compute_lane(&self, lane: usize, is_interp1: bool) -> u32 {
        let v = self.compute_lane_internal(lane, is_interp1);
        self.apply_force_msb(lane, v)
    }

    /// FULL result (PEEK_FULL / POP_FULL): BASE2 + sm0 + sm1, or BASE2 + sm0 in BLEND mode.
    /// ADD_RAW does not affect FULL (RP2350 §3.1.10).
    fn compute_full(&self, is_interp1: bool) -> u32 {
        let sm0 = self.shifted_lane(0);
        if self.is_blend(is_interp1) {
            self.base[2].wrapping_add(sm0)
        } else {
            let sm1 = self.shifted_lane(1);
            self.base[2].wrapping_add(sm0).wrapping_add(sm1)
        }
    }

    /// INTERP0 BLEND result (LANE1): BASE0 + (((BASE1 - BASE0) * alpha) >> 8),
    /// where alpha is the 8 LSBs of lane 1 shift+mask (0..=255).
    /// CTRL_LANE1.SIGNED selects signed vs unsigned BASE0/BASE1 interpolation.
    fn blend_result(&self, alpha: u32) -> u32 {
        let a = alpha as i64;
        if (self.ctrl_lane[1] & CTRL_SIGNED) != 0 {
            let b0 = self.base[0] as i32 as i64;
            let b1 = self.base[1] as i32 as i64;
            (b0 + (((b1 - b0) * a) >> 8)) as i32 as u32
        } else {
            let b0 = self.base[0] as i64;
            let b1 = self.base[1] as i64;
            (b0 + (((b1 - b0) * a) >> 8)) as u32
        }
    }
}

impl Default for Interp {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // --- Reset-state + storage round-trip ---

    #[test]
    fn reset_state_is_zero() {
        let mut interp = Interp::new();
        assert_eq!(interp.accum, [0, 0]);
        assert_eq!(interp.base, [0, 0, 0]);
        assert_eq!(interp.ctrl_lane, [0, 0]);
        // PEEK reads on a freshly-constructed interp return 0.
        assert_eq!(interp.read(0x20, false), 0);
        assert_eq!(interp.read(0x24, false), 0);
        assert_eq!(interp.read(0x28, false), 0);
    }

    #[test]
    fn accum_base_ctrl_round_trip() {
        let mut interp = Interp::new();
        interp.write(0x00, 0xDEAD_BEEF, 0);
        interp.write(0x04, 0xCAFE_BABE, 0);
        interp.write(0x08, 0x1111_1111, 0);
        interp.write(0x0C, 0x2222_2222, 0);
        interp.write(0x10, 0x3333_3333, 0);
        interp.write(0x2C, 0x000F_FFFF, 0); // CTRL_LANE0 — CTRL bits only
        interp.write(0x30, 0x0000_FFFF, 0); // CTRL_LANE1
        assert_eq!(interp.read(0x00, false), 0xDEAD_BEEF);
        assert_eq!(interp.read(0x04, false), 0xCAFE_BABE);
        assert_eq!(interp.read(0x08, false), 0x1111_1111);
        assert_eq!(interp.read(0x0C, false), 0x2222_2222);
        assert_eq!(interp.read(0x10, false), 0x3333_3333);
        assert_eq!(interp.read(0x2C, false), 0x000F_FFFF);
        assert_eq!(interp.read(0x30, false), 0x0000_FFFF);
    }

    #[test]
    fn add_register_returns_the_lane_and_accepts_a_full_word_on_a2() {
        let mut interp = Interp::new();
        for (lane, offset) in [(0, 0x34), (1, 0x38)] {
            interp.accum[lane] = 0x0100_0000;
            interp.ctrl_lane[lane] = 31 << 10;
            interp.write(offset, 0xfe80_0001, 0);
            assert_eq!(interp.read(offset, false), 0xff80_0001);
            interp.write(offset, u32::MAX, 0);
            assert_eq!(interp.accum[lane], 0xff80_0000);
            interp.accum[lane] = 0x810;
            interp.base[lane] = 10;
            interp.ctrl_lane[lane] = 0x1c64 | CTRL_SIGNED | CTRL_ADD_RAW;
            assert_eq!(interp.read(offset, false), 0xffff_ff80);
        }
    }

    #[test]
    fn packed_bases_use_the_signed_bit_of_each_lane() {
        for signs in 0..4 {
            let mut interp = Interp::new();
            interp.write(0x2c, (signs & 1) << 15, 0);
            interp.write(0x30, (signs & 2) << 14, 0);
            interp.write(0x3c, 0xfffe_8001, 0);
            assert_eq!(
                interp.base[0],
                if signs & 1 == 0 { 0x8001 } else { 0xffff_8001 }
            );
            assert_eq!(
                interp.base[1],
                if signs & 2 == 0 { 0xfffe } else { 0xffff_fffe }
            );
            assert_eq!(interp.read(0x3c, false), 0);
        }
    }

    // --- Eight named test vectors from HLD §5.B.4 ---

    /// Test 1: Right-rotate SHIFT + MASK (RP2350 §3.1.10).
    #[test]
    fn test1_shift_only() {
        let mut interp = Interp::new();
        interp.accum[0] = 0x1234_5678;
        // CTRL_LANE0: SHIFT=4, MASK_LSB=0, MASK_MSB=31 (full right-rotate by 4)
        let ctrl = 4u32 | (31 << 10);
        interp.write(0x2C, ctrl, 0);
        assert_eq!(interp.read(0x14, false), 0x8123_4567);
    }

    /// Test 2: SHIFT + MASK. ACCUM0 = 0xAAAA_AAAA, SHIFT=4, MASK=[0..=7]
    /// -> POP_LANE0 = 0xAA.
    #[test]
    fn test2_shift_and_mask() {
        let mut interp = Interp::new();
        interp.accum[0] = 0xAAAA_AAAA;
        let ctrl = 4u32 | (7 << 10);
        interp.write(0x2C, ctrl, 0);
        assert_eq!(interp.read(0x14, false), 0xAA);
    }

    /// Test 3: SIGNED sign-extension. ACCUM0 = 0x0000_0080, MASK_MSB=7,
    /// SIGNED=1 -> POP_LANE0 = 0xFFFF_FF80.
    #[test]
    fn test3_signed_sign_extension() {
        let mut interp = Interp::new();
        interp.accum[0] = 0x0000_0080;
        // SHIFT=0, MASK_LSB=0, MASK_MSB=7, SIGNED=1.
        let ctrl = (7 << 10) | (1 << 15);
        interp.write(0x2C, ctrl, 0);
        assert_eq!(interp.read(0x14, false), 0xFFFF_FF80);
    }

    /// Test 4: CROSS_INPUT. Lane 1 raw input = ACCUM0, not ACCUM1.
    #[test]
    fn test4_cross_input() {
        let mut interp = Interp::new();
        interp.accum[0] = 0x1234_5678;
        interp.accum[1] = 0xDEAD_BEEF; // should be ignored by lane 1
        // CTRL_LANE1: CROSS_INPUT=1, SHIFT=0, MASK_LSB=0, MASK_MSB=31
        let ctrl = (31 << 10) | (1 << 16);
        interp.write(0x30, ctrl, 0);
        // PEEK_LANE1 should read from ACCUM0.
        assert_eq!(interp.read(0x24, false), 0x1234_5678);
    }

    /// Test 5: ADD_RAW bypasses shift+mask on LANE0 result and POP writeback,
    /// while FULL still uses shift+mask (RP2350 §3.1.10).
    #[test]
    fn test5_add_raw_on_pop() {
        let mut interp = Interp::new();
        interp.accum[0] = 0x0000_0100;
        interp.base[0] = 0x0000_0010;
        interp.base[2] = 0x2000_0000;
        // SHIFT=4, MASK_LSB=0, MASK_MSB=7, ADD_RAW=1.
        let ctrl = 4u32 | (7 << 10) | (1 << 18);
        interp.write(0x2C, ctrl, 0);
        // PEEK_FULL ignores ADD_RAW: BASE2 + ((0x100 >> 4) & 0xff) = 0x2000_0010.
        assert_eq!(interp.read(0x28, false), 0x2000_0010);
        // POP_LANE0 uses ADD_RAW: BASE0 + ACCUM0 = 0x110 and writes ACCUM0 = 0x110.
        let popped = interp.read(0x14, false);
        assert_eq!(popped, 0x0000_0110);
        assert_eq!(interp.accum[0], 0x0000_0110);
    }

    /// Test 6: INTERP0 BLEND (CTRL_LANE0 bit 21). BASE0=100, BASE1=200,
    /// lane 1 shift+mask = 128 (0.5 in 1/256ths) -> PEEK_LANE1 = 150,
    /// PEEK_LANE0 = 128, PEEK_FULL = BASE2 + lane0_sm.
    #[test]
    fn test6_interp0_blend() {
        let mut interp = Interp::new();
        interp.base[0] = 100;
        interp.base[1] = 200;
        interp.base[2] = 0x1000;
        interp.accum[0] = 0x23;
        interp.accum[1] = 128; // alpha = 128/256 = 0.5
        // CTRL_LANE0: BLEND=1 (bit 21), MASK=[0..=7].
        interp.write(0x2C, (7 << 10) | CTRL_BLEND, 0);
        // CTRL_LANE1: MASK=[0..=7].
        interp.write(0x30, 7 << 10, 0);
        assert_eq!(interp.read(0x20, false), 128);
        assert_eq!(interp.read(0x24, false), 150);
        assert_eq!(interp.read(0x28, false), 0x1023);
    }

    /// Test 7: INTERP1 CLAMP. BASE0=100, BASE1=200, ACCUM0=50 -> PEEK_LANE0
    /// clamped to 100 (lower limit); ACCUM0=250 -> clamped to 200 (upper);
    /// ACCUM0=150 passes through unchanged. CLAMP bypasses the BASE0 add
    /// on lane 0 — BASE0 is repurposed as the clamp lower limit (see the
    /// ambiguity note in `compute_lane`).
    #[test]
    fn test7_interp1_clamp() {
        let mut interp = Interp::new();
        interp.base[0] = 100;
        interp.base[1] = 200;
        // CTRL_LANE0: CLAMP=1 (bit 22), MASK_LSB=0, MASK_MSB=31.
        interp.write(0x2C, (31u32 << 10) | (1 << 22), 0);
        // ACCUM0 = 50 -> clamped up to 100.
        interp.accum[0] = 50;
        assert_eq!(interp.read(0x20, true), 100);
        // ACCUM0 = 250 -> clamped down to 200.
        interp.accum[0] = 250;
        assert_eq!(interp.read(0x20, true), 200);
        // ACCUM0 = 150 -> inside range, passes through.
        interp.accum[0] = 150;
        assert_eq!(interp.read(0x20, true), 150);
    }

    /// Test 8: CROSS_RESULT feeds the opposite lane's result into this lane's
    /// accumulator on POP (RP2350 §3.1.10).
    #[test]
    fn test8_cross_result() {
        let mut interp = Interp::new();
        interp.accum[0] = 0xAAAA;
        interp.accum[1] = 0xBBBB;
        interp.base[0] = 1;
        interp.base[1] = 2;
        // CTRL_LANE0: CROSS_RESULT=1 (bit 17), MASK=[0..=31].
        interp.write(0x2C, (31u32 << 10) | CTRL_CROSS_RESULT, 0);
        // CTRL_LANE1: MASK=[0..=31].
        interp.write(0x30, 31u32 << 10, 0);
        // PEEK_LANE0 still returns lane 0's own result; POP writes lane 1's result into ACCUM0.
        assert_eq!(interp.read(0x20, false), 0xAAAB);
        let _ = interp.read(0x14, false);
        assert_eq!(interp.accum[0], 0xBBBD);
        assert_eq!(interp.accum[1], 0xBBBD);
    }

    // --- POP vs PEEK side-effect distinction ---

    #[test]
    fn peek_is_pure() {
        let mut interp = Interp::new();
        interp.accum[0] = 0x1234;
        interp.accum[1] = 0x5678;
        interp.base[0] = 1;
        interp.base[1] = 2;
        // Default CTRL (all zero) => SHIFT=0, MASK=[0..=0] -> masked to 1 bit.
        let a0_before = interp.accum[0];
        let a1_before = interp.accum[1];
        let _ = interp.read(0x20, false);
        let _ = interp.read(0x24, false);
        let _ = interp.read(0x28, false);
        assert_eq!(interp.accum[0], a0_before);
        assert_eq!(interp.accum[1], a1_before);
    }

    #[test]
    fn pop_updates_accum() {
        let mut interp = Interp::new();
        interp.accum[0] = 0x10;
        interp.accum[1] = 0x20;
        interp.base[0] = 1;
        interp.base[1] = 2;
        // CTRL with MASK=[0..=31] so arithmetic is predictable.
        interp.write(0x2C, 31u32 << 10, 0);
        interp.write(0x30, 31u32 << 10, 0);
        // POP_LANE0: new ACCUM0 = BASE0 + shifted+masked lane 0 input
        //          = 1 + 0x10 = 0x11; new ACCUM1 = 2 + 0x20 = 0x22.
        interp.read(0x14, false);
        assert_eq!(interp.accum[0], 0x11);
        assert_eq!(interp.accum[1], 0x22);
    }

    #[test]
    fn overflow_tracks_the_rotated_input_without_a_pop() {
        let mut interp = Interp::new();
        for sign in [0, CTRL_SIGNED] {
            for (input, flags) in [
                (1, 0x0280_0000),
                (0x20, 0),
                (0x810, 0),
                (0x818, 0x0280_0000),
            ] {
                interp.accum = [input, 0];
                let config = sign | 0x1c64;
                interp.write(0x2c, config | 0x0380_0000, 0);
                assert_eq!(interp.read(0x2c, false), config | flags);
                interp.write(0x2c, config | CTRL_CROSS_INPUT, 0);
                assert_eq!(interp.read(0x2c, false), config | CTRL_CROSS_INPUT);
            }
        }
        interp.write(0x2c, 0x1c64, 0);
        interp.accum = [0, 8];
        assert_eq!(interp.read(0x2c, false), 0x0300_1c64);
        interp.accum = [1, 8];
        assert_eq!(interp.read(0x2c, false), 0x0380_1c64);
        interp.accum = [0, 0];
        assert_eq!(interp.read(0x2c, false), 0x1c64);
    }

    #[test]
    fn forced_bits_reach_the_accumulators_but_not_the_full_sum_on_a2() {
        let mut interp = Interp::new();
        interp.accum = [0x1001, 0x285];
        interp.base = [0x50, 0x90, 0];
        interp.write(0x2c, (31 << 10) | CTRL_CROSS_RESULT | (1 << 19), 0);
        interp.write(0x30, (31 << 10) | (2 << 19), 0);
        assert_eq!(interp.read(0x20, false), 0x1000_1051);
        assert_eq!(interp.read(0x1c, false), 0x1286);
        assert_eq!(interp.accum, [0x2000_0315; 2]);
    }

    #[test]
    fn force_msb_ors_bits_29_and_28() {
        let mut interp = Interp::new();
        interp.accum[0] = 0x0000_0000;
        interp.base[0] = 0x0000_1234;
        // CTRL_LANE0: SHIFT=0, MASK=[0..=31], FORCE_MSB=0b11 (bits 20:19).
        let ctrl = (31u32 << 10) | (0b11 << CTRL_FORCE_MSB_SHIFT);
        interp.write(0x2C, ctrl, 0);
        assert_eq!(interp.read(0x20, false), 0x3000_1234);
    }

    /// FORCE_MSB=0b01 ORs bit 28 on bus reads.
    #[test]
    fn force_msb_value_one_sets_bit_28_only() {
        let mut interp = Interp::new();
        interp.base[0] = 0;
        interp.accum[0] = 0;
        let ctrl = (31u32 << 10) | (0b01 << CTRL_FORCE_MSB_SHIFT);
        interp.write(0x2C, ctrl, 0);
        assert_eq!(interp.read(0x20, false), 0x1000_0000);
    }

    /// CROSS_RESULT on lane 1 feeds lane 0's result into ACCUM1 on POP.
    #[test]
    fn cross_result_lane1_uses_lane0_arithmetic() {
        let mut interp = Interp::new();
        interp.accum[0] = 0xAA;
        interp.accum[1] = 0xBB;
        interp.base[0] = 1;
        interp.base[1] = 0;
        interp.write(0x2C, 31u32 << 10, 0);
        interp.write(0x30, (31u32 << 10) | CTRL_CROSS_RESULT, 0);
        let _ = interp.read(0x18, false);
        assert_eq!(interp.accum[1], 0xAB);
    }

    /// `shift_and_mask` with `mask_msb < mask_lsb` produces zero result
    /// (the empty-mask early arm in the mask construction).
    #[test]
    fn shift_and_mask_empty_when_msb_below_lsb() {
        let mut interp = Interp::new();
        interp.accum[0] = 0xFFFF_FFFF;
        interp.base[0] = 0;
        // MASK_LSB=10, MASK_MSB=5 → empty mask → masked = 0.
        let ctrl = (10u32 << CTRL_MASK_LSB_SHIFT) | (5u32 << CTRL_MASK_MSB_SHIFT);
        interp.write(0x2C, ctrl, 0);
        assert_eq!(interp.read(0x20, false), 0, "empty mask yields 0");
    }

    /// `shift_and_mask` with `mask_msb == 31` takes the
    /// `(!0u32) << mask_lsb` branch (avoiding `1u32 << 32` UB). Covered
    /// implicitly by test1/test4 but pinned down explicitly here so the
    /// boundary is named.
    #[test]
    fn shift_and_mask_msb_31_uses_overflow_safe_path() {
        let mut interp = Interp::new();
        interp.accum[0] = 0xFFFF_FFFF;
        // MASK_LSB=4, MASK_MSB=31 → mask = !0 << 4 = 0xFFFF_FFF0.
        let ctrl = (4u32 << CTRL_MASK_LSB_SHIFT) | (31u32 << CTRL_MASK_MSB_SHIFT);
        interp.write(0x2C, ctrl, 0);
        // BASE0=0, so result = 0xFFFF_FFFF & 0xFFFF_FFF0 = 0xFFFF_FFF0.
        assert_eq!(interp.read(0x20, false), 0xFFFF_FFF0);
    }

    /// BASE register direct write/read at offset 0x10 (BASE2).
    /// Round-tripped by `accum_base_ctrl_round_trip` already; this
    /// drives BASE2 in isolation so the test names the per-base
    /// independence.
    #[test]
    fn base2_independent_from_base0_base1() {
        let mut interp = Interp::new();
        interp.write(0x08, 0x1111, 0);
        interp.write(0x0C, 0x2222, 0);
        interp.write(0x10, 0xBEEF, 0);
        assert_eq!(interp.read(0x10, false), 0xBEEF);
        // BASE_1AND0 splits halves into BASE0/BASE1 only — must NOT
        // touch BASE2.
        interp.write(0x3C, 0xAAAA_BBBB, 0);
        assert_eq!(
            interp.read(0x10, false),
            0xBEEF,
            "BASE2 untouched by BASE_1AND0"
        );
    }

    /// PEEK on POP_FULL (offset 0x28) with BLEND off must OR lane
    /// results (no side effect). Covers the non-BLEND arm of the
    /// PEEK_FULL dispatcher.
    #[test]
    fn peek_full_without_blend_ors_lane_results() {
        let mut interp = Interp::new();
        interp.accum[0] = 0x0000_00F0;
        interp.accum[1] = 0x0000_0F00;
        interp.base[0] = 0;
        interp.base[1] = 0;
        // Both CTRL with MASK=[0..=31].
        interp.write(0x2C, 31u32 << 10, 0);
        interp.write(0x30, 31u32 << 10, 0);
        // PEEK_FULL = lane0 | lane1 = 0xF0 | 0xF00 = 0xFF0.
        assert_eq!(interp.read(0x28, false), 0xFF0);
    }

    /// POP_FULL computes BASE2 + sm0 + sm1 and advances ACCUM0/ACCUM1 exactly once
    /// (RP2350 §3.1.10 affine texture mapping pattern with ADD_RAW=1).
    #[test]
    fn pop_full_affine_texture_single_step_with_base2() {
        let mut interp = Interp::new();
        // 8-bit u: (u >> 12) & 0xff, ADD_RAW=1
        interp.write(0x2C, 0x0004_1C0C, 0);
        // v row: ((v >> 12) & 0xff) << 11 via shift=1, mask=11..18, ADD_RAW=1
        interp.write(0x30, 0x0004_4961, 0);
        interp.write(0x00, 3u32 << 12, 0); // u = 3.0
        interp.write(0x04, 5u32 << 12, 0); // v = 5.0
        interp.write(0x08, 1u32 << 12, 0); // du = +1.0
        interp.write(0x0C, 2u32 << 12, 0); // dv = +2.0
        interp.write(0x10, 0x1100_0040, 0); // BASE2 (unaligned base address)

        // First POP_FULL: BASE2 + (5 << 11) + 3, then u=4.0, v=7.0 (single step!)
        assert_eq!(interp.read(0x1C, false), 0x1100_0040 + (5 << 11) + 3);
        assert_eq!(interp.accum[0], 4u32 << 12);
        assert_eq!(interp.accum[1], 7u32 << 12);

        // Second POP_FULL: BASE2 + (7 << 11) + 4, then u=5.0, v=9.0
        assert_eq!(interp.read(0x1C, false), 0x1100_0040 + (7 << 11) + 4);
        assert_eq!(interp.accum[0], 5u32 << 12);
        assert_eq!(interp.accum[1], 9u32 << 12);
    }

    /// POP_FULL with INTERP0 BLEND active returns BASE2 + lane0_sm and pops once.
    #[test]
    fn pop_full_with_blend_takes_blend_branch() {
        let mut interp = Interp::new();
        interp.base[2] = 0x2000;
        interp.accum[0] = 0x15;
        interp.accum[1] = 0x80;
        interp.write(0x2C, (7u32 << 10) | CTRL_BLEND, 0);
        interp.write(0x30, 7u32 << 10, 0);
        assert_eq!(interp.read(0x1C, false), 0x2015);
    }

    /// CROSS_INPUT on lane 0 (test4 covers lane 1 only). Lane 0's raw
    /// input must come from ACCUM1 when CROSS_INPUT is set.
    #[test]
    fn cross_input_lane0_pulls_from_accum1() {
        let mut interp = Interp::new();
        interp.accum[0] = 0xDEAD;
        interp.accum[1] = 0xBEEF;
        // CTRL_LANE0: SHIFT=0, MASK=[0..=31], CROSS_INPUT=1.
        interp.write(0x2C, (31u32 << 10) | CTRL_CROSS_INPUT, 0);
        assert_eq!(
            interp.read(0x20, false),
            0xBEEF,
            "lane 0 pulls ACCUM1 under CROSS_INPUT"
        );
    }

    /// `compute_lane` with `is_interp1=true` and CLAMP off: the CLAMP
    /// branch's outer conditional `is_interp1 && lane == 0 && CLAMP` is
    /// evaluated false (no clamp), and lane 0 falls through to the
    /// BASE+sm path. Pairs with test7 (CLAMP on) to cover both arms.
    #[test]
    fn interp1_compute_without_clamp_takes_base_plus_sm_path() {
        let mut interp = Interp::new();
        interp.accum[0] = 50;
        interp.base[0] = 7;
        // No CLAMP set; MASK=[0..=31].
        interp.write(0x2C, 31u32 << 10, 0);
        assert_eq!(interp.read(0x20, true), 50 + 7, "BASE0 + ACCUM0");
    }

    #[test]
    fn only_interp0_has_blend_and_only_interp1_has_clamp() {
        let mut interp = Interp::new();
        interp.write(0x2c, u32::MAX, 0);
        interp.write(0x30, u32::MAX, 0);
        assert_eq!(interp.read(0x2c, false), 0x003f_ffff);
        assert_eq!(interp.read(0x2c, true), 0x005f_ffff);
        assert_eq!(interp.read(0x30, false), 0x001f_ffff);
    }

    #[test]
    fn reserved_offsets_read_zero() {
        let mut interp = Interp::new();
        // 0x40 and beyond are masked to & 0x3F; 0x40 & 0x3F = 0 → ACCUM0.
        // Pick offsets that fall through to the wildcard inside the
        // 0x00..=0x3F window: there are no holes (every step-4 offset is
        // mapped), but odd offsets like 0x01 are not aligned and read
        // the wildcard. Use `0x01` to exercise the wildcard.
        assert_eq!(interp.read(0x01, false), 0, "unaligned offset → 0");
        assert_eq!(interp.read(0x02, false), 0);
        assert_eq!(interp.read(0x03, false), 0);
    }

    /// Writes to read-only offsets (POP/PEEK at 0x14/0x18/0x1C/0x20/0x24/0x28)
    /// are ignored. Read state stays consistent.
    #[test]
    fn read_only_offsets_ignore_writes() {
        let mut interp = Interp::new();
        interp.accum[0] = 0xCAFE;
        interp.write(0x14, 0xDEAD, 0); // POP_LANE0 — ignored
        interp.write(0x18, 0xBEEF, 0); // POP_LANE1 — ignored
        interp.write(0x1C, 0x1234, 0); // POP_FULL — ignored
        interp.write(0x20, 0x5678, 0); // PEEK_LANE0 — ignored
        interp.write(0x24, 0x9ABC, 0); // PEEK_LANE1 — ignored
        interp.write(0x28, 0xDEF0, 0); // PEEK_FULL — ignored
        assert_eq!(
            interp.accum[0], 0xCAFE,
            "writes to ROs must not perturb state"
        );
    }

    /// Wildcard arm of `write` for unaligned/unmapped offsets.
    #[test]
    fn unmapped_write_offset_is_noop() {
        let mut interp = Interp::new();
        interp.accum[0] = 0x1234;
        interp.write(0x01, 0xFFFF_FFFF, 0); // unaligned → wildcard
        assert_eq!(interp.accum[0], 0x1234);
    }
}
