//! Per-core SIO TMDS encoder. RP2350 DS-4, sections 3.1.9 and 3.1.11.
use crate::peripherals::hstx::tmds;

const CLEAR_BALANCE: u32 = 1 << 28;
const PIX2_NOSHIFT: u32 = 1 << 27;
const INTERLEAVE: u32 = 1 << 23;
const CTRL_MASK: u32 = 0x0f9f_ffff;

#[derive(Default)]
pub(crate) struct Tmds {
    control: u32,
    input: u32,
    balance: [i32; 3],
}

impl Tmds {
    pub(crate) fn write(&mut self, offset: u32, value: u32) {
        match offset {
            0x1c0 => {
                self.control = value & CTRL_MASK;
                if value & CLEAR_BALANCE != 0 {
                    self.balance = [0; 3];
                }
            }
            0x1c4 => self.input = value,
            _ => {}
        }
    }

    fn encode(&self, lane: usize, data: u32, balance: &mut i32) -> u32 {
        let width = ((self.control >> (12 + 3 * lane)) & 7) + 1;
        let rotate = (self.control >> (lane * 4)) & 15;
        let aligned = (data as u16).rotate_right(rotate) as u8;
        tmds(aligned & (u8::MAX << (8 - width)), balance)
    }

    pub(crate) fn read(&mut self, offset: u32) -> u32 {
        let double = match offset {
            0x1c0 => return self.control,
            0x1c8 | 0x1cc => false,
            0x1d0..=0x1e4 => true,
            _ => return 0,
        };
        let shift = (self.control >> 24) & 7;
        let advance_twice = double && self.control & PIX2_NOSHIFT == 0;
        let mut balance = self.balance;
        let mut out = 0;
        for (lane, dc) in balance.iter_mut().enumerate() {
            let first = self.encode(lane, self.input, dc);
            if double {
                let second_input = if advance_twice {
                    self.input >> pixel_shift(shift)
                } else {
                    self.input
                };
                let second = self.encode(lane, second_input, dc);
                if lane == ((offset - 0x1d0) / 8) as usize {
                    out = first | (second << 10);
                }
            } else if self.control & INTERLEAVE == 0 {
                out |= first << (10 * lane);
            } else {
                for pair in 0..5 {
                    out |= (first >> (2 * pair) & 3) << (6 * pair + 2 * lane);
                }
            }
        }
        // A2 preserves balance on PEEK. POP advances all lanes, even on a double read.
        if offset & 4 != 0 {
            self.balance = balance;
            // The second pixel increments the shift code. Vacated high bits retain their value.
            let bits = pixel_shift(shift + u32::from(advance_twice));
            self.input = (self.input >> bits) | (self.input & !(u32::MAX >> bits));
        }
        out
    }
}

fn pixel_shift(code: u32) -> u32 {
    match code {
        1..=5 => 1 << (code - 1),
        _ => 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::PerCoreSio;
    fn ctrl(width: u32, rotations: u32) -> u32 {
        ((width - 1) * 0x49000) | rotations
    }
    fn decode(s: u32) -> u8 {
        let q = if s & 0x200 != 0 { !s } else { s } as u8;
        q ^ (q << 1) ^ if s & 0x100 == 0 { 0xfe } else { 0 }
    }
    fn deinterleave(word: u32, lane: usize) -> u32 {
        (0..10).fold(0, |out, bit| {
            out | (((word >> (6 * (bit / 2) + lane * 2 + bit % 2)) & 1) << bit)
        })
    }

    #[test]
    fn tmds_output_matches_rp2350_a2() {
        for (ctrl, expected) in [
            (
                0x0501_2000,
                [
                    0x1007_01c0,
                    0x1007_01c0,
                    0x37fe_ffbf,
                    0x1805_0140,
                    0x000e_fdc0,
                    0x000e_fdc0,
                    0x000d_fd00,
                    0x0005_01c0,
                    0x0005_01c0,
                    0x000d_fd00,
                    0x0005_033f,
                    0x0005_033f,
                    0x000d_fd00,
                ],
            ),
            (
                0x0512_4d27,
                [
                    0x27d5_c118,
                    0x27d5_c118,
                    0x198d_bdf0,
                    0x1986_41f0,
                    0x0007_c118,
                    0x000d_bd70,
                    0x0006_627d,
                    0x0007_c3e7,
                    0x0006_4170,
                    0x000d_9c82,
                    0x0007_c118,
                    0x0006_438f,
                    0x0006_627d,
                ],
            ),
            (
                0x0592_4d27,
                [
                    0x2553_dc90,
                    0x2553_dc90,
                    0x1d9d_bb0c,
                    0x15ad_7800,
                    0x0007_c118,
                    0x000d_bd70,
                    0x0006_627d,
                    0x0007_c3e7,
                    0x0006_4170,
                    0x000d_9c82,
                    0x0007_c118,
                    0x0006_438f,
                    0x0006_627d,
                ],
            ),
            (
                0x040d_b40c,
                [
                    0x1207_0205,
                    0x1207_0205,
                    0x3cf7_c3df,
                    0x160d_3d30,
                    0x000f_7e05,
                    0x0007_c1c0,
                    0x000f_3d20,
                    0x0005_8130,
                    0x0006_034f,
                    0x000f_3d60,
                    0x0005_83cf,
                    0x000d_ff4f,
                    0x000f_3d60,
                ],
            ),
            (
                0x0d12_4d27,
                [
                    0x27d5_c118,
                    0x27d5_c118,
                    0x198d_bdf0,
                    0x1986_41f0,
                    0x000f_9d18,
                    0x000e_3d70,
                    0x0002_0a7d,
                    0x0007_c1f0,
                    0x000d_bd90,
                    0x0006_6367,
                    0x0007_c1f0,
                    0x0006_4190,
                    0x000d_9d98,
                ],
            ),
        ] {
            let mut t = Tmds::default();
            for (i, offset) in [
                0x1c8, 0x1cc, 0x1cc, 0x1cc, 0x1d0, 0x1d8, 0x1e4, 0x1d0, 0x1d8, 0x1e4, 0x1d0, 0x1d8,
                0x1e4,
            ]
            .into_iter()
            .enumerate()
            {
                if i == 0 || i == 4 {
                    t.write(0x1c0, ctrl | CLEAR_BALANCE);
                    t.write(0x1c4, 0x8ad5_164f);
                }
                assert_eq!(t.read(offset), expected[i], "ctrl={ctrl:#x}, read={i}");
            }
        }
    }

    #[test]
    fn pop_double_advances_all_three_lanes_on_rp2350_a2() {
        let mut t = Tmds::default();
        for _ in 0..4 {
            assert_eq!(t.read(0x1d4), 0x000f_fd00);
        }
        assert_eq!(t.read(0x1d4), 0x0004_0100);
        assert_eq!(t.read(0x1c8), 0x3fff_ffff);
        assert_eq!(t.read(0x1d8), 0x0004_03ff);
        assert_eq!(t.read(0x1e0), 0x0004_03ff);
    }

    #[test]
    fn pop_double_uses_a_one_bit_step_for_shift_code_zero() {
        let mut t = Tmds::default();
        t.write(0x1c4, 0xfedc_ba98);
        for pair in [0x000d_fd80, 0x000f_fd00, 0x000d_fd80, 0x000f_fd00] {
            assert_eq!(t.read(0x1d4), pair);
        }
    }

    #[test]
    fn tmds_rgb555_mask_and_both_packings() {
        for mode in [0, INTERLEAVE] {
            let mut t = Tmds::default();
            t.write(0x1c0, ctrl(5, 0xd27) | mode | (5 << 24));
            for p in 0..32768 {
                t.write(0x1c4, p | ((p | 0x8000) << 16));
                for _ in 0..2 {
                    let word = t.read(0x1cc);
                    for lane in 0..3 {
                        let s = if mode == 0 {
                            word >> (lane * 10) & 1023
                        } else {
                            deinterleave(word, lane)
                        };
                        assert_eq!(decode(s), (((p >> (10 - 5 * lane)) & 31) << 3) as u8);
                    }
                }
            }
        }
    }

    #[test]
    fn tmds_double_read_selects_the_correct_lane_and_advances() {
        let mut t = Tmds::default();
        t.write(0x1c0, ctrl(4, 0x40c) | (4 << 24));
        t.write(0x1c4, 0x7654_3210);
        for (address, a, b) in [
            (0x1d0, 0, 2),
            (0x1e0, 2, 4),
            (0x1dc, 1, 3),
            (0x1d0, 4, 6),
            (0x1dc, 5, 7),
        ] {
            let encoded = t.read(address);
            assert_eq!([decode(encoded), decode(encoded >> 10)], [a << 4, b << 4]);
        }
        t.write(0x1c0, ctrl(8, 0) | (4 << 24) | PIX2_NOSHIFT);
        t.write(0x1c4, 0x7654_3210);
        for p in [0x10, 0x32, 0x54, 0x76] {
            let pair = t.read(0x1d4);
            assert_eq!([decode(pair), decode(pair >> 10)], [p, p]);
        }
        t.write(0x1c0, ctrl(8, 0) | (5 << 24));
        t.write(0x1c4, 0x12345678);
        for _ in 0..2 {
            let pair = t.read(0x1d4);
            assert_eq!([decode(pair), decode(pair >> 10)], [0x78, 0x34]);
        }
    }

    #[test]
    fn tmds_reserved_bits_and_independent_balance() {
        let mut a = PerCoreSio::default();
        let mut b = PerCoreSio::default();
        assert_eq!(a.read32(0x1c0), 0);
        a.write32(0x1c0, !0);
        assert_eq!(a.read32(0x1c0), 0x0f9f_ffff);
        assert_eq!(b.read32(0x1c0), 0);
        a.write32(0x1c0, ctrl(8, 0) | CLEAR_BALANCE);
        let first = a.read32(0x1c8);
        assert_eq!(first, 0x10040100);
        assert_eq!(a.read32(0x1c8), first);
        assert_eq!(a.read32(0x1cc), first);
        assert_eq!(a.read32(0x1c8), 0x3fff_ffff);
        assert_eq!(b.read32(0x1c8), first);
        a.write32(0x1c0, ctrl(8, 0) | CLEAR_BALANCE);
        assert_eq!(a.read32(0x1cc), first);
        a.write32(0x1c4, 0xf0);
        assert_eq!(a.read32(0x1c4), 0);
        assert_eq!(decode(a.read32(0x1d0)), 0xf0);
        assert_eq!(decode(b.read32(0x1d0)), 0);
        assert!(!PerCoreSio::owns_offset(0x1bc));
        assert!(PerCoreSio::owns_offset(0x1c8));
        assert!(PerCoreSio::owns_offset(0x1e4));
        assert!(!PerCoreSio::owns_offset(0x1e8));
    }
}
