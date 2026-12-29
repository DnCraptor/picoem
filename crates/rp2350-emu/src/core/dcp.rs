//! The DCP, coprocessor 4: steps from which the pico-sdk builds its double
//! precision and some of its single precision functions
//! (`hardware/dcp_instr.inc.S`, `dcp_canned.inc.S`).
//!
//! It holds two unpacked operands, X and Y. A calculation writes them, does
//! its steps, some of them with the core's own multiplier, normalizes and
//! rounds X, and reads it with the instruction for the kind of calculation,
//! which is what knows the exponent, the sign and the special cases.
//!
//! What the SDK's sequences and the comments of its `double_fma_dcp.S` say
//! about the formats is as there: mantissas of 1.0 to 2.0 with 62 bits of
//! fraction, the classes in bits 31 to 28 of the exponent words, `engaged`
//! in the N flag. The rest of the exponent words is the emulator's own, so
//! only a value from `REFD` may go to `WEFD`. Denormals count as zero.

use super::{CoreBus, CortexM33, Fault};

const NEGATIVE: u32 = 1 << 31;
const ZERO: u32 = 1 << 30;
const INF: u32 = 1 << 29;
const NAN: u32 = 1 << 28;
const CLASS: u32 = NEGATIVE | ZERO | INF | NAN;

/// The rest of an exponent word: the exponent, 13 bits; in X's also what
/// normalizing adds to it, 8 bits, and the sign of the sum.
const EXPONENT: u32 = 0x1FFF;
const ADJUST_SHIFT: u32 = 13;
const ADJUST: u32 = 0xFF << ADJUST_SHIFT;
const SUM_NEGATIVE: u32 = 1 << 21;

/// Less than any other one, for zeros
const ZERO_EXPONENT: i32 = -2000;

/// Fraction bits of the operands' mantissas, and of X before it is
/// normalized: a product or a sum needs two bits above the point.
const OPERAND_Q: u32 = 62;
const RESULT_Q: u32 = 60;

#[derive(Clone, Copy, Default, Debug)]
pub(crate) struct Dcp {
    xm: u64,
    ym: u64,
    xe: u32,
    ye: u32,
    /// Set by a write, cleared by the read of the result: an interrupt
    /// handler that wants the DCP has to save it.
    engaged: bool,
}

/// How the result is read.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Add,
    Sub,
    Mul,
    Div,
    Sqrt,
    Convert,
}

/// Shifts right, with what falls out in bit 0.
fn shift_sticky(v: u64, by: u32) -> u64 {
    match by {
        0 => v,
        1..=63 => v >> by | (v << (64 - by) != 0) as u64,
        _ => (v != 0) as u64,
    }
}

fn shift_nearest_even(v: u64, by: u32) -> u64 {
    let down = v >> by;
    let (rest, half) = (v & ((1 << by) - 1), 1 << by >> 1);
    down + (rest > half || (rest == half && rest != 0 && down & 1 != 0)) as u64
}

fn signed_exponent(word: u32) -> i32 {
    ((word & EXPONENT) << 19) as i32 >> 19
}

/// (mantissa, exponent word) of a floating point number with `bits` of
/// fraction, its exponent field `field` of which all ones is `special`.
fn unpack(negative: bool, field: i32, special: i32, fraction: u64, bits: u32) -> (u64, u32) {
    let sign = if negative { NEGATIVE } else { 0 };
    let one = 1u64 << OPERAND_Q;
    let word = |class: u32, exponent: i32| sign | class | exponent as u32 & EXPONENT;
    if field == 0 {
        (0, word(ZERO, ZERO_EXPONENT))
    } else if field == special {
        (
            one,
            word(if fraction == 0 { INF } else { NAN }, special / 2 + 1),
        )
    } else {
        (
            one | fraction << (OPERAND_Q - bits),
            word(0, field - special / 2),
        )
    }
}

fn unpack_double(lo: u32, hi: u32) -> (u64, u32) {
    let fraction = ((hi & 0xF_FFFF) as u64) << 32 | lo as u64;
    unpack(
        hi >> 31 != 0,
        (hi >> 20 & 0x7FF) as i32,
        0x7FF,
        fraction,
        52,
    )
}

fn unpack_float(v: u32) -> (u64, u32) {
    unpack(
        v >> 31 != 0,
        (v >> 23 & 0xFF) as i32,
        0xFF,
        (v & 0x7F_FFFF) as u64,
        23,
    )
}

/// 2^31 / y or 2^31 / sqrt(x) from the upper 10 bits of the mantissa, for the
/// core to refine. Always below 2^31: it is used as a signed number.
fn estimate(mantissa: f64, power: f64) -> u32 {
    (2f64.powi(31) * mantissa.powf(power)) as u32
}

impl Dcp {
    fn set_x(&mut self, (m, e): (u64, u32)) {
        (self.xm, self.xe) = (m, e);
    }

    fn set_y(&mut self, (m, e): (u64, u32)) {
        (self.ym, self.ye) = (m, e);
    }

    fn set_integer(&mut self, negative: bool, magnitude: u32) {
        self.set_y((0, ZERO | ZERO_EXPONENT as u32 & EXPONENT));
        if magnitude == 0 {
            return self.set_x((0, self.ye));
        }
        let top = 31 - magnitude.leading_zeros();
        self.set_x((
            (magnitude as u64) << (OPERAND_Q - top),
            if negative { NEGATIVE } else { 0 } | top,
        ));
    }

    fn write(&mut self, op: u16, crm: u16, lo: u32, hi: u32) -> bool {
        let v = (hi as u64) << 32 | lo as u64;
        match (op, crm) {
            (0, 0) => self.xm = v,                       // WXMD
            (0, 1) => self.ym = v,                       // WYMD
            (0, 2) => (self.xe, self.ye) = (lo, hi),     // WEFD
            (1, 0) => self.set_x(unpack_double(lo, hi)), // WXUP
            (1, 1) => self.set_y(unpack_double(lo, hi)), // WYUP
            (1, 2) => {
                // WXYU
                self.set_x(unpack_float(lo));
                self.set_y(unpack_float(hi));
            }
            (2, 0) => self.xm = (v != 0) as u64,   // WXMS
            (3, 0) => self.xm = self.xm & 1 | v,   // WXMO
            (4, 0) => self.xm = v << 3,            // WXDD: 57 bits of fraction
            (5, 0) | (10, 0) => self.xm = v,       // WXDQ, WXFM: 60
            (6, 0) => self.set_integer(false, lo), // WXUC
            (7, 0) => self.set_integer(lo >> 31 != 0, (lo as i32).unsigned_abs()), // WXIC
            (8, 0) | (9, 2) => {
                // WXDC, WXFC
                self.set_x(if op == 8 {
                    unpack_double(lo, hi)
                } else {
                    unpack_float(lo)
                });
                self.set_y((0, ZERO | ZERO_EXPONENT as u32 & EXPONENT));
            }
            (11, 0) | (12, 0) => self.xm = shift_sticky(v, 1), // WXFD, WXFQ: 61
            _ => return false,
        }
        self.engaged = true;
        true
    }

    /// CDP: opc1, CRm, opc2.
    fn step(&mut self, op: u16, crm: u16, op2: u16) -> bool {
        match (op, crm, op2) {
            (0, 0, 0) => *self = Self::default(), // INIT
            (0, 1, 0) => {
                // ADD0: both to the larger exponent
                let (x, y) = (signed_exponent(self.xe), signed_exponent(self.ye));
                let top = x.max(y);
                let shift = |e: i32| (top - e) as u32 + OPERAND_Q - RESULT_Q;
                self.xm = shift_sticky(self.xm, shift(x));
                self.ym = shift_sticky(self.ym, shift(y));
            }
            (1, 1, 0 | 1) => {
                // ADD1, SUB1
                let (x, y) = (self.xe & NEGATIVE, self.ye & NEGATIVE ^ (op2 as u32) << 31);
                let sign = if x == y || self.xm >= self.ym { x } else { y };
                self.xm = if x == y {
                    self.xm.wrapping_add(self.ym)
                } else {
                    self.xm.abs_diff(self.ym)
                };
                self.xe = self.xe & !SUM_NEGATIVE | if sign != 0 { SUM_NEGATIVE } else { 0 };
            }
            // SQR0: an even exponent
            (2, 1, 0) => self.xm <<= signed_exponent(self.xe) & 1,
            (8, 2, 0) => self.normalize(62), // NORM
            (8, 2, 1) => self.normalize(23), // NRDF
            (8, 0, 1) => self.normalize(52), // NRDD
            (8, 0, 2 | 3) => {
                // NTDC, NRDC: the magnitude as an integer
                let by = RESULT_Q as i32 - signed_exponent(self.xe).max(signed_exponent(self.ye));
                self.xm = match by {
                    ..=0 => 1 << OPERAND_Q,
                    1..=62 if op2 == 3 => shift_nearest_even(self.xm, by as u32),
                    1..=62 => self.xm >> by,
                    _ => 0,
                };
            }
            _ => return false,
        }
        true
    }

    /// X with its first one at bit 62 and rounded to `bits` of fraction.
    fn normalize(&mut self, bits: u32) {
        let mut adjust = 0;
        if self.xm != 0 {
            let top = 63 - self.xm.leading_zeros();
            adjust = top as i32 - RESULT_Q as i32;
            let m = if top > OPERAND_Q {
                shift_sticky(self.xm, 1)
            } else {
                self.xm << (OPERAND_Q - top)
            };
            let down = OPERAND_Q - bits;
            self.xm = shift_nearest_even(m, down) << down;
            if self.xm >> 63 != 0 {
                self.xm >>= 1;
                adjust += 1;
            }
        }
        self.xe = self.xe & !ADJUST | (adjust as u32) << ADJUST_SHIFT & ADJUST;
    }

    /// (class and sign, exponent) of the result.
    fn result(&self, kind: Kind) -> (u32, i32) {
        let (x, y) = (self.xe, self.ye);
        let (ex, ey) = (signed_exponent(x), signed_exponent(y));
        let either = |class| (x | y) & class != 0;
        let adjust = (x & ADJUST) << (32 - ADJUST_SHIFT - 8);
        let adjust = adjust as i32 >> 24;
        let product_sign = (x ^ y) & NEGATIVE;
        let empty = if self.xm == 0 { ZERO } else { 0 };
        match kind {
            Kind::Add | Kind::Sub => {
                let ys = y & NEGATIVE ^ if kind == Kind::Sub { NEGATIVE } else { 0 };
                let xs = x & NEGATIVE;
                let sum = if x & SUM_NEGATIVE != 0 { NEGATIVE } else { 0 };
                let class = if either(NAN) || x & y & INF != 0 && xs != ys {
                    NAN
                } else if x & INF != 0 {
                    INF | xs
                } else if y & INF != 0 {
                    INF | ys
                } else if self.xm == 0 {
                    ZERO | xs & ys
                } else {
                    sum
                };
                (class, ex.max(ey) + adjust)
            }
            Kind::Mul => {
                let class = if either(NAN) || either(INF) && either(ZERO) {
                    NAN
                } else {
                    product_sign | (x | y) & (INF | ZERO) | empty
                };
                (class, ex + ey + adjust)
            }
            Kind::Div => {
                let class = if either(NAN) || x & y & (INF | ZERO) != 0 {
                    NAN
                } else if x & INF != 0 || y & ZERO != 0 {
                    INF | product_sign
                } else {
                    product_sign
                        | if x & ZERO != 0 || y & INF != 0 {
                            ZERO
                        } else {
                            empty
                        }
                };
                (class, ex - ey + adjust)
            }
            Kind::Sqrt => {
                let class = if x & NAN != 0 || x & NEGATIVE != 0 && x & ZERO == 0 {
                    NAN
                } else {
                    x & CLASS
                };
                (class, (ex >> 1) + adjust)
            }
            Kind::Convert => {
                let q = OPERAND_Q as i32 - RESULT_Q as i32;
                (x & CLASS, ex + adjust - q)
            }
        }
    }

    /// The number with `bits` of fraction and `max` as the largest exponent.
    fn pack(&self, kind: Kind, bits: u32, max: i32) -> u64 {
        let (class, exponent) = self.result(kind);
        let sign = (class >> 31) as u64;
        let special = (2 * max + 1) as u64;
        let (field, fraction) = if class & NAN != 0 {
            (special, 1 << (bits - 1))
        } else if class & INF != 0 || class & ZERO == 0 && exponent > max {
            (special, 0)
        } else if class & ZERO != 0 || exponent < 1 - max {
            (0, 0)
        } else {
            (
                (exponent + max) as u64,
                self.xm >> (OPERAND_Q - bits) & ((1 << bits) - 1),
            )
        };
        (sign << (special.count_ones()) | field) << bits | fraction
    }

    /// The integer that NTDC or NRDC left, as near as 32 bits come.
    fn integer(&self, signed: bool) -> u32 {
        let negative = self.xe & NEGATIVE != 0;
        if self.xe & NAN != 0 {
            return 0;
        }
        let m = if self.xe & INF != 0 {
            u64::MAX
        } else {
            self.xm
        };
        match (signed, negative) {
            (true, false) => m.min(i32::MAX as u64) as u32,
            (true, true) => (m.min(1 << 31) as u32).wrapping_neg(),
            (false, false) => m.min(u32::MAX as u64) as u32,
            (false, true) => 0,
        }
    }

    /// X and Y after ADD0, as N, Z, C and V.
    fn compare(&self) -> u32 {
        let key = |word: u32, m: u64| {
            let m = if word & INF != 0 {
                i128::MAX
            } else {
                m as i128
            };
            if word & NEGATIVE != 0 { -m } else { m }
        };
        if (self.xe | self.ye) & NAN != 0 {
            return 0b0011 << 28;
        }
        match key(self.xe, self.xm).cmp(&key(self.ye, self.ym)) {
            std::cmp::Ordering::Less => 0b1000 << 28,
            std::cmp::Ordering::Equal => 0b0110 << 28,
            std::cmp::Ordering::Greater => 0b0010 << 28,
        }
    }

    /// MRC, and MRC2 (`peek`), which leaves `engaged` as it is and shows it:
    /// CRm, opc2.
    fn read_word(&mut self, crm: u16, op2: u16, peek: bool) -> Option<u32> {
        let v = match (crm, op2) {
            (0, 0) => self.xe & CLASS, // RXVD
            (0, 1) if peek => self.compare() & !NEGATIVE | if self.engaged { NEGATIVE } else { 0 },
            (0, 1) => self.compare(), // RCMP
            (2, 0..=5) => {
                // RDFA, RDFS, RDFM, RDFD, RDFQ, RDFG
                self.pack(
                    [
                        Kind::Add,
                        Kind::Sub,
                        Kind::Mul,
                        Kind::Div,
                        Kind::Sqrt,
                        Kind::Convert,
                    ][op2 as usize],
                    23,
                    127,
                ) as u32
            }
            (3, 0 | 1) => self.integer(op2 == 0), // RDIC, RDUC
            _ => return None,
        };
        if !peek {
            self.engaged = false;
        }
        Some(v)
    }

    /// MRRC, and MRRC2 (`peek`): opc1, CRm.
    fn read_pair(&mut self, op: u16, crm: u16, peek: bool) -> Option<u64> {
        let pair = |lo: u32, hi: u32| (hi as u64) << 32 | lo as u64;
        let (v, done) = match (op, crm) {
            (0, 8) => (self.xm, false),                // RXMD
            (0, 9) => (self.ym, false),                // RYMD
            (0, 10) => (pair(self.xe, self.ye), true), // REFD
            (_, 4) => (self.xm >> op, false),          // RXMS
            (_, 5) => (self.ym >> op, false),          // RYMS
            (1, 1) => (pair((self.xm >> 32) as u32, (self.ym >> 32) as u32), false), // RXYH
            (2, 1) => {
                // RYMR: an estimate of the reciprocal, and Y with 31 bits of fraction
                let y = (self.ym >> 31) as u32;
                let middle = ((y >> 21) as f64 + 0.5) / 1024.0;
                (pair(estimate(middle.max(1.0), -1.0), y), false)
            }
            (4, 1) => {
                // RXMQ: one of the reciprocal root, and X with 30
                let x = (self.xm >> 32) as u32;
                let middle = ((x >> 20) as f64 + 0.5) / 1024.0;
                (pair(estimate(middle.max(1.0), -0.5), x), false)
            }
            (1 | 3 | 5 | 7 | 9 | 11, 0) => {
                // RDDA, RDDS, RDDM, RDDD, RDDQ, RDDG
                let kind = [
                    Kind::Add,
                    Kind::Sub,
                    Kind::Mul,
                    Kind::Div,
                    Kind::Sqrt,
                    Kind::Convert,
                ][(op >> 1) as usize];
                (self.pack(kind, 52, 1023), true)
            }
            _ => return None,
        };
        if done && !peek {
            self.engaged = false;
        }
        Some(v)
    }
}

impl CortexM33 {
    /// CP4 (DCP): the instructions of the pico-sdk's
    /// `hardware/dcp_instr.inc.S`. Cycle cost: 1.
    pub(super) fn cp4_dcp<B: CoreBus>(&mut self, hw0: u16, hw1: u16, _bus: &mut B) -> u32 {
        let rt = (hw1 >> 12) as usize;
        let rt2 = (hw0 & 0xF) as usize;
        let (op_pair, crm) = (hw1 >> 4 & 0xF, hw1 & 0xF);
        let peek = hw0 & 0x1000 != 0;
        let known = match hw0 & 0xEFF0 {
            0xEC40 if !peek => {
                let (lo, hi) = (self.regs.r[rt], self.regs.r[rt2]);
                self.dcp.write(op_pair, crm, lo, hi)
            }
            0xEC50 => {
                let v = self.dcp.read_pair(op_pair, crm, peek);
                if let Some(v) = v {
                    self.regs.r[rt] = v as u32;
                    self.regs.r[rt2] = (v >> 32) as u32;
                }
                v.is_some()
            }
            _ if hw0 & 0xFF0F == 0xEE00 && hw1 & 0xF010 == 0 => {
                self.dcp.step(hw0 >> 4 & 0xF, crm, hw1 >> 5 & 0x7)
            }
            0xEE10 if hw0 & 0xF == 0 && hw1 & 0x10 != 0 => {
                let v = self.dcp.read_word(crm, hw1 >> 5 & 0x7, peek);
                match v {
                    // APSR_nzcv
                    Some(v) if rt == 15 => {
                        self.regs.xpsr = self.regs.xpsr & !(0xF << 28) | v & 0xF << 28
                    }
                    Some(v) => self.regs.r[rt] = v,
                    None => {}
                }
                v.is_some()
            }
            _ => false,
        };
        if !known {
            self.pending_fault = Some(Fault::UsageFault);
        }
        1
    }
}

#[cfg(test)]
mod tests {
    use super::super::dcp_canned::*;

    /// Numbers of all kinds, most of them of like magnitude.
    struct Random(u64);

    impl Random {
        fn next(&mut self) -> u64 {
            // xorshift64*
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
        }

        fn double(&mut self) -> f64 {
            const SPECIAL: [f64; 14] = [
                0.0,
                -0.0,
                1.0,
                -1.0,
                4.0,
                0.5,
                3.0,
                1e-310,
                f64::MAX,
                f64::MIN,
                f64::MIN_POSITIVE,
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::NAN,
            ];
            let (kind, bits) = (self.next() >> 32, self.next());
            match kind % 8 {
                0 => SPECIAL[(bits % 14) as usize],
                1 => f64::from_bits(bits),
                2 => (bits >> 32) as i32 as f64,
                // Few bits, for ties and exact results
                3 => f64::from_bits(bits & 0x801F_FF80_0000_0000 | 0x3FE0_0000_0000_0000),
                _ => f64::from_bits(bits & 0x807F_FFFF_FFFF_FFFF | 0x3FC0_0000_0000_0000),
            }
        }
    }

    /// The DCP has no denormals.
    fn flush(v: f64) -> f64 {
        if v.is_subnormal() {
            0f64.copysign(v)
        } else {
            v
        }
    }

    fn flush_f(v: f32) -> f32 {
        if v.is_subnormal() {
            0f32.copysign(v)
        } else {
            v
        }
    }

    fn same(got: f64, want: f64) -> bool {
        let want = flush(want);
        got.to_bits() == want.to_bits() || got.is_nan() && want.is_nan()
    }

    fn same_f(got: u32, want: f32) -> bool {
        let (got, want) = (f32::from_bits(got), flush_f(want));
        got.to_bits() == want.to_bits() || got.is_nan() && want.is_nan()
    }

    fn check_doubles(code: &[u16], fast: bool, f: impl Fn(f64, f64) -> f64) {
        let (mut dcp, mut random) = (Caller::default(), Random(1));
        for _ in 0..20_000 {
            let (a, b) = (random.double(), random.double());
            let (got, want) = (dcp.call_d(code, a, b), f(flush(a), flush(b)));
            let near = fast && got.to_bits().abs_diff(want.to_bits()) <= 1;
            assert!(
                near || same(got, want),
                "{a:e} {b:e}: {got:e}, not {want:e}"
            );
        }
    }

    #[test]
    fn double_precision_is_that_of_ieee_754() {
        check_doubles(DADD, false, |a, b| a + b);
        check_doubles(DSUB, false, |a, b| a - b);
        check_doubles(DMUL, false, |a, b| a * b);
        check_doubles(DDIV, false, |a, b| a / b);
        check_doubles(DSQRT, false, |a, _| a.sqrt());
        check_doubles(DDIV_FAST, true, |a, b| a / b);
        check_doubles(DSQRT_FAST, true, |a, _| a.sqrt());
    }

    #[test]
    fn single_precision_is_that_of_ieee_754() {
        let ops: [(&[u16], bool, fn(f32, f32) -> f32); 7] = [
            (FADD, false, |a, b| a + b),
            (FSUB, false, |a, b| a - b),
            (FMUL, false, |a, b| a * b),
            (FDIV, false, |a, b| a / b),
            (FSQRT, false, |a, _| a.sqrt()),
            (FDIV_FAST, true, |a, b| a / b),
            (FSQRT_FAST, true, |a, _| a.sqrt()),
        ];
        let (mut dcp, mut random) = (Caller::default(), Random(2));
        for (code, fast, f) in ops {
            for _ in 0..20_000 {
                let (a, b) = (random.double() as f32, random.double() as f32);
                let (got, want) = (
                    dcp.call(code, [a.to_bits(), b.to_bits(), 0, 0])[0],
                    f(flush_f(a), flush_f(b)),
                );
                let near = fast && got.abs_diff(want.to_bits()) <= 1;
                assert!(
                    near || same_f(got, want),
                    "{a:e} {b:e}: {got:08x}, not {want:e}"
                );
            }
        }
    }

    #[test]
    fn conversions() {
        let (mut dcp, mut random) = (Caller::default(), Random(3));
        for _ in 0..50_000 {
            let d = random.double();
            let d = if random.next() & 1 != 0 { d * 1e9 } else { d };
            let args = [d.to_bits() as u32, (d.to_bits() >> 32) as u32, 0, 0];
            assert!(same_f(dcp.call(D2F, args)[0], flush(d) as f32), "{d:e}");
            assert_eq!(dcp.call(D2I, args)[0], d as i32 as u32, "{d:e}");
            assert_eq!(dcp.call(D2U, args)[0], d as u32, "{d:e}");
            assert_eq!(
                dcp.call(D2I_R, args)[0],
                d.round_ties_even() as i32 as u32,
                "{d:e}"
            );
            assert_eq!(
                dcp.call(D2U_R, args)[0],
                d.round_ties_even() as u32,
                "{d:e}"
            );
            let f = d as f32;
            assert!(
                same(
                    dcp.call_d(F2D, f64::from_bits(f.to_bits() as u64), 0.0),
                    flush_f(f) as f64
                ),
                "{f:e}"
            );
            assert_eq!(
                dcp.call(F2I, [f.to_bits(), 0, 0, 0])[0],
                f as i32 as u32,
                "{f:e}"
            );
            assert_eq!(dcp.call(F2U, [f.to_bits(), 0, 0, 0])[0], f as u32, "{f:e}");
            let g = random.double() as f32;
            let product = dcp.call_d(
                FXPROD,
                f64::from_bits((g.to_bits() as u64) << 32 | f.to_bits() as u64),
                0.0,
            );
            assert!(
                same(product, flush_f(f) as f64 * flush_f(g) as f64),
                "{f:e} {g:e}"
            );
            let i = random.next() as u32 >> (random.next() % 32);
            assert_eq!(
                dcp.call_d(I2D, f64::from_bits(i as u64), 0.0),
                i as i32 as f64
            );
            assert_eq!(dcp.call_d(U2D, f64::from_bits(i as u64), 0.0), i as f64);
            assert_eq!(
                f32::from_bits(dcp.call(I2F, [i, 0, 0, 0])[0]),
                i as i32 as f32
            );
            assert_eq!(f32::from_bits(dcp.call(U2F, [i, 0, 0, 0])[0]), i as f32);
        }
    }

    #[test]
    fn comparisons_and_classes() {
        let (mut dcp, mut random) = (Caller::default(), Random(4));
        for _ in 0..50_000 {
            let (a, b) = (flush(random.double()), flush(random.double()));
            let b = if random.next().is_multiple_of(4) {
                a
            } else {
                b
            };
            let flags = |order: Option<std::cmp::Ordering>| match order {
                Some(o) if o.is_lt() => 0x8000_0000u32,
                Some(o) if o.is_eq() => 0x6000_0000,
                Some(_) => 0x2000_0000,
                None => 0x3000_0000,
            };
            let (x, y) = (a.to_bits(), b.to_bits());
            let got = dcp.call(
                DCMP,
                [x as u32, (x >> 32) as u32, y as u32, (y >> 32) as u32],
            )[0];
            assert_eq!(got, flags(a.partial_cmp(&b)), "{a:e} {b:e}");
            let (f, g) = (flush_f(a as f32), flush_f(b as f32));
            let got = dcp.call(FCMP, [f.to_bits(), g.to_bits(), 0, 0])[0];
            assert_eq!(got, flags(f.partial_cmp(&g)), "{f:e} {g:e}");
        }
    }

    /// What the SDK's functions do when they find the DCP engaged: the
    /// calculation that they interrupted at any step goes on as if nothing
    /// had been.
    #[test]
    fn the_state_can_be_saved_and_written_back() {
        use super::Dcp;
        let write = |dcp: &mut Dcp, crm: u16, v: u64| dcp.write(0, crm, v as u32, (v >> 32) as u32);
        for at in 0..4 {
            let mut dcp = Dcp::default();
            for step in 0..4 {
                if step == at {
                    let (x, y) = (
                        dcp.read_pair(0, 8, true).unwrap(),
                        dcp.read_pair(0, 9, true).unwrap(),
                    );
                    let e = dcp.read_pair(0, 10, false).unwrap();
                    assert_eq!(
                        dcp.read_word(0, 1, true).unwrap() >> 31,
                        0,
                        "not engaged any more"
                    );
                    dcp.write(1, 0, 5, 0x4123_4567);
                    dcp.write(1, 1, 7, 0xC765_4321);
                    dcp.step(0, 1, 0);
                    write(&mut dcp, 0, x);
                    write(&mut dcp, 1, y);
                    write(&mut dcp, 2, e);
                    assert_eq!(dcp.read_word(0, 1, true).unwrap() >> 31, 1, "engaged again");
                }
                let bits = [1.5f64.to_bits(), (-7.0f64).to_bits()];
                match step {
                    0 => {
                        dcp.write(1, 0, bits[0] as u32, (bits[0] >> 32) as u32);
                        dcp.write(1, 1, bits[1] as u32, (bits[1] >> 32) as u32);
                    }
                    1 => assert!(dcp.step(0, 1, 0)),
                    2 => assert!(dcp.step(1, 1, 0)),
                    _ => assert!(dcp.step(8, 0, 1)),
                }
            }
            assert_eq!(f64::from_bits(dcp.read_pair(1, 0, false).unwrap()), -5.5);
        }
    }
}
