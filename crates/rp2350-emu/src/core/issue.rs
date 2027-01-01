//! Cortex-M33 register use at issue time (RP2350 DS-4 §3.7.4.9).
use super::CortexM33;

#[inline]
fn reg(index: u16) -> u16 {
    1 << index
}

pub(crate) fn scalar_transfer(first: u16, second: u16) -> bool {
    matches!(first, 0x4800..=0x9fff) || first & 0xfe00 == 0xf800 && second >> 12 != 15
}

pub(crate) fn barrier(first: u16, second: u16) -> bool {
    first == 0xf3bf && matches!((second >> 4) & 15, 4..=6)
}

pub(super) fn sources(hw0: u16, hw1: u16) -> u16 {
    if hw0 < 0xe800 {
        return narrow_sources(hw0);
    }
    let rn = reg(hw0 & 15);
    let rm = reg(hw1 & 15);
    let rd = reg((hw1 >> 8) & 15);
    match hw0 {
        // A transfer uses its base and any index register. Store data is forwarded.
        0xe8d0..=0xe8df if hw1 & 0xffe0 == 0xf000 => rn | rm, // TBB/TBH
        0xe800..=0xe9ff => rn,
        0xea00..=0xebff => rn | rm,
        0xf000..=0xf7ff if hw1 & 0x8000 == 0 => match hw0 & 0xfbf0 {
            0xf240 => 0,       // MOVW
            0xf2c0 => rd,      // MOVT
            0xf360 => rn | rd, // BFI/BFC
            _ => rn,
        },
        0xf380..=0xf39f if hw1 & 0xd000 == 0x8000 => rn, // MSR
        0xf800..=0xf9ff if hw0 & 0x80 == 0 && hw1 & 0x800 == 0 && hw0 & 15 != 15 => rn | rm,
        0xf800..=0xf9ff => rn,
        // The multiplier accepts an accumulator a cycle later than its operands.
        0xfa00..=0xfbff => rn | rm,
        _ => 0,
    }
}

fn narrow_sources(op: u16) -> u16 {
    let low = reg(op & 7);
    let base = reg((op >> 3) & 7);
    let index = reg((op >> 6) & 7);
    let high = reg((op >> 8) & 7);
    match op {
        0x0000..=0x17ff | 0x1c00..=0x1fff => base,
        0x1800..=0x1bff | 0x5000..=0x5fff => base | index,
        0x2800..=0x3fff | 0xc000..=0xcfff => high,
        0x4000..=0x43ff if matches!((op >> 6) & 15, 9 | 15) => base, // NEG/MVN
        0x4000..=0x43ff => low | base,
        0x4400..=0x47ff => {
            let rm = reg((op >> 3) & 15);
            if op < 0x4600 {
                rm | reg(((op >> 4) & 8) | (op & 7))
            } else {
                rm
            }
        }
        0x6000..=0x8fff | 0xb200..=0xb2ff | 0xba00..=0xbaff => base,
        0x9000..=0x9fff | 0xa800..=0xb0ff | 0xb400..=0xb5ff | 0xbc00..=0xbdff => reg(13),
        0xb100..=0xbfff if op & 0xf500 == 0xb100 => low, // CBZ/CBNZ
        _ => 0,
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum DataPort {
    System,
    Ppb,
}

impl CortexM33 {
    pub(super) fn loaded(&mut self, rt: usize) -> u32 {
        self.issue.delayed = 1 << rt;
        1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{EmulatorBuilder, ExecutionModel, XipTimingConfig};

    const CODE: u32 = 0x2004_0000;
    const DATA: u32 = 0x2008_0400;
    const PSRAM: u32 = 0x1100_0000;
    const LOAD: [u16; 2] = [0xf8d1, 0x2000]; // LDR.W r2,[r1]
    const ADD: [u16; 2] = [0xf104, 0x0401]; // ADD.W r4,r4,#1
    const USE: [u16; 2] = [0xf102, 0x0201]; // ADD.W r2,r2,#1

    fn measured(data: u32, body: &[u16]) -> u32 {
        let mut emu = EmulatorBuilder::new(Default::default())
            .execution(ExecutionModel::Serial)
            .step_quantum(1)
            .build()
            .unwrap();
        emu.attach_psram(4096);
        emu.set_xip_timing(XipTimingConfig {
            auto_qmi_timing: true,
            ..Default::default()
        });
        emu.mmio_write32(0xe000_edfc, 1 << 24);
        emu.mmio_write32(0xe000_1000, 1);
        emu.mmio_write32(data, 0);
        emu.mmio_write32(data + 8, 0);
        // LDR.W r12,[r0] and LDR.W r0,[r0] bracket the A2 timing interval.
        let mut program = vec![0xf8d0, 0xc000];
        program.extend_from_slice(body);
        program.extend([0xf8d0, 0x0000]);
        let bytes: Vec<_> = program.into_iter().flat_map(u16::to_le_bytes).collect();
        emu.load_image(CODE, &bytes);
        emu.core_mut(1).halt();
        let cpu = &mut emu.core_mut(0).regs;
        cpu.set_pc(CODE);
        cpu.xpsr = 1 << 24;
        cpu.primask = 1;
        cpu.r[0] = 0xe000_1004;
        cpu.r[1] = data;
        for _ in 0..256 {
            emu.step().unwrap();
            let cpu = &emu.core(0).regs;
            if cpu.pc() == CODE + bytes.len() as u32 {
                return cpu.r[0] - cpu.r[12];
            }
        }
        panic!("DWT probe did not finish");
    }

    #[test]
    fn scalar_load_interlocks_and_fetch_conflicts_match_a2() {
        let use_result = [LOAD, USE].concat().repeat(16);
        let independent = [LOAD, ADD].concat().repeat(16);
        assert_eq!(measured(DATA, &independent), 34);
        assert_eq!(measured(DATA, &use_result), 50);
        assert_eq!(measured(PSRAM, &independent), 34);
        assert_eq!(measured(PSRAM, &use_result), 50);
        for (index, extra) in [0, 8, 0, 7].into_iter().enumerate() {
            let addr = 0x2006_1000 + index as u32 * 4;
            assert_eq!(measured(addr, &independent), 34 + extra);
            assert_eq!(measured(addr, &use_result), 50 + extra);
        }
    }

    #[test]
    fn a_store_uses_the_address_before_the_data() {
        let store_data = [0xf8c1, 0x2004]; // STR.W r2,[r1,#4]
        let indexed = [0xf841, 0x4002]; // STR.W r4,[r1,r2]
        assert_eq!(measured(DATA, &[LOAD, store_data].concat().repeat(8)), 19);
        assert_eq!(measured(DATA, &[LOAD, indexed].concat().repeat(8)), 27);
        assert_eq!(sources(0x9a05, 0), reg(13)); // LDR r2,[sp,#20]
        assert_eq!(sources(0xf240, 0x0200), 0); // MOVW r2,#0
        assert_eq!(sources(0xf2c0, 0x0200), reg(2)); // MOVT r2,#0
        assert_eq!(sources(0xfb06, 0x2407), reg(6) | reg(7)); // MLA r4,r6,r7,r2
    }

    #[test]
    fn a_barrier_refills_an_unaligned_wide_instruction() {
        for barrier in [0x8f4f, 0x8f5f, 0x8f6f] {
            let aligned = [0xf3bf, barrier].repeat(8);
            let mut shifted = vec![0x3701]; // ADDS r7,#1
            shifted.extend_from_slice(&aligned);
            assert_eq!(measured(DATA, &aligned), 17);
            assert_eq!(measured(DATA, &shifted), 26);
        }
    }

    #[test]
    fn a_cached_store_delays_only_the_immediate_same_line_read() {
        let store = 0x600b; // STR r3,[r1]
        let next_word = 0x684a; // LDR r2,[r1,#4]
        let next_line = 0x688a; // LDR r2,[r1,#8]
        assert_eq!(measured(DATA, &[store, next_word].repeat(8)), 19);
        assert_eq!(measured(PSRAM, &[store, next_word].repeat(8)), 27);
        assert_eq!(measured(PSRAM, &[store, next_line].repeat(8)), 19);
        assert_eq!(measured(PSRAM, &[store, 0x3401, next_word].repeat(8)), 27);
    }
}
