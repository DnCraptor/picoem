//! The MPU: which accesses it stops (Armv8-M, DDI0553 section B11.2).
//!
//! The registers are in [`crate::bus::Ppb`]. The answer for an address holds
//! for all addresses up to the next region boundary, so each core keeps the
//! last such window for its data and one for its instructions.

use super::{CortexM33, Fault};

const ENABLE: u32 = 1;
const HFNMIENA: u32 = 1 << 1;
const PRIVDEFENA: u32 = 1 << 2;

/// What an access needs; the unprivileged code's are 4 bits up.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub(crate) enum Access {
    Read = 1,
    Write = 2,
    Fetch = 4,
}

const ANY: u8 = Access::Read as u8 | Access::Write as u8 | Access::Fetch as u8;

/// Addresses from `first` to `last` for which the MPU allows the same.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Window {
    first: u32,
    last: u32,
    /// Bits of [`Access`], with privilege and, 4 bits up, without
    allows: u8,
}

impl Window {
    /// Holds nothing.
    pub(crate) const EMPTY: Self = Window {
        first: u32::MAX,
        last: 0,
        allows: 0,
    };

    /// The one with `addr` in it.
    fn of(regions: &[(u32, u32)], privdefena: bool, addr: u32) -> Self {
        let mut w = Window {
            first: 0,
            last: u32::MAX,
            allows: 0,
        };
        let mut hits = 0;
        for &(rbar, rlar) in regions.iter().filter(|r| r.1 & 1 != 0) {
            let (base, limit) = (rbar & !0x1F, rlar | 0x1F);
            if base > limit {
                continue;
            }
            if addr < base {
                w.last = w.last.min(base - 1);
            } else if addr > limit {
                w.first = w.first.max(limit + 1);
            } else {
                w.first = w.first.max(base);
                w.last = w.last.min(limit);
                hits += 1;
                // AP[2:1]: bit 1 read-only, bit 0 for unprivileged code too
                let mut allows = Access::Read as u8;
                if rbar & 1 << 2 == 0 {
                    allows |= Access::Write as u8;
                }
                if rbar & 1 == 0 {
                    allows |= Access::Fetch as u8;
                }
                w.allows = if rbar & 1 << 1 != 0 {
                    allows | allows << 4
                } else {
                    allows
                };
            }
        }
        match hits {
            0 if privdefena => w.allows = ANY,
            // No region, or more than one, which is a fault too
            1 => {}
            _ => w.allows = 0,
        }
        w
    }
}

impl CortexM33 {
    /// Whether the MPU lets this access of `size` bytes through. If not, the
    /// MemManage fault is pending and the access must not be made.
    #[inline(always)]
    pub(super) fn mpu_allows(&mut self, addr: u32, size: u32, access: Access) -> bool {
        self.ppb.mpu_ctrl & ENABLE == 0 || self.mpu_check(addr, size, access)
    }

    #[inline]
    fn mpu_check(&mut self, addr: u32, size: u32, access: Access) -> bool {
        let privileged = self.regs.in_handler_mode() || self.regs.control & 1 == 0;
        let need = (access as u8) << if privileged { 0 } else { 4 };
        let end = addr.wrapping_add(size - 1);
        let w = &self.ppb.mpu_windows[(access == Access::Fetch) as usize];
        if w.allows & need != 0 && w.first <= addr && addr <= end && end <= w.last {
            return true;
        }
        self.mpu_look(addr, end, access, need)
    }

    #[cold]
    #[inline(never)]
    fn mpu_look(&mut self, addr: u32, end: u32, access: Access, need: u8) -> bool {
        let privdefena = self.ppb.mpu_ctrl & PRIVDEFENA != 0;
        for at in [addr, end] {
            let w = Window::of(&self.ppb.mpu_regions, privdefena, at);
            if w.allows & need != 0 {
                self.ppb.mpu_windows[(access == Access::Fetch) as usize] = w;
                continue;
            }
            // HardFault, NMI and FAULTMASK go without it unless told otherwise
            if self.ppb.mpu_ctrl & HFNMIENA == 0 && self.execution_priority() < 0 {
                continue;
            }
            // Of several stopped accesses of an instruction the first counts
            if self.pending_fault.is_none() {
                self.pending_fault = Some(match access {
                    Access::Fetch => Fault::MpuFetch,
                    _ => Fault::MpuData(at.max(addr)),
                });
            }
            return false;
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::Bus;
    use std::sync::Arc;

    const RAM: u32 = 0x2000_0000;

    /// Region 0: the code, read-only; 1: data; 2: not to be executed.
    fn protected() -> (CortexM33, Bus) {
        let mut cpu = CortexM33::for_test(0);
        let mut bus = Bus::with_atomics(Arc::clone(&cpu.atomics));
        for (i, (first, last, rbar)) in [
            (RAM, 0x0FFF, 0b110),
            (RAM + 0x1000, 0xFFF, 0b010),
            (RAM + 0x2000, 0xFFF, 0b011),
        ]
        .into_iter()
        .enumerate()
        {
            cpu.bus_write32(0xE000_ED98, i as u32, &mut bus);
            cpu.bus_write32(0xE000_ED9C, first | rbar, &mut bus);
            cpu.bus_write32(0xE000_EDA0, ((first + last) & !0x1F) | 1, &mut bus);
        }
        for exc in [3u32, 4, 5, 6] {
            bus.write32(RAM + 0x3000 + exc * 4, RAM + 0x800 + exc * 16 + 1, 0);
        }
        cpu.ppb.vtor = RAM + 0x3000;
        cpu.ppb.shcsr = 7 << 16;
        cpu.bus_write32(0xE000_ED94, 1, &mut bus);
        cpu.regs.msp = RAM + 0x1800;
        cpu.regs.sync_sp_from_banked();
        cpu.regs.set_pc(RAM);
        (cpu, bus)
    }

    fn put(bus: &mut Bus, code: &[u16]) {
        for (i, &hw) in code.iter().enumerate() {
            bus.write16(RAM + i as u32 * 2, hw, 0);
        }
    }

    #[test]
    fn a_window_reaches_to_the_next_boundary() {
        let regions = [
            (0x1000 | 0b10, 0x1FE0 | 1),
            (0x3000 | 0b111, 0x3FE0 | 1),
            (0x1800, 0x5000),
        ];
        let w = Window::of(&regions, false, 0x1234);
        assert_eq!((w.first, w.last, w.allows), (0x1000, 0x1FFF, 0x77));
        let w = Window::of(&regions, false, 0x3FFF);
        assert_eq!((w.first, w.last, w.allows), (0x3000, 0x3FFF, 0x11));
        let w = Window::of(&regions, false, 0x2000);
        assert_eq!((w.first, w.last, w.allows), (0x2000, 0x2FFF, 0));
        assert_eq!(Window::of(&regions, true, 0x2000).allows, ANY);
        let w = Window::of(&regions, true, 0x4000);
        assert_eq!((w.first, w.last), (0x4000, u32::MAX));
    }

    #[test]
    fn two_regions_at_an_address_are_a_fault() {
        let w = Window::of(
            &[(0b10, 0xFE0 | 1), (0x800 | 0b10, 0xFFE0 | 1)],
            true,
            0x900,
        );
        assert_eq!((w.first, w.last, w.allows), (0x800, 0xFFF, 0));
    }

    #[test]
    fn a_stopped_load_leaves_the_registers_as_they_were() {
        let (mut cpu, mut bus) = protected();
        put(&mut bus, &[0xF850, 0x0F04]); // LDR r0, [r0, #4]!
        cpu.regs.r[0] = 0x0001_0000;
        cpu.step(&mut bus);
        assert_eq!(cpu.regs.pc(), RAM + 0x840, "MemManage");
        assert_eq!(cpu.ppb.cfsr, 0x82, "DACCVIOL, MMARVALID");
        assert_eq!(cpu.ppb.mmfar, 0x0001_0004);
        let sp = cpu.regs.msp;
        assert_eq!(bus.read32(sp, 0), 0x0001_0000, "r0");
        assert_eq!(bus.read32(sp + 24, 0), RAM, "the load itself");
    }

    #[test]
    fn the_it_state_is_that_of_the_stopped_instruction() {
        let (mut cpu, mut bus) = protected();
        put(&mut bus, &[0xBF04, 0x6801, 0x2205]); // ITT EQ; LDREQ r1, [r0]; MOVEQ r2, #5
        cpu.regs.xpsr |= 1 << 30;
        cpu.regs.r[0] = 0x0001_0000;
        cpu.step(&mut bus);
        let it = cpu.it_state;
        cpu.step(&mut bus);
        assert_eq!(cpu.regs.pc(), RAM + 0x840);
        let xpsr = bus.read32(cpu.regs.msp + 28, 0);
        assert_eq!(CortexM33::decode_it_from_xpsr(xpsr), it);
    }

    /// What a handler does that carries out the stopped load itself: the
    /// return address and the IT state go on by one instruction.
    #[test]
    fn a_handler_can_step_over_an_instruction_of_an_it_block() {
        let (mut cpu, mut bus) = protected();
        // ITTT LS; LDRLS r1, [r0]; MOVLS r2, #5; MOVLS r3, #6; MOVS r4, #7
        put(&mut bus, &[0xBF9E, 0x6801, 0x2205, 0x2306, 0x2407]);
        bus.write16(RAM + 0x840, 0x4770, 0); // the handler: BX lr
        cpu.regs.xpsr &= 0x0FFF_FFFF; // C clear: LS holds
        cpu.regs.r[0] = 0x0001_0000;
        cpu.step(&mut bus);
        cpu.step(&mut bus);
        assert_eq!(cpu.regs.pc(), RAM + 0x840);
        let frame = cpu.regs.msp;
        let xpsr = bus.read32(frame + 28, 0);
        assert_eq!(xpsr & 0x0600_FC00, 0x0400_9C00, "IT[7:2], IT[1:0] of 0x9E");
        let it = (xpsr >> 8 & 0xFC) | (xpsr >> 25 & 3);
        let it = (it & 0xE0) | (it << 1 & 0x1F);
        let xpsr = (xpsr & !0x0600_FC00) | (it & 0xFC) << 8 | (it & 3) << 25;
        bus.write32(frame + 28, xpsr, 0);
        bus.write32(frame + 24, RAM + 4, 0);
        for _ in 0..4 {
            cpu.step(&mut bus);
        }
        assert_eq!(cpu.regs.r[2..5], [5, 6, 7]);
        assert_eq!(cpu.it_state, 0);
    }

    #[test]
    fn stores_to_a_read_only_region_are_stopped() {
        let (mut cpu, mut bus) = protected();
        put(&mut bus, &[0x6001, 0x6001]); // STR r1, [r0]
        bus.write32(RAM + 0x1100, 0, 0);
        cpu.regs.r[0] = RAM + 0x1100;
        cpu.regs.r[1] = 0xABCD;
        cpu.step(&mut bus);
        assert_eq!(bus.read32(RAM + 0x1100, 0), 0xABCD);
        cpu.regs.r[0] = RAM + 0x100;
        cpu.step(&mut bus);
        assert_eq!((cpu.ppb.cfsr, cpu.ppb.mmfar), (0x82, RAM + 0x100));
        assert_eq!(bus.read32(RAM + 0x100, 0), 0);
    }

    #[test]
    fn no_code_from_an_execute_never_region_or_from_none() {
        for at in [RAM + 0x2000, 0x0001_0000] {
            let (mut cpu, mut bus) = protected();
            cpu.regs.set_pc(at);
            cpu.step(&mut bus);
            assert_eq!(cpu.regs.pc(), RAM + 0x840);
            assert_eq!(cpu.ppb.cfsr, 1, "IACCVIOL, no address");
            assert_eq!(bus.read32(cpu.regs.msp + 24, 0), at);
        }
    }

    #[test]
    fn an_access_across_a_boundary_needs_both() {
        let (mut cpu, mut bus) = protected();
        put(&mut bus, &[0x6801]); // LDR r1, [r0]
        cpu.regs.r[0] = RAM + 0x2FFE;
        cpu.step(&mut bus);
        assert_eq!((cpu.ppb.cfsr, cpu.ppb.mmfar), (0x82, RAM + 0x3001));
    }

    #[test]
    fn a_change_of_the_regions_counts_at_once() {
        let (mut cpu, mut bus) = protected();
        put(&mut bus, &[0x6801, 0x6801]);
        cpu.regs.r[0] = RAM + 0x1000;
        cpu.step(&mut bus);
        assert_eq!(cpu.ppb.cfsr, 0);
        cpu.bus_write32(0xE000_ED98, 1, &mut bus);
        cpu.bus_write32(0xE000_EDA0, 0, &mut bus);
        cpu.regs.r[0] = RAM + 0x1000;
        cpu.regs.msp = RAM + 0x3000; // not the region that went
        cpu.regs.sync_sp_from_banked();
        cpu.step(&mut bus);
        assert_eq!((cpu.ppb.cfsr, cpu.ppb.mmfar), (0x82, RAM + 0x1000));
    }

    #[test]
    fn with_no_chance_to_preempt_it_is_a_hard_fault() {
        let (mut cpu, mut bus) = protected();
        put(&mut bus, &[0x6801]);
        cpu.regs.r[0] = 0x0001_0000;
        cpu.regs.primask = 1;
        cpu.step(&mut bus);
        assert_eq!(cpu.regs.ipsr(), 3);
        assert_eq!(cpu.ppb.hfsr, 1 << 30, "FORCED");
    }

    #[test]
    fn the_hard_fault_handler_goes_without() {
        let (mut cpu, mut bus) = protected();
        put(&mut bus, &[0x6801]);
        cpu.regs.xpsr |= 3;
        cpu.regs.r[0] = RAM + 0x3000;
        cpu.step(&mut bus);
        assert_eq!(cpu.ppb.cfsr, 0);
        assert_eq!(cpu.regs.pc(), RAM + 2);
    }

    #[test]
    fn unprivileged_code_has_what_ap_gives_it() {
        let (mut cpu, mut bus) = protected();
        cpu.bus_write32(0xE000_ED98, 1, &mut bus);
        cpu.bus_write32(0xE000_ED9C, RAM + 0x1000, &mut bus); // AP 00: privileged only
        put(&mut bus, &[0x6801, 0x6801]);
        cpu.regs.r[0] = RAM + 0x1000;
        cpu.step(&mut bus);
        assert_eq!(cpu.ppb.cfsr, 0);
        cpu.regs.control |= 1;
        cpu.regs.msp = RAM + 0x3000;
        cpu.regs.sync_sp_from_banked();
        cpu.step(&mut bus);
        assert_eq!(cpu.ppb.cfsr & 0xFF & !0x10, 0x82);
    }

    #[test]
    fn a_push_below_the_stack_limit_is_a_usage_fault() {
        for code in [0xB503u16, 0xB084] {
            // PUSH {r0, r1, lr}; SUB sp, #16
            let (mut cpu, mut bus) = protected();
            put(&mut bus, &[code]);
            cpu.regs.control = 2;
            cpu.regs.psp = RAM + 0x1428;
            cpu.regs.psplim = RAM + 0x1420;
            cpu.regs.sync_sp_from_banked();
            // No room for the frame on that stack either
            cpu.step(&mut bus);
            assert_eq!(cpu.ppb.cfsr & 1 << 20, 1 << 20, "STKOF");
            assert_eq!(cpu.ppb.cfsr & 1 << 16, 0, "no UNDEFINSTR");
        }
    }
}
