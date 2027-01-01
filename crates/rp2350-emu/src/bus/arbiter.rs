//! SRAM ports and BUSCTRL.BUS_PRIORITY, RP2350 DS-4 §§2.1.1, 4.2 and 12.15.4.
//! In the clock-stepped serial model a data access can coincide with a DMA
//! write, even though the CPU runs before the DMA within each clock.
use super::Bus;
use crate::memory::bank_for_address;
use crate::peripherals::apply_alias_rmw;

pub(crate) const BUSCTRL_BASE: u32 = 0x4006_8000;
const PRIORITY_MASK: u32 = 0x1111;
const DMA_WRITE: u32 = 1 << 12;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum WriteGrant {
    #[default]
    Normal,
    Retry,
    Written,
}

#[derive(Default)]
pub(crate) struct SramArbiter {
    pub(crate) priority: Priority,
    active: bool,
    last_data: u16,
    fetch: [Option<u8>; 2],
    wide: u8,
    pending_refill: u8,
    pub(crate) stalls: u8,
    pub(crate) grant: WriteGrant,
}

#[derive(Default, Clone, Copy)]
pub(crate) struct Priority(u32);

impl Priority {
    pub(crate) fn read(&self, offset: u32) -> u32 {
        match offset {
            0 => self.0,
            4 => 1, // A2 acknowledges a new priority by the next APB read.
            _ => 0,
        }
    }

    pub(crate) fn write(&mut self, offset: u32, value: u32, alias: u32) {
        if offset == 0 {
            apply_alias_rmw(&mut self.0, value & PRIORITY_MASK, alias);
        }
    }

    pub(super) fn cpu(&self, core: usize) -> bool {
        self.0 & (1 << (4 * core)) != 0
    }

    fn dma_write(&self) -> bool {
        self.0 & DMA_WRITE != 0
    }
}

impl SramArbiter {
    pub(crate) fn begin_cycle(&mut self, active: bool) {
        if !active && !self.active {
            return;
        }
        self.active = active;
        self.grant = WriteGrant::Normal;
        // The next instruction is already in the pipeline when fetch loses the port.
        self.stalls = if active { self.pending_refill } else { 0 };
        self.pending_refill = 0;
        for bank in self.fetch.iter().flatten() {
            self.last_data &= !(1 << bank);
        }
        self.fetch = [None; 2];
        self.wide = 0;
    }

    #[inline]
    pub(crate) fn fetch(&mut self, core: usize, pc: u32, wide: bool) {
        if !self.active || pc >> 28 != 2 {
            return;
        }
        // In a sequential Thumb stream the fetch port runs two words ahead.
        // A narrow pair can absorb a one-clock delay without stopping issue.
        if wide || pc & 2 == 0 {
            let last_half = pc + if wide { 2 } else { 0 };
            self.fetch[core] = bank_for_address((last_half & !3) + 8);
        }
        if wide {
            self.wide |= 1 << core;
        }
    }

    pub(crate) fn dma_write(&mut self, address: u32) -> WriteGrant {
        if !self.active || self.grant != WriteGrant::Normal {
            return self.grant;
        }
        let Some(bank) = bank_for_address(address) else {
            return WriteGrant::Normal;
        };
        let mut blocked = 0;
        for core in 0..2 {
            if self.fetch[core] != Some(bank) {
                continue;
            }
            if self.priority.cpu(core) && !self.priority.dma_write() {
                return WriteGrant::Retry;
            }
            blocked |= 1 << core;
        }
        self.last_data &= !(1 << bank);
        self.pending_refill |= blocked & self.wide;
        WriteGrant::Normal
    }
}

impl Bus {
    #[inline]
    pub(super) fn arbitrate_data(&mut self, address: u32, core: u8) {
        if !self.sram_arbiter.active || address >> 28 != 2 {
            return;
        }
        let Some(bank) = bank_for_address(address) else {
            return;
        };
        let bit = 1u16 << bank;
        let data_was_last = self.sram_arbiter.last_data & bit != 0;
        self.sram_arbiter.last_data |= bit;
        if self.sram_arbiter.grant != WriteGrant::Normal {
            return;
        }
        let Some((target, size, value)) = self.dma.due_write() else {
            return;
        };
        if bank_for_address(target) != Some(bank) {
            return;
        }
        let cpu_high = self.sram_arbiter.priority.cpu(usize::from(core));
        let dma_high = self.sram_arbiter.priority.dma_write();
        // At equal priority a previous data access gives the next turn to DMA.
        let cpu_wins = if cpu_high == dma_high {
            !data_was_last
        } else {
            cpu_high
        };
        if cpu_wins {
            self.sram_arbiter.grant = WriteGrant::Retry;
            return;
        }
        // Publish the winning write before the CPU reads or modifies the word.
        // The normal DMA tick still handles the sniffer, counts, chaining and IRQ.
        self.sram_arbiter.stalls |= 1 << core;
        self.sram_arbiter.grant = WriteGrant::Written;
        match size {
            1 => self.write8(target, value as u8, 0),
            2 => self.write16(target, value as u16, 0),
            _ => self.write32(target, value, 0),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::{RESET_BUSCTRL, RESET_DMA, XIP_CTRL_BASE};
    use crate::dma::DMA_BASE;
    use crate::dreq::DREQ_XIP_STREAM;
    use crate::peripherals::qmi::{M1_RFMT, M1_TIMING, QMI_BASE};
    use crate::{EmulatorBuilder, ExecutionModel, XipTimingConfig};

    #[test]
    fn bus_priority_masks_aliases_and_reset() {
        let mut bus = Bus::new();
        let read = |bus: &mut Bus| bus.read32(BUSCTRL_BASE, 0);
        assert_eq!(read(&mut bus), 0);
        bus.write32(BUSCTRL_BASE, u32::MAX, 0);
        assert_eq!(read(&mut bus), 0x1111);
        bus.write32(BUSCTRL_BASE + 4, 0, 0);
        assert_eq!(bus.read32(BUSCTRL_BASE + 4, 0), 1);
        bus.write32(BUSCTRL_BASE + 0x1000, DMA_WRITE, 0);
        assert_eq!(read(&mut bus), 0x111);
        bus.write8(BUSCTRL_BASE + 0x3001, 0x10, 0);
        assert_eq!(read(&mut bus), 0x101);
        bus.write16(BUSCTRL_BASE + 0x2002, 0x1010, 0);
        assert_eq!(read(&mut bus), 0x1111);
        bus.write32(BUSCTRL_BASE, 0x10, 0);
        assert_eq!(bus.arbitrate_pair(0x2000_0000, 0x2000_0010), (1, 0));
        assert_eq!(bus.arbitrate_pair(0x2000_0000, 0x2000_0004), (0, 0));
        bus.write32(0x4002_2000, 1 << RESET_BUSCTRL, 0);
        assert_eq!(read(&mut bus), 0);
        assert_eq!(bus.read32(BUSCTRL_BASE + 4, 0), 0);
        bus.write32(0x4002_3000, 1 << RESET_BUSCTRL, 0);
        assert_eq!(read(&mut bus), 0);
        assert_eq!(bus.read32(BUSCTRL_BASE + 4, 0), 1);
    }

    #[derive(Clone, Copy, Debug)]
    enum Stream {
        Narrow,
        Wide,
        UnalignedWide,
    }

    const CODE: u32 = 0x2004_0000;
    const OBSERVE: u32 = CODE + 0x100c;
    const COUNT: u32 = DMA_BASE + 8;
    const DEST: u32 = 0x2006_4000;

    // The A2 probe starts the stream, branches into a run of ADDs and reads one word.
    // The last LDR stays at the same address as the length of the run changes.
    fn observed(
        priority: u32,
        dest: u32,
        words: u32,
        address: u32,
        adds: u32,
        stream: Stream,
    ) -> u32 {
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
        emu.mmio_write32(QMI_BASE + M1_RFMT, 0x612aa);
        emu.mmio_write32(QMI_BASE + M1_TIMING, 0xa07e_8604);
        emu.mmio_write32(BUSCTRL_BASE, priority);
        emu.mmio_write32(0x4002_3000, 1 << RESET_DMA);
        emu.mmio_write32(XIP_CTRL_BASE + 0x14, 0x1100_0000);
        emu.mmio_write32(DMA_BASE, 0x5050_0000);
        emu.mmio_write32(DMA_BASE + 4, dest);
        emu.mmio_write32(COUNT, words);
        let control = 1 | (2 << 2) | (1 << 6) | ((DREQ_XIP_STREAM as u32) << 17);
        emu.mmio_write32(DMA_BASE + 12, control);
        let add_wide = [0x0c, 0xf1, 1, 0x0c];
        let (observe, add): (u32, &[u8]) = match stream {
            Stream::Narrow => (OBSERVE, &[1, 0x35]),
            Stream::Wide => (OBSERVE, &add_wide),
            Stream::UnalignedWide => (OBSERVE + 2, &add_wide),
        };
        let entry = observe - adds * add.len() as u32;
        // STR r3,[r5] publishes the sentinel on the CPU data port before STR.W r1,[lr] and BX r4.
        emu.load_image(CODE, &[0x2b, 0x60, 0xce, 0xf8, 0, 0x10, 0x20, 0x47]);
        emu.load_image(entry, &add.repeat(adds as usize));
        emu.load_image(observe, &[0x10, 0x68, 0xfe, 0xe7]); // LDR r0,[r2] / B .
        emu.core_mut(1).halt();
        let cpu = &mut emu.core_mut(0).regs;
        cpu.set_pc(CODE);
        cpu.xpsr = 1 << 24;
        cpu.primask = 1;
        cpu.r[1] = words;
        cpu.r[2] = address;
        cpu.r[3] = 0xdead_beef;
        cpu.r[4] = entry | 1;
        cpu.r[5] = dest + (words - 1) * 4;
        cpu.r[14] = XIP_CTRL_BASE + 0x18;
        for _ in 0..1000 {
            emu.step().unwrap();
            if emu.core(0).regs.pc() == observe + 2 {
                return emu.core(0).regs.r[0];
            }
        }
        panic!("probe did not reach LDR");
    }

    #[test]
    fn xip_dma_matches_a2_instruction_fetch_contention() {
        for (dest, priority, stream, first_zero) in [
            (0x2008_0400, 0, Stream::Wide, 635),
            (DEST, 0, Stream::Wide, 630),
            (DEST + 8, 0, Stream::Wide, 631),
            (DEST, 1, Stream::Wide, 635),
            (DEST + 4, 1, Stream::Wide, 636),
            (DEST, DMA_WRITE, Stream::Wide, 630),
            (DEST, 0x1001, Stream::Wide, 630),
            (DEST, 0, Stream::Narrow, 635),
            (DEST, 0, Stream::UnalignedWide, 630),
            (DEST + 8, 1, Stream::UnalignedWide, 636),
        ] {
            for gap in [first_zero - 1, first_zero] {
                let count = observed(priority, dest, 16, COUNT, gap, stream);
                assert_eq!(
                    count == 0,
                    gap == first_zero,
                    "dest={dest:x} priority={priority:x} stream={stream:?} gap={gap} count={count}"
                );
            }
        }
    }

    #[test]
    fn cpu_and_dma_contending_for_the_same_word_see_the_granted_access() {
        let dest = 0x2008_0400;
        for (priority, old) in [(0, false), (1, true), (DMA_WRITE, false), (0x1001, false)] {
            assert_eq!(
                observed(priority, dest, 1, dest, 94, Stream::Wide) == 0xdead_beef,
                old
            );
            assert_eq!(observed(priority, dest, 1, dest, 95, Stream::Wide), 0);
        }
    }
}
