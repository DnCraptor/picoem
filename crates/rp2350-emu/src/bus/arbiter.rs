//! Arbitration on the RP2350 SRAM banks (DS-4 §§2.1.1, 4.2 and 12.15.4).
use super::{Bus, SRAM_SIZE};
use crate::memory::bank_for_address;
use crate::peripherals::apply_alias_rmw;
use std::cmp::Reverse;

pub(crate) const BUSCTRL_BASE: u32 = 0x4006_8000;
const PRIORITY_MASK: u32 = 0x1111;
const DMA_READ: u32 = 1 << 8;
const DMA_WRITE: u32 = 1 << 12;

// Equal-priority requests rotate in this order on A2.
#[derive(Clone, Copy, Eq, PartialEq, Ord, PartialOrd)]
enum Port {
    Fetch(u8),
    Data(u8),
    DmaRead,
    DmaWrite,
}

impl Default for Port {
    fn default() -> Self {
        Self::Fetch(0)
    }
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

    fn high(&self, port: Port) -> bool {
        match port {
            Port::Fetch(core) | Port::Data(core) => self.cpu(usize::from(core)),
            Port::DmaRead => self.0 & DMA_READ != 0,
            Port::DmaWrite => self.0 & DMA_WRITE != 0,
        }
    }
}

#[derive(Default)]
pub(crate) struct SramArbiter {
    pub(crate) priority: Priority,
    pub(crate) active: bool,
    last: [Port; 10],
    fetch: [Option<u8>; 2],
    queued: [Option<u8>; 2],
    data: [Option<u8>; 2],
    narrow: u8,
    missed: u8,
    retryable: u8,
    retrying: u8,
    pub(super) retry: u8,
    stalls: u8,
}

impl SramArbiter {
    pub(crate) fn begin_cycle(&mut self, active: bool) {
        if !active {
            if self.active {
                *self = Self {
                    priority: self.priority,
                    ..Self::default()
                };
            }
            return;
        }
        self.active = true;
        // The next instruction is already buffered. Two narrow ones can hide the delay.
        self.stalls = self.missed & !self.narrow;
        for core in 0..2 {
            if let Some(bank) = self.fetch[core]
                && self.missed & (1 << core) == 0
            {
                self.last[usize::from(bank)] = Port::Fetch(core as u8);
                self.fetch[core] = self.queued[core].take();
            }
        }
        self.data = [None; 2];
        self.missed = 0;
        self.narrow = 0;
        self.retryable = 0;
        self.retrying = std::mem::take(&mut self.retry);
    }

    pub(super) fn hold(&mut self, core: u8) -> bool {
        if self.retryable & (1 << core) == 0 {
            return false;
        }
        self.retry |= 1 << core;
        true
    }

    pub(crate) fn stalls(&self) -> u8 {
        self.stalls & !self.retry
    }

    fn winner(&self, bank: u8, read: Option<u8>, write: Option<u8>) -> Port {
        let last = self.last[usize::from(bank)];
        [
            (Port::Fetch(0), self.fetch[0]),
            (Port::Fetch(1), self.fetch[1]),
            (Port::Data(0), self.data[0]),
            (Port::Data(1), self.data[1]),
            (Port::DmaRead, read),
            (Port::DmaWrite, write),
        ]
        .into_iter()
        .filter_map(|(port, target)| (target == Some(bank)).then_some(port))
        .max_by_key(|&port| {
            // A multi-register operation may already have committed other words.
            let committed = matches!(port, Port::Data(core) if self.retryable & (1 << core) == 0);
            (
                committed,
                self.priority.high(port),
                port > last,
                Reverse(port),
            )
        })
        .expect("bank has a requester")
    }

    pub(crate) fn dma_grants(&mut self, read: Option<u8>, write: Option<u8>) -> (bool, bool) {
        let mut reading = false;
        let mut writing = false;
        let mut resolved = 0u16;
        for bank in [read, write, self.data[0], self.data[1]]
            .into_iter()
            .flatten()
        {
            let bit = 1 << bank;
            if resolved & bit != 0 {
                continue;
            }
            resolved |= bit;
            let winner = self.winner(bank, read, write);
            self.last[usize::from(bank)] = winner;
            reading |= winner == Port::DmaRead;
            writing |= winner == Port::DmaWrite;
            for core in 0..2 {
                if self.fetch[core] == Some(bank) && winner != Port::Fetch(core as u8) {
                    self.missed |= 1 << core;
                }
            }
        }
        (reading, writing)
    }
}

impl Bus {
    pub(super) fn issue_sram(&mut self, core: u8, op: [u16; 2], lr: u32, target: bool) {
        let arbiter = &mut self.sram_arbiter;
        if !arbiter.active {
            return;
        }
        // A scalar transfer can be retried. Loading PC can unstack an exception.
        if crate::core::issue::scalar_transfer(op[0], op[1]) {
            arbiter.retryable |= 1 << core;
        }
        let i = usize::from(core);
        let pc = self.active_pc[i];
        if pc >> 28 != 2 || arbiter.retrying & (1 << core) != 0 {
            return;
        }
        let last = self.last_fetch_addr;
        let wide = last != pc;
        if !wide && pc & 2 != 0 {
            return;
        }
        if !wide {
            arbiter.narrow |= 1 << core;
        }
        let barrier = crate::core::issue::barrier(op[0], op[1]);
        // On A2 a barrier refreshes the next word before normal prefetch resumes.
        if barrier && let Some(bank) = bank_for_address(pc + 4) {
            arbiter.last[usize::from(bank)] = Port::Fetch(core);
        }
        // A2 fetches a return target early if BX LR shares the instruction word.
        const BX_LR: u16 = 0x4770;
        let next = last + 2;
        let offset = next & 0x00ff_ffff;
        let prefetch = if next & 2 != 0
            && offset + 1 < SRAM_SIZE as u32
            && self.memory.sram_read16(offset) == BX_LR
        {
            lr
        } else {
            let refill = target && wide && !barrier;
            (last & !3) + if refill { 4 } else { 8 }
        };
        let bank = bank_for_address(prefetch);
        if arbiter.fetch[i].is_some() {
            arbiter.queued[i] = bank;
        } else {
            arbiter.fetch[i] = bank;
        }
    }

    pub(super) fn sram_wait(&mut self, address: u32, core: u8) -> bool {
        let arbiter = &mut self.sram_arbiter;
        if !arbiter.active {
            return false;
        }
        let Some(bank) = bank_for_address(address) else {
            return false;
        };
        let data = Port::Data(core);
        let Some((read, write)) = self.dma.sram_ports() else {
            if arbiter.retryable & (1 << core) != 0
                && arbiter.fetch[usize::from(core)] == Some(bank)
            {
                arbiter.data[usize::from(core)] = Some(bank);
                if arbiter.winner(bank, None, None) != data {
                    return arbiter.hold(core);
                }
                arbiter.missed |= 1 << core;
            }
            arbiter.last[usize::from(bank)] = data;
            return false;
        };
        arbiter.data[usize::from(core)] = Some(bank);
        if arbiter.retryable & (1 << core) == 0 || arbiter.winner(bank, read, write) == data {
            arbiter.retryable &= !(1 << core);
            return false;
        }
        arbiter.hold(core)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::{RESET_BUSCTRL, RESET_DMA, XIP_CTRL_BASE};
    use crate::dma::DMA_BASE;
    use crate::dreq::{DREQ_FORCE, DREQ_XIP_STREAM};
    use crate::peripherals::qmi::{M1_RFMT, M1_TIMING, QMI_BASE};
    use crate::{Emulator, EmulatorBuilder, ExecutionModel, XipTimingConfig};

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
    const CTRL_TRIG: u32 = DMA_BASE + 12;
    const INTR: u32 = DMA_BASE + 0x400;
    const CHAN_ABORT: u32 = DMA_BASE + 0x464;
    const DEST: u32 = 0x2006_4000;

    fn timed_dma(priority: u32) -> Emulator {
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
        emu.core_mut(1).halt();
        emu
    }

    const COPY_CTRL: u32 = 1 | (2 << 2) | (1 << 4) | (1 << 6) | ((DREQ_FORCE as u32) << 17);
    const LOW: u32 = 0x2001_2000;
    const SCRATCH: u32 = 0x2008_0200;

    fn sram_copy(priority: u32, src: u32, dst: u32, count: u32) -> Emulator {
        let mut emu = timed_dma(priority);
        emu.mmio_write32(DMA_BASE, src);
        emu.mmio_write32(DMA_BASE + 4, dst);
        emu.mmio_write32(COUNT, count);
        emu
    }

    #[test]
    fn copy_addresses_and_count_retire_together_on_a2() {
        let cases: &[(u32, u32, u32, &[u32])] = &[
            (0, LOW, LOW + 256, &[0, 0, 0, 0, 1, 2, 3, 4, 5, 6]),
            (0, LOW, LOW + 264, &[0, 0, 0, 0, 0, 1, 2, 3, 4, 5]),
            (0, SCRATCH, SCRATCH + 256, &[0, 0, 0, 0, 1, 1, 2, 2, 3, 3]),
            (
                DMA_READ,
                SCRATCH,
                SCRATCH + 256,
                &[0, 0, 0, 0, 0, 0, 0, 1, 2, 2, 2, 3, 4],
            ),
            (
                DMA_WRITE,
                SCRATCH,
                SCRATCH + 256,
                &[0, 0, 0, 0, 1, 2, 2, 2, 3, 4],
            ),
        ];
        for &(priority, src, dst, retired) in cases {
            let mut emu = sram_copy(priority, src, dst, 16);
            emu.core_mut(0).halt();
            emu.mmio_write32(CTRL_TRIG, COPY_CTRL);
            // The first LDR can issue one clock after STR.W triggers DMA.
            emu.step().unwrap();
            for &words in retired {
                assert_eq!(emu.mmio_read32(COUNT), 16 - words);
                assert_eq!(emu.mmio_read32(DMA_BASE), src + 4 * words);
                assert_eq!(emu.mmio_read32(DMA_BASE + 4), dst + 4 * words);
                assert_eq!(emu.mmio_read32(INTR), 0);
                emu.step().unwrap();
            }
            emu.run(40).unwrap();
            assert_eq!(emu.mmio_read32(COUNT), 0);
            assert_eq!(emu.mmio_read32(INTR), 1);
        }
    }

    #[test]
    fn overlapping_copy_preserves_the_words_read_ahead() {
        for (src, priority, repeats) in [
            (LOW, 0, 16),
            (SCRATCH, 0, 2),
            (SCRATCH, DMA_READ, 16),
            (SCRATCH, DMA_WRITE, 2),
        ] {
            let dst = src + 8;
            let mut emu = sram_copy(priority, src, dst, 16);
            emu.core_mut(0).halt();
            for i in 0..16 {
                emu.poke(src + 4 * i, i);
            }
            emu.mmio_write32(CTRL_TRIG, COPY_CTRL);
            emu.run(48).unwrap();
            for i in 0..16 {
                assert_eq!(emu.peek(dst + 4 * i), i % repeats);
            }
        }
    }

    #[test]
    fn abort_discards_buffered_copy_data() {
        let mut emu = sram_copy(0, LOW, SCRATCH, 4);
        emu.core_mut(0).halt();
        emu.poke(LOW, 42);
        emu.mmio_write32(CTRL_TRIG, COPY_CTRL);
        emu.run(4).unwrap();
        emu.mmio_write32(CHAN_ABORT, 1);
        emu.run(12).unwrap();
        assert_eq!(emu.peek(SCRATCH), 0);
        assert_eq!(emu.mmio_read32(INTR), 0);
        emu.poke(LOW, 43);
        emu.mmio_write32(CTRL_TRIG, COPY_CTRL);
        emu.run(12).unwrap();
        assert_eq!(emu.peek(SCRATCH), 43);
    }

    fn race_copy(emu: &mut Emulator, adds: usize, access: &[u8], address: u32, lr: u32) {
        // DSB, STR.W r1,[r0], a variable number of ADD.W instructions, then the access.
        let mut program = vec![0xbf, 0xf3, 0x4f, 0x8f, 0xc0, 0xf8, 0, 0x10];
        program.extend([0x00, 0xf1, 1, 0x00].repeat(adds));
        program.extend_from_slice(access);
        let stop = CODE + program.len() as u32;
        program.extend_from_slice(&[0x70, 0x47]); // BX LR
        emu.load_image(CODE, &program);
        let cpu = &mut emu.core_mut(0).regs;
        cpu.set_pc(CODE);
        cpu.xpsr = 1 << 24;
        cpu.primask = 1;
        cpu.r[0] = CTRL_TRIG;
        cpu.r[1] = COPY_CTRL;
        cpu.r[2] = address;
        cpu.r[3] = 43;
        cpu.r[14] = lr;
        for _ in 0..32 {
            emu.step().unwrap();
            if emu.core(0).regs.pc() == stop {
                return;
            }
        }
        panic!("copy probe did not finish");
    }

    #[test]
    fn losing_store_retries_without_double_writeback() {
        for (priority, expected) in [(1, 43), (DMA_READ, 42)] {
            let mut emu = sram_copy(priority, LOW, SCRATCH, 1);
            emu.poke(LOW, 42);
            // STR.W r3,[r2],#4 competes with the first DMA read.
            race_copy(&mut emu, 1, &[0x42, 0xf8, 0x04, 0x3b], LOW, CODE | 1);
            assert_eq!(emu.core(0).regs.r[2], LOW + 4);
            assert_eq!(emu.core(0).counters.sram_writes, 1);
            assert_eq!(emu.peek(LOW), 43);
            emu.core_mut(0).halt();
            emu.run(8).unwrap();
            assert_eq!(emu.peek(SCRATCH), expected);
        }
    }

    #[test]
    fn return_prefetch_competes_with_a_scalar_load() {
        let dst = DEST + 8;
        let src = 0x2006_1008;
        for (return_offset, expected) in [(0, 0), (4, 0), (8, 42), (12, 0)] {
            let mut emu = sram_copy(DMA_WRITE, src, dst, 1);
            emu.poke(src, 42);
            // LDR r0,[r2] and BX LR share a fetch word.
            race_copy(&mut emu, 2, &[0x10, 0x68], dst, CODE + return_offset + 1);
            assert_eq!(emu.core(0).regs.r[0], expected);
            assert_eq!(emu.core(0).counters.sram_reads, 1);
        }
    }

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
        let mut emu = timed_dma(priority);
        emu.mmio_write32(XIP_CTRL_BASE + 0x14, 0x1100_0000);
        emu.mmio_write32(DMA_BASE, 0x5050_0000);
        emu.mmio_write32(DMA_BASE + 4, dest);
        emu.mmio_write32(COUNT, words);
        let control = 1 | (2 << 2) | (1 << 6) | ((DREQ_XIP_STREAM as u32) << 17);
        emu.mmio_write32(CTRL_TRIG, control);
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
