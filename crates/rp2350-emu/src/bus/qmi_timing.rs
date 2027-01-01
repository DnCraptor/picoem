//! QMI memory transfers, RP2350 DS-4 §12.14.2–3. Times are in clk_sys cycles.

use super::xip::XipTimingConfig;
use crate::peripherals::qmi::{
    M0_RFMT, M0_TIMING, M0_WFMT, M1_RFMT, M1_TIMING, M1_WFMT, Qmi, clock_divider, page_break_bytes,
};

const LINE_BYTES: u32 = 8;
const WORD_BYTES: u32 = 4;
const SELECT_UNIT: u32 = 64;
const CPU_ISSUE_CYCLES: u32 = 1;
const CPU_ACCESS_CYCLES: u32 = CPU_ISSUE_CYCLES + 1;
// DS-4 §4.4.3 includes the foreground completion clock in the nine-clock interval.
const STREAM_COOLDOWN: u64 = 9;

#[derive(Clone, Copy)]
struct TransferFormat {
    command: u32,
    byte: u32,
}

impl TransferFormat {
    fn decode(reg: u32, divider: u32) -> Self {
        let width = |shift: u32| ((reg >> shift) & 3).min(2);
        let prefix = (((reg >> 12) & 1) * 8) >> width(0);
        let address = 24 >> width(2);
        let suffix = (((reg >> 14) & 3) * 4) >> width(4);
        let dummy = (((reg >> 16) & 7) * 4) >> width(6);
        // DTR halves SCK. The prefix and dummy phases still use only rising edges.
        let dtr = reg >> 28 & 1;
        Self {
            command: (((prefix + dummy) << dtr) + address + suffix) * divider,
            byte: (8 >> width(8)) * divider,
        }
    }
}

#[derive(Clone, Copy)]
struct Window {
    read: TransferFormat,
    write: TransferFormat,
    divider: u32,
    sample: u32,
    setup: u32,
    hold: u32,
    deselect: u32,
    cooldown: u32,
    max_select: u32,
    page: u32,
}

impl Window {
    fn decode(reg: u32, read: u32, write: u32) -> Self {
        let divider = clock_divider(reg);
        let half = divider.div_ceil(2);
        let rx_delay = (reg >> 8) & 7;
        Self {
            read: TransferFormat::decode(read, divider),
            write: TransferFormat::decode(write, divider),
            divider,
            sample: (divider + rx_delay) / 2,
            setup: reg >> 25 & 1,
            hold: reg >> 23 & 3,
            deselect: half + (reg >> 12 & 31),
            cooldown: (reg >> 30) * SELECT_UNIT,
            max_select: (reg >> 17 & 63) * SELECT_UNIT,
            page: page_break_bytes(reg),
        }
    }

    // A2 DWT, relative to an SRAM access. Reads complete three cycles after the
    // last sample. A store retires with four bits still in the output shifter.
    fn cold(self, write: bool, bytes: u32) -> u32 {
        self.setup
            + if write {
                self.write.command + self.write.byte * bytes - self.write.byte / 2
            } else {
                self.read.command + self.read.byte * bytes - self.divider + self.sample + 3
            }
    }

    fn continued(self, write: bool, bytes: u32, master: Master) -> u32 {
        if write {
            let turnaround = 3u32.saturating_sub(self.write.byte / 2).max(1);
            self.write.byte * bytes + turnaround - u32::from(master == Master::Cpu)
        } else {
            let tail = (self.sample + 3).saturating_sub(self.divider);
            let data = self.read.byte * bytes;
            match master {
                Master::Cpu => data + tail,
                Master::Stream => data + tail.max(1),
                Master::Dma => data + tail + 1,
            }
        }
    }

    fn shifter_tail(self, write: bool) -> u32 {
        if write {
            self.write.byte / 2
        } else {
            self.divider.saturating_sub(self.sample + 2)
        }
    }

    fn chain_window(self, tail: u32, master: Master) -> u32 {
        if self.cooldown == 0 {
            return 0;
        }
        // On A2, if the shifter is still busy at retirement, even COOLDOWN
        // values 2 and 3 allow only one 64-clock interval after the last bit.
        let clocks = if tail == 0 {
            self.cooldown
        } else {
            SELECT_UNIT + tail
        };
        clocks - master.access_cycles()
    }

    fn recovery(self, write: bool, kept: bool, master: Master, tail: u32) -> u32 {
        let hold = self.hold.max(u32::from(kept));
        let remaining = if write {
            tail + 1 + hold
        } else {
            (tail + hold).max(if kept { 2 } else { 0 })
        };
        (self.deselect + remaining).saturating_sub(if write { 0 } else { master.access_cycles() })
    }
}

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Master {
    Cpu,
    Dma,
    Stream,
}

impl Master {
    fn read_pipeline(self) -> u32 {
        match self {
            Self::Cpu => 0,
            Self::Stream => 1,
            Self::Dma => 2,
        }
    }

    fn access_cycles(self) -> u32 {
        if self == Self::Cpu {
            CPU_ACCESS_CYCLES
        } else {
            0
        }
    }
}

struct Burst {
    master: Master,
    chip: usize,
    write: bool,
    next: u32,
    start: u64,
    ready: u64,
    hold_open: u32,
    tail: u32,
    release: u32,
}

pub(crate) struct QmiTiming {
    windows: [Window; 2],
    previous: Option<Burst>,
    pub(crate) cycle: u64,
}

impl QmiTiming {
    pub(super) fn new(qmi: &Qmi, cycle: u64) -> Self {
        let regs = qmi.regs();
        let reg = |offset: u32| regs[offset as usize / 4];
        Self {
            windows: [
                Window::decode(reg(M0_TIMING), reg(M0_RFMT), reg(M0_WFMT)),
                Window::decode(reg(M1_TIMING), reg(M1_RFMT), reg(M1_WFMT)),
            ],
            previous: None,
            cycle,
        }
    }

    pub(super) fn profile(&self, auto_qmi_timing: bool) -> XipTimingConfig {
        let [flash, ram] = self.windows;
        let next = |w: Window| {
            if w.cooldown == 0 {
                w.cold(false, LINE_BYTES)
            } else {
                w.continued(false, LINE_BYTES, Master::Cpu)
            }
        };
        XipTimingConfig {
            enabled: true,
            auto_qmi_timing,
            cs0_read_miss_cycles: flash.cold(false, LINE_BYTES),
            cs0_seq_read_miss_cycles: next(flash),
            cs1_read_miss_cycles: ram.cold(false, LINE_BYTES),
            cs1_seq_read_miss_cycles: next(ram),
            cs1_writeback_cycles: ram.cold(true, LINE_BYTES),
            cs0_uncached_read_cycles: flash.cold(false, WORD_BYTES),
            cs1_uncached_read_cycles: ram.cold(false, WORD_BYTES),
            cs1_uncached_write_cycles: ram.cold(true, WORD_BYTES),
            cs1_uncached_dma_seq_cycles_per_byte: ram.read.byte,
            cs0_pagebreak_bytes: flash.page,
            cs1_pagebreak_bytes: ram.page,
        }
    }

    pub(super) fn end_burst(&mut self) {
        self.previous = None;
    }

    pub(super) fn stream_word(&mut self, cs1: bool, address: u32) -> u32 {
        self.transfer(Master::Stream, cs1, address, WORD_BYTES, false)
    }

    pub(super) fn transfer(
        &mut self,
        master: Master,
        cs1: bool,
        address: u32,
        bytes: u32,
        write: bool,
    ) -> u32 {
        let chip = usize::from(cs1);
        let mut window = self.windows[chip];
        let mut start = self.cycle;
        let mut issue = start;
        let mut cost = window.cold(write, bytes) + u32::from(master == Master::Cpu && write);
        let mut arbitration = 0;
        if let Some(prev) = &self.previous {
            // The M33 can issue the next address in the data phase of a CPU access.
            let ready = prev.ready - u64::from(prev.master == Master::Cpu);
            let resume = master == Master::Stream && prev.master != Master::Stream;
            if resume {
                issue = issue.max(ready + STREAM_COOLDOWN - 1);
                arbitration = (issue - self.cycle) as u32;
            } else {
                issue = issue.max(ready);
            }
            let idle = issue - ready;
            let held = idle < u64::from(prev.hold_open);
            let continued = held && prev.chip == chip && prev.write == write && prev.next == address;
            let setup = if continued && write && master == Master::Cpu {
                CPU_ACCESS_CYCLES
            } else {
                1
            };
            let overlap = idle.min(u64::from(prev.tail.saturating_sub(setup))) as u32;
            if continued {
                start = prev.start;
                cost = window.continued(write, bytes, master) - overlap;
            } else {
                let slack = idle.saturating_sub(u64::from(prev.hold_open));
                // A2 writes can retire before the last bits leave the shifter.
                let release = match (prev.master, master, prev.write) {
                    (Master::Cpu, Master::Cpu, true) => prev.release.saturating_sub(CPU_ACCESS_CYCLES),
                    (Master::Cpu, Master::Cpu, false) => prev.release + CPU_ISSUE_CYCLES,
                    _ => prev.release,
                };
                let recovery = u64::from(release.saturating_sub(overlap)).saturating_sub(slack) as u32
                    + u32::from(resume && held);
                start = issue + u64::from(recovery);
                cost += recovery;
            }
        }
        let next = address + bytes;
        let ready = issue + u64::from(cost + master.access_cycles());
        let tail = window.shifter_tail(write);
        let mut hold_open = window.chain_window(tail, master);
        if window.page != 0 && next.is_multiple_of(window.page) {
            hold_open = 0;
        }
        if window.max_select != 0 && hold_open != 0 {
            let deadline = start + u64::from(window.max_select) + u64::from(!write || master == Master::Cpu);
            let pipeline = if write {
                if master == Master::Dma { tail } else { 0 }
            } else {
                master.read_pipeline()
            };
            let end = ready + u64::from(pipeline);
            // On A2, a read that ends exactly at MAX_SELECT keeps CS active
            // until both the shifter and the read pipeline finish.
            if end == deadline && !write {
                window.hold = window.hold.max(pipeline.saturating_sub(tail));
            }
            hold_open = hold_open.min(deadline.saturating_sub(end) as u32);
        }
        self.previous = Some(Burst {
            master,
            chip,
            write,
            next,
            start,
            ready,
            hold_open,
            tail: if hold_open != 0 { tail } else { 0 },
            release: window.recovery(write, hold_open != 0, master, tail),
        });
        // The DMA scheduler already accounts for the issue cycle.
        arbitration + cost.saturating_sub(u32::from(master == Master::Dma))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Bus;
    use crate::peripherals::qmi::QMI_BASE;

    const M1_READ: u32 = 0x612aa;
    const M1_WRITE: u32 = 0x12aa;

    fn timed_bus() -> Bus {
        let mut bus = Bus::new();
        bus.attach_flash(4096);
        bus.attach_psram(4096);
        bus.set_xip_timing(XipTimingConfig {
            auto_qmi_timing: true,
            ..Default::default()
        });
        bus
    }

    #[test]
    fn flash_changes_format_at_runtime() {
        let mut bus = timed_bus();
        for (format, divider, cycles) in [
            (0x01000, 4, [161, 193, 257, 385]),
            (0x21000, 4, [193, 225, 289, 417]),
            (0x492a8, 4, [89, 97, 113, 145]),
            (0x492a8, 11, [239, 261, 305, 393]),
        ] {
            bus.write32(QMI_BASE + M0_TIMING, divider, 0);
            bus.write32(QMI_BASE + M0_RFMT, format, 0);
            bus.write8(0x1800_0002, 0, 0);
            bus.reset_extra_wait_states();
            bus.read8(0x1400_0000, 0);
            assert_eq!(bus.take_extra_wait_states(), cycles[0]);
            bus.xip_cache.qmi.as_mut().unwrap().cycle += 2048;
            bus.read16(0x1400_0004, 0);
            assert_eq!(bus.take_extra_wait_states(), cycles[1]);
            bus.xip_cache.qmi.as_mut().unwrap().cycle += 2048;
            bus.read32(0x1400_0010, 0);
            assert_eq!(bus.take_extra_wait_states(), cycles[2]);
            bus.xip_cache.qmi.as_mut().unwrap().cycle += 2048;
            bus.read32(0x1000_0000, 0);
            assert_eq!(bus.take_extra_wait_states(), cycles[3]);
            bus.xip_cache.qmi.as_mut().unwrap().cycle += 2048;
            bus.read32(0x1000_0004, 0);
            assert_eq!(bus.take_extra_wait_states(), 0);
        }
    }

    #[test]
    fn chip_select_recovery_and_transfer_chaining_on_a2() {
        let mut bus = timed_bus();
        bus.write32(QMI_BASE + M1_RFMT, M1_READ, 0);
        bus.write32(QMI_BASE + M1_WFMT, M1_WRITE, 0);
        // The A2 interval includes the counter read, a port switch and DSB.
        let probe = 4;
        let single = probe + CPU_ISSUE_CYCLES;
        let pair = probe + 2 * CPU_ISSUE_CYCLES;
        for (reg, cold, adjacent, repeat, stores) in [
            (0x201e_2201, 30, 58, 58, 41),
            (0x601e_2201, 30, 42, 60, 31),
            (0x601e_2204, 95, 130, 191, 99),
            (0x607e_8604, 97, 134, 201, 99),
            (0x221e_2204, 96, 191, 191, 137),
            (0x219e_2204, 95, 192, 192, 138),
        ] {
            bus.write32(QMI_BASE + M1_TIMING, reg, 0);
            let timing = bus.xip_cache.qmi.as_mut().unwrap();
            let first = timing.transfer(Master::Cpu, true, 0, 4, false);
            assert_eq!(single + first, cold);
            assert_eq!(
                pair + first + timing.transfer(Master::Cpu, true, 4, 4, false),
                adjacent
            );
            timing.end_burst();
            assert_eq!(
                pair + timing.transfer(Master::Cpu, true, 0, 4, false)
                    + timing.transfer(Master::Cpu, true, 0, 4, false),
                repeat
            );
            timing.end_burst();
            assert_eq!(
                pair + timing.transfer(Master::Cpu, true, 0, 4, true)
                    + timing.transfer(Master::Cpu, true, 4, 4, true),
                stores
            );
        }
    }

    #[test]
    fn a2_chaining_stops_at_the_earlier_of_cooldown_and_max_select() {
        let mut bus = timed_bus();
        bus.write32(QMI_BASE + M1_RFMT, M1_READ, 0);
        bus.write32(QMI_BASE + M1_WFMT, M1_WRITE, 0);
        // A2 DWT pairs with one independent ADD.W per idle cycle.
        for (reg, write, cutoff) in [
            (0x6000_8004, false, 62),
            (0xa000_8004, false, 126),
            (0xe000_8004, false, 190),
            (0xe000_800b, false, 66),
            (0xe000_860b, false, 63),
            (0xe000_870b, false, 190),
            (0xa000_8004, true, 66),
            (0xa004_8004, false, 38),
            (0xa004_8604, false, 35),
            (0xa004_8004, true, 66),
            (0xa002_8002, true, 32),
        ] {
            bus.write32(QMI_BASE + M1_TIMING, reg, 0);
            let qmi = bus.xip_cache.qmi.as_mut().unwrap();
            let mut second_access = |idle: u32, address| {
                qmi.end_burst();
                let first = qmi.transfer(Master::Cpu, true, 0, 4, write);
                qmi.cycle += u64::from(first + CPU_ISSUE_CYCLES + idle);
                qmi.transfer(Master::Cpu, true, address, 4, write)
            };
            assert!(second_access(cutoff - 1, 4) < second_access(cutoff - 1, 0));
            assert_eq!(second_access(cutoff, 4), second_access(cutoff, 0));
        }
    }

    #[test]
    fn stream_resumes_after_foreground_xip() {
        let mut bus = timed_bus();
        bus.write32(QMI_BASE + M1_RFMT, M1_READ, 0);
        bus.write32(QMI_BASE + M1_TIMING, 0x601e_2201, 0);
        let qmi = bus.xip_cache.qmi.as_mut().unwrap();
        for (idle, next, cycles) in [(4, 4, 15), (8, 4, 11), (4, 0, 33), (8, 0, 29)] {
            qmi.end_burst();
            qmi.cycle = 0;
            assert_eq!(qmi.transfer(Master::Cpu, true, 0, 4, false), 25);
            qmi.cycle = 25 + u64::from(CPU_ISSUE_CYCLES) + idle;
            assert_eq!(qmi.stream_word(true, next), cycles);
        }
    }

    #[test]
    fn max_select_at_the_end_of_a_read_preserves_the_bus_hold() {
        let mut bus = timed_bus();
        bus.write32(QMI_BASE + M1_RFMT, M1_READ, 0);
        bus.write32(QMI_BASE + M1_TIMING, 0x6004_8604, 0);
        let qmi = bus.xip_cache.qmi.as_mut().unwrap();
        assert_eq!(qmi.stream_word(true, 0), 92);
        assert_eq!(qmi.stream_word(true, 4), 36);
        assert_eq!(qmi.stream_word(true, 8), 103);
        bus.write32(QMI_BASE + M1_TIMING, 0x6004_8404, 0);
        let qmi = bus.xip_cache.qmi.as_mut().unwrap();
        assert_eq!(qmi.transfer(Master::Dma, true, 0, 4, false), 90);
        assert_eq!(qmi.transfer(Master::Dma, true, 4, 4, false), 35);
        assert_eq!(qmi.transfer(Master::Dma, true, 8, 4, false), 102);
    }

    #[test]
    fn adjacent_addresses_need_a_live_burst() {
        let mut bus = timed_bus();
        bus.write32(QMI_BASE + M1_RFMT, M1_READ, 0);
        bus.write32(QMI_BASE + M1_TIMING, 0x601e_2204, 0);
        let qmi = bus.xip_cache.qmi.as_mut().unwrap();
        assert_eq!(qmi.transfer(Master::Cpu, true, 0x3f8, 4, false), 90);
        assert_eq!(qmi.transfer(Master::Cpu, true, 0x3fc, 4, false), 34);
        assert!(qmi.transfer(Master::Cpu, true, 0x400, 4, false) >= 90);
        qmi.cycle += 1024;
        assert_eq!(qmi.transfer(Master::Cpu, true, 0x404, 4, false), 90);
        bus.write32(QMI_BASE + M1_TIMING, 0x6002_2204, 0);
        let qmi = bus.xip_cache.qmi.as_mut().unwrap();
        assert_eq!(qmi.transfer(Master::Cpu, true, 0, 4, false), 90);
        assert!(qmi.transfer(Master::Cpu, true, 4, 4, false) >= 90);
    }

    #[test]
    fn zero_divider_and_dtr_keep_distinct_phase_lengths() {
        let mut bus = timed_bus();
        bus.write32(QMI_BASE + M1_TIMING, 0, 0);
        assert_eq!(
            bus.xip_cache.timing.cs1_read_miss_cycles,
            96 * 256 - 128 + 3
        );
        bus.write32(QMI_BASE + M1_TIMING, 0x201e_2201, 0);
        bus.write32(QMI_BASE + M1_RFMT, 1 << 28 | M1_READ, 0);
        assert_eq!(bus.xip_cache.timing.cs1_uncached_read_cycles, 33);
        bus.write32(QMI_BASE + M1_WFMT, M1_WRITE, 0);
        assert_eq!(bus.xip_cache.timing.cs1_uncached_write_cycles, 15);
        bus.write32(QMI_BASE + 0x2000 + M1_WFMT, 1 << 28, 0);
        assert_eq!(bus.xip_cache.timing.cs1_uncached_write_cycles, 17);
        bus.write8(QMI_BASE + M1_TIMING + 1, 0x12, 0);
        assert_eq!(bus.read32(QMI_BASE + M1_TIMING, 0), 0x1212_1212);
        bus.write16(QMI_BASE + M1_RFMT + 2, 0x9284, 0);
        assert_eq!(bus.read32(QMI_BASE + M1_RFMT, 0), 0x1004_9284);
    }
}
