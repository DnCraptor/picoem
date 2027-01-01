//! RP2350 XIP cache, QMI CS1 PSRAM aperture, and configurable wait-state model.
//!
//! Models the RP2350 16 KiB 2-way set-associative XIP cache (1024 sets x 2 ways x
//! 8-byte lines, datasheet §4.4) across CS0 flash (`0x10..` cached / `0x14..`
//! uncached) and CS1 PSRAM (`0x11..` cached / `0x15..` uncached), plus XIP_CTRL
//! (`0x400C_8000`) hit/access counters and `0x18..0x1B` cache maintenance.
//!
//! Timing penalties are opt-in via [`XipTimingConfig`] (disabled by default) so
//! existing single-cycle oracle tests keep identical cycle counts until a caller
//! enables external-memory latency modeling.

use super::qmi_timing::{Master, QmiTiming};
use crate::peripherals::qmi::{clock_divider, page_break_bytes};
use std::sync::OnceLock;

/// XIP_CTRL peripheral base address (RP2350 datasheet §4.4.5).
pub const XIP_CTRL_BASE: u32 = 0x400C_8000;

/// Maximum QMI CS0/CS1 window size (16 MiB each).
pub const QMI_WINDOW_SIZE: usize = 16 * 1024 * 1024;

const XIP_CACHE_SETS: usize = 1024;
const XIP_LINE_SHIFT: u32 = 3; // 8-byte cache lines
const XIP_SET_MASK: usize = XIP_CACHE_SETS - 1;
const INVALID_TAG: u32 = u32::MAX;
const CS1: u32 = 1 << 24;
const WRITABLE_M1: u32 = 1 << 11;

// Calibrated against RP2350 A2 at 504 MHz (flash CLKDIV=11 with 0xEB QSPI
// m0_rfmt=0x000492A8, and QPI PSRAM CLKDIV=4 and 6 with 0xEB/0x38, 6 dummy cycles).
const XIP_BUS_OVERHEAD: u32 = 3;
const LINE_DATA_CYCLES: u32 = 16;
const FLASH_LINE_CYCLES: u32 = 36;
const PSRAM_READ_LINE_CYCLES: u32 = 30;
const PSRAM_WRITE_LINE_CYCLES: u32 = 24;
const FLASH_UNCACHED_READ_CYCLES: u32 = 28;
const PSRAM_UNCACHED_READ_CYCLES: u32 = 22;
const PSRAM_UNCACHED_WRITE_CYCLES: u32 = 16;

/// Configurable extra wait states (beyond the 1-cycle baseline) for RP2350 QMI
/// CS0 (flash) and CS1 (PSRAM) transfers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct XipTimingConfig {
    /// Master enable. When `false`, all XIP/CS1 accesses incur 0 extra wait states.
    pub enabled: bool,
    /// Follow the QMI timing and read/write format registers in the serial runtime.
    pub auto_qmi_timing: bool,
    /// Extra cycles for a cold CS0 flash 8-byte cache-line fill.
    pub cs0_read_miss_cycles: u32,
    /// Extra cycles for a sequential CS0 line fill while QMI COOLDOWN keeps CSn low.
    /// Zero falls back to `cs0_read_miss_cycles`.
    pub cs0_seq_read_miss_cycles: u32,
    /// Extra cycles for a cold CS1 PSRAM 8-byte cache-line fill.
    pub cs1_read_miss_cycles: u32,
    /// Extra cycles for a sequential CS1 line fill while QMI COOLDOWN keeps CSn low.
    /// Zero falls back to `cs1_read_miss_cycles`.
    pub cs1_seq_read_miss_cycles: u32,
    /// Extra cycles when evicting a dirty CS1 PSRAM cache line (write-back).
    pub cs1_writeback_cycles: u32,
    /// Extra cycles for an uncached CS0 flash read (`0x14..`).
    pub cs0_uncached_read_cycles: u32,
    /// Extra cycles for an uncached CS1 PSRAM read (`0x15..`).
    pub cs1_uncached_read_cycles: u32,
    /// Extra cycles for an uncached CS1 PSRAM write (`0x15..`).
    pub cs1_uncached_write_cycles: u32,
    /// Extra cycles for each byte of a sequential DMA access to uncached CS1 PSRAM.
    /// The first access of a run pays the full command cost above.
    pub cs1_uncached_dma_seq_cycles_per_byte: u32,
    /// CS0 QMI PAGEBREAK boundary in bytes (0 = no page break; 256, 1024, or 4096).
    pub cs0_pagebreak_bytes: u32,
    /// CS1 QMI PAGEBREAK boundary in bytes (0 = no page break; 256, 1024, or 4096).
    pub cs1_pagebreak_bytes: u32,
}

impl XipTimingConfig {
    /// Decode RP2350 QMI `M0_TIMING` and `M1_TIMING` bitfields (§12.14.3):
    /// `CLKDIV` [7:0], `RXDELAY` [10:8], `MIN_DESELECT` [16:12],
    /// `PAGEBREAK` [29:28], and `COOLDOWN` [31:30].
    ///
    /// This fixed profile assumes standard QSPI
    /// flash (`0xEB`, 1-bit prefix, 4 dummy cycles) and QPI PSRAM (`0xEB`/`0x38`,
    /// 6 dummy cycles). For firmware that programs the QMI registers, use
    /// `auto_qmi_timing` to track the actual formats and time between transfers.
    pub fn from_qmi_timing(m0_timing: u32, m1_timing: u32) -> Self {
        let decode = |reg: u32| -> (u32, u32, u32, u32, bool) {
            let clkdiv = clock_divider(reg);
            let rxdelay_sys = ((reg >> 8) & 7).div_ceil(2);
            let min_deselect_sys = ((reg >> 12) & 0x1f) + 1;
            let pagebreak = page_break_bytes(reg);
            let cooldown = ((reg >> 30) & 0x3) != 0;
            (clkdiv, rxdelay_sys, min_deselect_sys, pagebreak, cooldown)
        };
        let (d0, rx0, desel0, pb0, cd0) = decode(m0_timing);
        let (d1, rx1, desel1, pb1, cd1) = decode(m1_timing);
        let cs0_cold = FLASH_LINE_CYCLES * d0 + rx0 + desel0 + XIP_BUS_OVERHEAD;
        let cs1_cold = PSRAM_READ_LINE_CYCLES * d1 + rx1 + desel1 + XIP_BUS_OVERHEAD;
        let cs0_seq = if cd0 {
            LINE_DATA_CYCLES * d0 + XIP_BUS_OVERHEAD
        } else {
            cs0_cold
        };
        let cs1_seq = if cd1 {
            LINE_DATA_CYCLES * d1 + XIP_BUS_OVERHEAD
        } else {
            cs1_cold
        };
        Self {
            enabled: true,
            auto_qmi_timing: false,
            cs0_read_miss_cycles: cs0_cold,
            cs0_seq_read_miss_cycles: cs0_seq,
            cs1_read_miss_cycles: cs1_cold,
            cs1_seq_read_miss_cycles: cs1_seq,
            cs1_writeback_cycles: PSRAM_WRITE_LINE_CYCLES * d1 + desel1 + XIP_BUS_OVERHEAD,
            cs0_uncached_read_cycles: FLASH_UNCACHED_READ_CYCLES * d0
                + rx0
                + desel0
                + XIP_BUS_OVERHEAD,
            cs1_uncached_read_cycles: PSRAM_UNCACHED_READ_CYCLES * d1
                + rx1
                + desel1
                + XIP_BUS_OVERHEAD,
            cs1_uncached_write_cycles: PSRAM_UNCACHED_WRITE_CYCLES * d1 + desel1,
            // One byte takes 8 bits on a 4-bit QPI bus, so 2 QMI clocks.
            cs1_uncached_dma_seq_cycles_per_byte: 2 * d1,
            cs0_pagebreak_bytes: pb0,
            cs1_pagebreak_bytes: pb1,
        }
    }

    /// Derive baseline wait states directly from CPU (`sys_clk_hz`) and target
    /// external QSPI flash (`flash_hz`) and QPI PSRAM (`psram_hz`) clock rates.
    pub fn from_clocks(sys_clk_hz: u32, flash_hz: u32, psram_hz: u32) -> Self {
        let sys = sys_clk_hz.max(1);
        let d0 = sys.div_ceil(flash_hz.max(1)).clamp(1, 256);
        let d1 = sys.div_ceil(psram_hz.max(1)).clamp(1, 256);
        let desel_18ns = |div: u32| -> u32 {
            ((18u64 * sys as u64).div_ceil(1_000_000_000) as u32)
                .saturating_sub(div.div_ceil(2))
                .clamp(1, 32)
                - 1
        };
        let rxdelay = (((12u64 * sys as u64) / 1_000_000_000) as u32).min(7);
        let pack = |div: u32, pagebreak_code: u32| -> u32 {
            (div & 0xFF)
                | ((rxdelay & 0x7) << 8)
                | ((desel_18ns(div) & 0x1F) << 12)
                | ((pagebreak_code & 0x3) << 28)
                | (1u32 << 30)
        };
        Self::from_qmi_timing(pack(d0, 0), pack(d1, 2))
    }
}

#[derive(Clone, Copy, Debug)]
struct CacheWay {
    tag: u32,
    data: [u8; 8],
    /// Byte offset on the CS1 chip after QMI translation and address wrapping.
    psram_base: Option<usize>,
    dirty: bool,
    pinned: bool,
}

impl CacheWay {
    const EMPTY: Self = Self {
        tag: INVALID_TAG,
        data: [0; 8],
        psram_base: None,
        dirty: false,
        pinned: false,
    };

    fn copy_to(&self, memory: &mut [u8]) {
        if let Some(base) = self.psram_base {
            let len = (memory.len() - base).min(8);
            memory[base..base + len].copy_from_slice(&self.data[..len]);
        }
    }
}

/// Decoded sub-region inside the `0x1000_0000..0x1FFF_FFFF` XIP address space.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum XipRegion {
    /// `0x1000_0000..0x10FF_FFFF` — CS0 flash, cached.
    Cs0Cached(u32),
    /// `0x1100_0000..0x11FF_FFFF` — CS1 PSRAM, cached.
    Cs1Cached(u32),
    /// `0x1400_0000..0x14FF_FFFF` — CS0 flash, uncached (no-alloc).
    Cs0Uncached(u32),
    /// `0x1500_0000..0x15FF_FFFF` — CS1 PSRAM, uncached (no-alloc).
    Cs1Uncached(u32),
    /// `0x1800_0000..0x1BFF_FFFF` — Cache maintenance aperture.
    Maintenance(u32),
    /// `0x1C00_0000..0x1CFF_FFFF` — CS0 flash, uncached, past the QMI's
    /// address translation: the bootrom looks for images here.
    Cs0Untranslated(u32),
    /// `0x1D00_0000..0x1DFF_FFFF` — CS1 PSRAM, the same.
    Cs1Untranslated(u32),
}

impl XipRegion {
    /// Return `(offset, is_cs1, cached)` for data/instruction XIP accesses.
    #[inline]
    pub fn access(self) -> Option<(u32, bool, bool)> {
        match self {
            Self::Cs0Cached(off) => Some((off, false, true)),
            Self::Cs1Cached(off) => Some((off, true, true)),
            Self::Cs0Uncached(off) => Some((off, false, false)),
            Self::Cs1Uncached(off) => Some((off, true, false)),
            Self::Cs0Untranslated(off) => Some((off, false, false)),
            Self::Cs1Untranslated(off) => Some((off, true, false)),
            Self::Maintenance(_) => None,
        }
    }

    /// The QMI's `ATRANS` registers have a say in where the access goes.
    #[inline]
    pub fn is_translated(self) -> bool {
        !matches!(self, Self::Cs0Untranslated(_) | Self::Cs1Untranslated(_))
    }
}

/// Classify a non-XIP-SRAM address in region `0x1`.
#[inline]
pub fn decode_xip_region(addr: u32) -> Option<XipRegion> {
    let sub = (addr >> 24) & 0xF;
    let offset = addr & 0x00FF_FFFF;
    match sub {
        0x0 => Some(XipRegion::Cs0Cached(offset)),
        0x1 => Some(XipRegion::Cs1Cached(offset)),
        0x4 => Some(XipRegion::Cs0Uncached(offset)),
        0x5 => Some(XipRegion::Cs1Uncached(offset)),
        0x8..=0xB => Some(XipRegion::Maintenance(addr & 0x03FF_FFFF)),
        0xC => Some(XipRegion::Cs0Untranslated(offset)),
        0xD => Some(XipRegion::Cs1Untranslated(offset)),
        _ => None,
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Cs1 {
    Connected,
    Open { quad: bool },
}

impl Cs1 {
    pub(super) fn read(self, bytes: &mut [u8], psram: &[u8], address: usize) {
        match self {
            Self::Connected => bytes.copy_from_slice(&psram[address..address + bytes.len()]),
            // A2, 126 MHz: the undriven quad bus retains the final address nibble.
            Self::Open { quad: true } => bytes.fill((address as u8 & 15) * 0x11),
            Self::Open { quad: false } => bytes.fill(0),
        }
    }
}

/// RP2350 16 KiB 2-way set-associative XIP cache and `XIP_CTRL` state.
pub struct XipCache {
    pub(super) cs1: Cs1,
    pub(super) master: Master,
    pub(crate) qmi: Option<QmiTiming>,
    ways: Box<[[CacheWay; 2]]>,
    replacement: u32,
    /// Host snapshots include dirty writes without changing what the QMI sees.
    host_view: OnceLock<Vec<u8>>,
    /// `XIP_CTRL.CTRL` register (bits 0..1 enable caching, bit 11 enables CS1 writes).
    ctrl: u32,
    ctr_hit: u32,
    ctr_acc: u32,
    dirty_evictions: u64,
    /// Last QMI line-fill `(is_cs1, line_base_offset)` for COOLDOWN sequential burst tracking.
    last_read_line: Option<(bool, u32)>,
    pending_store: Option<(u32, u64)>,
    pub timing: XipTimingConfig,
}

impl XipCache {
    pub fn new() -> Self {
        Self {
            cs1: Cs1::Connected,
            master: Master::Cpu,
            qmi: None,
            ways: vec![[CacheWay::EMPTY; 2]; XIP_CACHE_SETS].into_boxed_slice(),
            replacement: 1,
            host_view: OnceLock::new(),
            // Default post-bootrom: EN_SECURE | EN_NONSECURE | WRITABLE_M1.
            ctrl: (1 << 0) | (1 << 1) | (1 << 11),
            ctr_hit: 0,
            ctr_acc: 0,
            dirty_evictions: 0,
            last_read_line: None,
            pending_store: None,
            timing: XipTimingConfig::default(),
        }
    }

    #[inline]
    pub fn cache_enabled(&self) -> bool {
        (self.ctrl & 0x3) != 0
    }

    #[inline]
    pub fn ctr_hit(&self) -> u32 {
        self.ctr_hit
    }

    #[inline]
    pub fn ctr_acc(&self) -> u32 {
        self.ctr_acc
    }

    #[inline]
    pub fn dirty_evictions(&self) -> u64 {
        self.dirty_evictions
    }

    pub(crate) fn reset_control(&mut self) {
        const XIP_CTRL_RESET: u32 = 0x83;
        self.ctrl = XIP_CTRL_RESET;
        self.pending_store = None;
    }

    pub fn reset_counters(&mut self) {
        self.ctr_hit = 0;
        self.ctr_acc = 0;
        self.dirty_evictions = 0;
    }

    pub fn flush_all(&mut self) {
        for set in self.ways.iter_mut() {
            *set = [CacheWay::EMPTY; 2];
        }
        self.replacement = 1;
        if let Some(qmi) = &mut self.qmi {
            qmi.end_burst();
        }
        self.host_view.take();
        self.last_read_line = None;
        self.pending_store = None;
    }

    pub(super) fn cs1_writable(&self) -> bool {
        self.ctrl & WRITABLE_M1 != 0
    }

    pub(super) fn psram_view<'a>(&'a self, psram: &'a [u8]) -> &'a [u8] {
        if let Some(view) = self.host_view.get() {
            return view;
        }
        if !self.ways.iter().flatten().any(|line| line.dirty) {
            return psram;
        }
        // Materialise the host view once. Subsequent writes update it in place.
        self.host_view.get_or_init(|| {
            let mut view = psram.to_vec();
            for line in self.ways.iter().flatten().filter(|line| line.dirty) {
                line.copy_to(&mut view);
            }
            view
        })
    }

    fn refresh_host_line(&mut self, base: usize, psram: &[u8]) {
        let Some(view) = self.host_view.get_mut() else {
            return;
        };
        let end = (base + 8).min(psram.len());
        view[base..end].copy_from_slice(&psram[base..end]);
        // ATRANS preserves the offset within a 4 KiB page. Only two sets can
        // contain this chip line unless a smaller attached chip wraps earlier.
        let page = if psram.len().is_power_of_two() {
            psram.len().min(4096)
        } else {
            4096
        };
        let stride = (page / 8).max(1);
        for set in self.ways[(base / 8) % stride..].iter().step_by(stride) {
            for line in set {
                if line.dirty && line.psram_base == Some(base) {
                    line.copy_to(view);
                }
            }
        }
    }

    /// Host writes can change any byte, so preserve dirty data and retire the CS1 lines.
    pub(super) fn prepare_host_write(&mut self, psram: &mut [u8]) {
        for line in self.ways.iter_mut().flatten() {
            if line.psram_base.is_some() {
                if line.dirty {
                    line.copy_to(psram);
                }
                *line = CacheWay::EMPTY;
            }
        }
        self.host_view.take();
        self.last_read_line = None;
        self.pending_store = None;
    }

    /// Account for a read access without an attached memory.
    pub fn access_read(&mut self, offset: u32, is_cs1: bool, cached: bool) -> u32 {
        let address = offset | if is_cs1 { CS1 } else { 0 };
        self.access(address, offset as usize, cached, false, 4, &mut [])
            .0
    }

    /// Account for a CS1 write without an attached memory.
    pub fn access_write_cs1(&mut self, offset: u32, cached: bool) -> u32 {
        self.access(offset | CS1, offset as usize, cached, true, 4, &mut [])
            .0
    }

    /// Return an optional cached payload. Ordinary CS0 reads still use the flash model.
    pub(super) fn read(
        &mut self,
        address: u32,
        physical: usize,
        cached: bool,
        width: u32,
        psram: &mut [u8],
    ) -> (u32, Option<[u8; 8]>) {
        let (wait, slot) = self.access(address, physical, cached, false, width, psram);
        let data = slot.and_then(|(set, way)| {
            let line = &self.ways[set][way];
            (line.psram_base.is_some() || line.pinned).then_some(line.data)
        });
        (wait, data)
    }

    pub(super) fn write_cs1(
        &mut self,
        address: u32,
        physical: usize,
        cached: bool,
        bytes: &[u8],
        psram: &mut [u8],
    ) -> u32 {
        let (wait, slot) = self.access(address, physical, cached, true, bytes.len() as u32, psram);
        if let Some((set, way)) = slot {
            let line = &mut self.ways[set][way];
            let start = physical & 7;
            line.data[start..start + bytes.len()].copy_from_slice(bytes);
            if !line.pinned {
                line.psram_base = Some(physical & !7);
            }
        } else if self.cs1 == Cs1::Connected {
            psram[physical..physical + bytes.len()].copy_from_slice(bytes);
        }
        self.refresh_host_line(physical & !7, psram);
        wait
    }

    fn direct_wait(&mut self, cs1: bool, physical: usize, width: u32, write: bool) -> u32 {
        self.last_read_line = None;
        if let Some(qmi) = &mut self.qmi {
            qmi.transfer(self.master, cs1, physical as u32, width, write)
        } else if !self.timing.enabled {
            0
        } else if !cs1 {
            self.timing.cs0_uncached_read_cycles
        } else if write {
            self.timing.cs1_uncached_write_cycles
        } else {
            self.timing.cs1_uncached_read_cycles
        }
    }

    fn access(
        &mut self,
        address: u32,
        physical: usize,
        cached: bool,
        write: bool,
        width: u32,
        psram: &mut [u8],
    ) -> (u32, Option<(usize, usize)>) {
        let cs1 = address & CS1 != 0;
        if !cached || !self.cache_enabled() {
            return (self.direct_wait(cs1, physical, width, write), None);
        }
        if !self.timing.enabled && psram.is_empty() {
            return (0, None);
        }

        let set = Self::set_index(address);
        let tag = address & !7;
        if self.timing.enabled {
            self.ctr_acc = self.ctr_acc.saturating_add(1);
        }
        for way in 0..2 {
            let line = &mut self.ways[set][way];
            if line.tag == tag {
                if self.timing.enabled {
                    self.ctr_hit = self.ctr_hit.saturating_add(1);
                }
                let mut wait = 0;
                if cs1 && self.master == Master::Cpu && !line.pinned && let Some(qmi) = &self.qmi {
                    if write {
                        wait = u32::from(!line.dirty);
                        // Only an immediate read of the same eight-byte line waits.
                        self.pending_store = Some((tag, qmi.cycle.wrapping_add(1)));
                    } else if self.pending_store == Some((tag, qmi.cycle)) {
                        self.pending_store = None;
                        wait = 1;
                    }
                }
                line.dirty |= write && !line.pinned;
                return (wait, Some((set, way)));
            }
        }

        let way = self.victim(set);
        if self.ways[set][way].pinned {
            return (self.direct_wait(cs1, physical, width, write), None);
        }
        let dirty = self.ways[set][way].dirty;
        let mut wait = self.clean(set, way, psram);
        let mut line = CacheWay {
            tag,
            dirty: write,
            ..CacheWay::EMPTY
        };
        if cs1 && !psram.is_empty() {
            let base = physical & !7;
            let len = (psram.len() - base).min(8);
            self.cs1.read(&mut line.data[..len], psram, base);
            line.psram_base = Some(base);
        }
        self.ways[set][way] = line;

        let line_base = (physical as u32) & !7;
        if let Some(qmi) = &mut self.qmi {
            wait += qmi.transfer(self.master, cs1, line_base, 8, false);
            wait += u32::from(write && self.master == Master::Cpu);
        } else if self.timing.enabled {
            let (cold, sequential, page) = if cs1 {
                (
                    self.timing.cs1_read_miss_cycles,
                    self.timing.cs1_seq_read_miss_cycles,
                    self.timing.cs1_pagebreak_bytes,
                )
            } else {
                (
                    self.timing.cs0_read_miss_cycles,
                    self.timing.cs0_seq_read_miss_cycles,
                    self.timing.cs0_pagebreak_bytes,
                )
            };
            let continues = !dirty
                && self.last_read_line.is_some_and(|(chip, prev)| {
                    chip == cs1
                        && line_base == prev + 8
                        && (page == 0 || line_base / page == prev / page)
                });
            wait += if continues && sequential != 0 {
                sequential
            } else {
                cold
            };
            self.last_read_line = Some((cs1, line_base));
        }
        (wait, Some((set, way)))
    }

    fn victim(&mut self, set: usize) -> usize {
        if let Some(invalid) = self.ways[set]
            .iter()
            .position(|line| line.tag == INVALID_TAG)
        {
            return invalid;
        }
        // DS-4 section 4.4.1.3 specifies random replacement. The seed and victim
        // sequence approximate the hardware and keep emulation reproducible.
        self.replacement ^= self.replacement << 13;
        self.replacement ^= self.replacement >> 17;
        self.replacement ^= self.replacement << 5;
        (self.replacement >> 31) as usize
    }

    fn clean(&mut self, set: usize, way: usize, psram: &mut [u8]) -> u32 {
        let line = &mut self.ways[set][way];
        if !line.dirty {
            return 0;
        }
        if self.cs1 == Cs1::Connected {
            line.copy_to(psram);
        }
        line.dirty = false;
        let base = line.psram_base;
        if let Some(base) = base {
            self.refresh_host_line(base, psram);
        }
        self.last_read_line = None;
        if self.timing.enabled {
            self.dirty_evictions += 1;
            if let (Some(qmi), Some(base)) = (&mut self.qmi, base) {
                return qmi.transfer(self.master, true, base as u32, 8, true);
            }
            self.timing.cs1_writeback_cycles
        } else {
            0
        }
    }

    fn invalidate(&mut self, set: usize, way: usize, psram: &[u8]) {
        let line = &mut self.ways[set][way];
        let old = *line;
        *line = CacheWay {
            data: old.data,
            ..CacheWay::EMPTY
        };
        if old.dirty
            && let Some(base) = old.psram_base
        {
            self.refresh_host_line(base, psram);
        }
    }

    /// Account for a maintenance operation without an attached memory.
    pub fn maintenance_write(&mut self, maint_offset: u32) -> u32 {
        self.maintain(maint_offset, &mut [])
    }

    pub(super) fn maintain(&mut self, offset: u32, psram: &mut [u8]) -> u32 {
        let op = offset & 7;
        let set = Self::set_index(offset);
        let way = ((offset >> 13) & 1) as usize;
        let tag = offset & !7;
        if matches!(op, 2 | 3 | 7) {
            for i in 0..2 {
                if self.ways[set][i].tag == tag {
                    if op == 3 {
                        return self.clean(set, i, psram);
                    }
                    self.invalidate(set, i, psram);
                }
            }
        }
        match op {
            0 => self.invalidate(set, way, psram),
            1 if self.ways[set][way].dirty => {
                let wait = self.clean(set, way, psram);
                // RP2350-E11 retags a dirty line with the set/way clean address.
                self.ways[set][way].tag = tag;
                return wait;
            }
            7 => {
                // Pinning changes only the tag. It does not copy from downstream memory.
                self.invalidate(set, way, psram);
                self.ways[set][way].tag = tag;
                self.ways[set][way].pinned = true;
            }
            _ => {}
        }
        0
    }

    /// Read `XIP_CTRL` register at `offset` (relative to `0x400C_8000`).
    pub fn read_ctrl(&self, offset: u32) -> u32 {
        match offset {
            0x00 => self.ctrl,
            0x0C => self.ctr_hit,
            0x10 => self.ctr_acc,
            _ => 0,
        }
    }

    /// Write `XIP_CTRL` register at `offset` (relative to `0x400C_8000`).
    pub fn write_ctrl(&mut self, offset: u32, val: u32, alias: u32) {
        match offset {
            0x00 => {
                super::super::peripherals::apply_alias_rmw(&mut self.ctrl, val, alias);
                self.ctrl &= 0xffb;
                if self.ctrl & (1 << 3) != 0 {
                    self.ctrl &= !3;
                }
            }
            // Writing any value clears CTR_HIT / CTR_ACC (RP2350 §4.4.5).
            0x0C => self.ctr_hit = 0,
            0x10 => self.ctr_acc = 0,
            _ => {}
        }
    }

    #[inline]
    fn set_index(address: u32) -> usize {
        (address >> XIP_LINE_SHIFT) as usize & XIP_SET_MASK
    }
}

impl Default for XipCache {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disabled_timing_charges_zero_wait() {
        let mut cache = XipCache::new();
        assert!(!cache.timing.enabled);
        assert_eq!(cache.access_read(0x0000, false, true), 0);
        assert_eq!(cache.access_read(0x0000, true, true), 0);
        assert_eq!(cache.access_write_cs1(0x0000, true), 0);
        assert_eq!(cache.ctr_acc(), 0);
    }

    #[test]
    fn two_way_cache_hit_miss_and_dirty_eviction() {
        let mut cache = XipCache::new();
        cache.timing = XipTimingConfig {
            enabled: true,
            auto_qmi_timing: false,
            cs0_read_miss_cycles: 20,
            cs0_seq_read_miss_cycles: 0,
            cs1_read_miss_cycles: 30,
            cs1_seq_read_miss_cycles: 0,
            cs1_writeback_cycles: 24,
            cs0_uncached_read_cycles: 18,
            cs1_uncached_read_cycles: 22,
            cs1_uncached_write_cycles: 16,
            cs1_uncached_dma_seq_cycles_per_byte: 0,
            cs0_pagebreak_bytes: 0,
            cs1_pagebreak_bytes: 0,
        };

        // Line 0 in set 0 (CS1): write-allocate miss -> 30 cycles, marks dirty.
        assert_eq!(cache.access_write_cs1(0x0000, true), 30);
        // Same 8-byte line read -> hit (0 extra cycles).
        assert_eq!(cache.access_read(0x0004, true, true), 0);
        // Second line in same set 0 (stride 8 KiB = 0x2000): fills way 1 -> 30 cycles.
        assert_eq!(cache.access_read(0x2000, true, true), 30);
        // Replacement is pseudo-random. Only the dirty eviction pays a writeback.
        let mut waits = 0;
        for i in 2..34 {
            waits += cache.access_read(i * 0x2000, true, true);
        }
        assert_eq!(waits, 32 * 30 + 24);
        assert_eq!(cache.dirty_evictions(), 1);
        assert_eq!(cache.ctr_acc(), 35);
        assert_eq!(cache.ctr_hit(), 1);
    }

    #[test]
    fn uncached_aliases_bypass_cache_and_charge_direct_latency() {
        let mut cache = XipCache::new();
        cache.timing = XipTimingConfig::from_qmi_timing(2, 2);
        assert_eq!(
            cache.access_read(0x0000, true, false),
            cache.timing.cs1_uncached_read_cycles
        );
        assert_eq!(
            cache.access_write_cs1(0x0000, false),
            cache.timing.cs1_uncached_write_cycles
        );
        assert_eq!(cache.ctr_acc(), 0);
    }

    #[test]
    fn maintenance_clean_charges_writeback_and_clears_dirty() {
        let mut cache = XipCache::new();
        cache.timing = XipTimingConfig::from_qmi_timing(2, 2);
        assert_eq!(
            cache.access_write_cs1(0x0100, true),
            cache.timing.cs1_read_miss_cycles
        );
        // Clean by address (op = 3, CS1 bit 24 = 1).
        let maint = (1 << 24) | 0x0100 | 3;
        assert_eq!(
            cache.maintenance_write(maint),
            cache.timing.cs1_writeback_cycles
        );
        // Cleaning again charges 0 because dirty bit was cleared.
        assert_eq!(cache.maintenance_write(maint), 0);
    }

    fn profiles() -> [XipTimingConfig; 2] {
        [
            XipTimingConfig::default(),
            XipTimingConfig::from_qmi_timing(0x6381_970b, 0x607e_8604),
        ]
    }

    #[test]
    fn cached_and_uncached_aliases_match_rp2350_a2() {
        let cached = 0x1108_0000;
        let bypass = 0x1508_0000;
        for profile in profiles() {
            let mut bus = crate::Bus::new();
            bus.attach_psram(1 << 20);
            bus.set_xip_timing(profile);
            bus.write32(bypass, 0x1234_5678, 0);
            assert_eq!(bus.read32(cached, 0), 0x1234_5678);
            bus.write32(cached, 0xabcd_ef17, 0);
            assert_eq!(bus.read32(bypass, 0), 0x1234_5678);
            bus.write8(0x1908_0003, 0, 0);
            assert_eq!(bus.read32(bypass, 0), 0xabcd_ef17);
            bus.write32(bypass, 0x5f6e_9988, 0);
            assert_eq!(bus.read32(cached, 0), 0xabcd_ef17);
            bus.write8(0x1908_0002, 0, 0);
            assert_eq!(bus.read32(cached, 0), 0x5f6e_9988);
            if !profile.enabled {
                assert_eq!(bus.extra_wait_states(), 0);
            }
        }
    }

    #[test]
    fn dirty_line_writeback_and_discard_match_rp2350_a2() {
        let cached = 0x1108_0000;
        let bypass = 0x1508_0000;
        for profile in profiles() {
            for mode in 0..5 {
                let mut bus = crate::Bus::new();
                bus.attach_psram(1 << 20);
                bus.set_xip_timing(profile);
                bus.write32(bypass, 0x1111_1111, 0);
                bus.write32(bypass + 4, 0x2222_2222, 0);
                assert_eq!(bus.read32(cached, 0), 0x1111_1111);
                if mode != 3 {
                    bus.write32(cached, 0xdead_beef, 0);
                }
                if mode == 4 {
                    bus.write8(cached, 0x55, 0);
                }
                bus.write32(bypass + 4, 0x3333_3333, 0);
                let local = match mode {
                    3 => 0x1111_1111,
                    4 => 0xdead_be55,
                    _ => 0xdead_beef,
                };
                assert_eq!(bus.read32(cached, 0), local);
                assert_eq!(bus.read32(cached + 4, 0), 0x2222_2222);
                assert_eq!(bus.read32(bypass, 0), 0x1111_1111);
                assert_eq!(bus.read32(bypass + 4, 0), 0x3333_3333);
                bus.reset_extra_wait_states();
                match mode {
                    1 => bus.write8(0x1908_0002, 0, 0),
                    2 => {
                        for j in 1..=32 {
                            bus.read32(cached + j * 8192, 0);
                        }
                    }
                    _ => bus.write8(0x1908_0003, 0, 0),
                }
                if mode != 2 {
                    let writeback = matches!(mode, 0 | 4);
                    assert_eq!(
                        bus.extra_wait_states(),
                        u32::from(writeback) * profile.cs1_writeback_cycles
                    );
                }
                let low = if mode == 1 { 0x1111_1111 } else { local };
                let high = if matches!(mode, 1 | 3) {
                    0x3333_3333
                } else {
                    0x2222_2222
                };
                assert_eq!(bus.read32(bypass, 0), low);
                assert_eq!(bus.read32(bypass + 4, 0), high);
                assert_eq!(bus.read32(cached, 0), low);
                assert_eq!(
                    bus.read32(cached + 4, 0),
                    if mode == 3 { 0x2222_2222 } else { high }
                );
            }
        }
    }

    #[test]
    fn host_snapshots_show_writes_without_cleaning_guest_lines() {
        for profile in profiles() {
            let mut bus = crate::Bus::new();
            bus.attach_psram(4096);
            bus.set_xip_timing(profile);
            bus.psram_mut()[0] = 1;
            bus.write8(0x1100_0000, 2, 0);
            let view = bus.psram().as_ptr();
            assert_eq!(bus.psram()[0], 2);
            assert_eq!(bus.read8(0x1500_0000, 0), 1);
            bus.write16(0x1100_0002, 0x1234, 0);
            bus.write8(0x1500_0010, 7, 0);
            bus.write8(0x1500_0004, 9, 0);
            assert_eq!(bus.psram()[4], 0);
            assert_eq!(bus.psram().as_ptr(), view);
            assert_eq!(&bus.psram()[..4], &[2, 0, 0x34, 0x12]);
            assert_eq!(bus.psram()[16], 7);
            bus.write8(0x1900_0002, 0, 0);
            assert_eq!(&bus.psram()[..5], &[1, 0, 0, 0, 9]);
            bus.write8(0x1100_0000, 3, 0);
            bus.psram_mut()[1] = 4;
            assert_eq!(bus.read16(0x1100_0000, 0), 0x0403);
            assert_eq!(bus.read16(0x1500_0000, 0), 0x0403);
        }
    }

    #[test]
    fn host_reset_preserves_psram_and_reattaching_replaces_it() {
        let mut emu = crate::Emulator::new(crate::Config::default());
        emu.attach_psram(4096);
        emu.bus.write8(0x1100_0003, 42, 0);
        assert_eq!(emu.bus.psram()[3], 42);
        emu.reset();
        assert_eq!(emu.bus.read8(0x1500_0003, 0), 42);
        emu.bus.write8(0x1100_0003, 72, 0);
        assert_eq!(emu.bus.psram()[3], 72);
        emu.attach_psram(8192);
        assert_eq!(emu.bus.psram().len(), 8192);
        assert_eq!(emu.bus.read8(0x1100_0003, 0), 0);
        assert_eq!(emu.bus.read8(0x1500_0003, 0), 0);
    }

    #[test]
    fn clean_by_set_way_retags_dirty_data_as_in_rp2350_e11() {
        for profile in profiles() {
            let mut bus = crate::Bus::new();
            bus.load_flash(&0x1234_5678u32.to_le_bytes());
            bus.attach_psram(8192);
            bus.set_xip_timing(profile);
            bus.write32(0x1100_0000, 0xcafe_babe, 0);
            for way in [0, 0x2000] {
                bus.write8(0x1800_0001 + way, 0, 0);
            }
            assert_eq!(bus.read32(0x1500_0000, 0), 0xcafe_babe);
            assert_eq!(bus.read32(0x1000_0000, 0), 0xcafe_babe);
            bus.write8(0x1800_0002, 0, 0);
            assert_eq!(bus.read32(0x1000_0000, 0), 0x1234_5678);

            // The SDK cleans both ways through the top 16 KiB of maintenance space.
            bus.write32(0x1100_0000, 7, 0);
            for way in [0, 0x2000] {
                bus.write8(0x1bff_c001 + way, 0, 0);
            }
            assert_eq!(bus.read32(0x1500_0000, 0), 7);
            assert_eq!(bus.read32(0x1000_0000, 0), 0x1234_5678);
        }
    }

    #[test]
    fn cache_tags_use_the_xip_address_and_writeback_uses_the_translated_line() {
        let mut bus = crate::Bus::new();
        bus.attach_psram(16384);
        bus.write32(0x400d_0044, 0x0400_0001, 0); // ATRANS4.BASE = 4096
        bus.write32(0x1d00_1000, 17, 0);
        assert_eq!(bus.read32(0x1100_0000, 0), 17);
        bus.write32(0x1100_0000, 28, 0);
        assert_eq!(bus.read32(0x1500_0000, 0), 17);
        bus.write8(0x1900_0003, 0, 0);
        assert_eq!(bus.read32(0x1d00_1000, 0), 28);
        assert_eq!(bus.read32(0x1d00_0000, 0), 0);
    }

    #[test]
    fn a_cached_store_spanning_two_lines_needs_two_cleans() {
        let mut bus = crate::Bus::new();
        bus.attach_psram(4096);
        bus.write32(0x1100_0007, 0x1122_3344, 0);
        assert_eq!(bus.read32(0x1100_0007, 0), 0x1122_3344);
        bus.write8(0x1900_0003, 0, 0);
        assert_eq!(bus.read32(0x1500_0007, 0), 0x44);
        bus.write8(0x1900_000b, 0, 0);
        assert_eq!(bus.read32(0x1500_0007, 0), 0x1122_3344);
    }

    #[test]
    fn two_pinned_ways_force_conflicts_to_the_chip() {
        let mut bus = crate::Bus::new();
        bus.attach_psram(32768);
        for way in [0, 0x2000] {
            bus.write8(0x1900_0007 + way, 0, 0);
            bus.write32(0x1100_0000 + way, 11, 0);
            bus.write8(0x1900_0003 + way, 0, 0);
            assert_eq!(bus.read32(0x1500_0000 + way, 0), 0);
        }
        bus.write32(0x1100_4000, 22, 0);
        assert_eq!(bus.read32(0x1500_4000, 0), 22);
        for way in [0, 0x2000] {
            assert_eq!(bus.read32(0x1100_0000 + way, 0), 11);
            bus.write8(0x1800_0000 + way, 0, 0);
            assert_eq!(bus.read32(0x1100_0000 + way, 0), 0);
        }
    }

    #[test]
    fn disabling_cache_and_changing_timing_do_not_clean_dirty_data() {
        let mut bus = crate::Bus::new();
        bus.attach_psram(4096);
        bus.write32(0x1100_0000, 10, 0);
        bus.set_xip_timing(profiles()[1]);
        assert_eq!(bus.read32(0x1100_0000, 0), 10);
        assert_eq!(bus.extra_wait_states(), 0);
        bus.write32(XIP_CTRL_BASE, WRITABLE_M1, 0);
        assert_eq!(bus.read32(0x1100_0000, 0), 0);
        bus.write32(0x1100_0000, 20, 0);
        bus.write32(XIP_CTRL_BASE, 3, 0);
        bus.write32(0x1100_0000, 30, 0); // WRITABLE_M1 is clear.
        assert_eq!(bus.read32(0x1100_0000, 0), 10);
        assert_eq!(bus.read32(0x1500_0000, 0), 20);
        bus.set_xip_timing(XipTimingConfig::default());
        bus.write8(0x1900_0002, 0, 0);
        assert_eq!(bus.read32(0x1100_0000, 0), 20);
    }

    #[test]
    fn bus_psram_cached_and_uncached_round_trip_with_timing() {
        let mut bus = crate::Bus::new();
        bus.attach_psram(8 * 1024 * 1024);
        let cfg = XipTimingConfig::from_qmi_timing(2, 2);
        bus.set_xip_timing(cfg);

        // Cached CS1 32-bit write -> miss (write-allocate), marks dirty.
        bus.reset_extra_wait_states();
        bus.write32(0x1100_0100, 0xCAFE_BABE, 0);
        assert_eq!(bus.extra_wait_states(), cfg.cs1_read_miss_cycles);

        // Cached CS1 16-bit and 8-bit reads on same 8-byte line -> cache hits (0 extra wait).
        bus.reset_extra_wait_states();
        assert_eq!(bus.read16(0x1100_0100, 0), 0xBABE);
        assert_eq!(bus.read8(0x1100_0103, 0), 0xCA);
        assert_eq!(bus.extra_wait_states(), 0);

        bus.reset_extra_wait_states();
        assert_eq!(bus.read32(0x1500_0100, 0), 0);
        assert_eq!(bus.extra_wait_states(), cfg.cs1_uncached_read_cycles);
        bus.write8(0x1900_0103, 0, 0);
        assert_eq!(bus.read32(0x1500_0100, 0), 0xcafe_babe);

        // XIP_CTRL CTR_ACC = 3 (1 write + 2 reads), CTR_HIT = 2; writing clears counters.
        assert_eq!(bus.read32(XIP_CTRL_BASE + 0x0C, 0), 2);
        assert_eq!(bus.read32(XIP_CTRL_BASE + 0x10, 0), 3);
        bus.write32(XIP_CTRL_BASE + 0x0C, 1, 0);
        bus.write32(XIP_CTRL_BASE + 0x10, 1, 0);
        assert_eq!(bus.read32(XIP_CTRL_BASE + 0x0C, 0), 0);
        assert_eq!(bus.read32(XIP_CTRL_BASE + 0x10, 0), 0);
    }

    #[test]
    fn xip_flash_loop_misses_once_then_hits_and_evicts_on_psram_conflict() {
        let mut bus = crate::Bus::new();
        let mut cpu = crate::CortexM33::new(0, bus.atomics.clone());
        // Tight Thumb-16 loop at 0x1000_0000:
        //   0x1000_0000: subs r0, #1     (0x3801)
        //   0x1000_0002: bne  -4         (0xD1FD)
        let mut flash = vec![0u8; 64];
        for (i, hw) in [0x3801u16, 0xD1FD, 0xBF00, 0xBF00].iter().enumerate() {
            flash[i * 2..i * 2 + 2].copy_from_slice(&hw.to_le_bytes());
        }
        bus.load_flash(&flash);
        bus.attach_psram(64 * 1024);
        let cfg = XipTimingConfig {
            enabled: true,
            auto_qmi_timing: false,
            cs0_read_miss_cycles: 40,
            cs0_seq_read_miss_cycles: 0,
            cs1_read_miss_cycles: 30,
            cs1_seq_read_miss_cycles: 0,
            cs1_writeback_cycles: 20,
            cs0_uncached_read_cycles: 30,
            cs1_uncached_read_cycles: 22,
            cs1_uncached_write_cycles: 16,
            cs1_uncached_dma_seq_cycles_per_byte: 0,
            cs0_pagebreak_bytes: 0,
            cs1_pagebreak_bytes: 0,
        };
        bus.set_xip_timing(cfg);
        cpu.regs.set_pc(0x1000_0000);
        cpu.regs.r[0] = 3;

        let step_cycles = |cpu: &mut crate::CortexM33, bus: &mut crate::Bus| -> u64 {
            let before = cpu.cycles;
            cpu.step(bus);
            cpu.cycles - before
        };

        // First instruction fetch at 0x1000_0000 misses XIP cache (+40 cycles).
        let c0 = step_cycles(&mut cpu, &mut bus);
        assert!(c0 >= 41, "expected XIP miss penalty on first fetch, got {c0}");
        // Next iterations stay inside the same 8-byte XIP line -> cache hits (no +40 penalty).
        let c1 = step_cycles(&mut cpu, &mut bus); // bne taken
        let c2 = step_cycles(&mut cpu, &mut bus); // subs r0, #1 (decoded-op cache hit + XIP hit)
        assert!(c1 < 10 && c2 < 10, "expected XIP hits, got c1={c1}, c2={c2}");

        // Use enough congruent CS1 reads to evict the flash line.
        for i in 0..8 {
            bus.read32(0x1100_0000 + i * 0x2000, 0);
        }

        // Next fetch at 0x1000_0002 hits decoded-op cache but misses live XIP cache (+40 cycles).
        let c3 = step_cycles(&mut cpu, &mut bus);
        assert!(
            c3 >= 40,
            "expected live XIP miss after PSRAM eviction, got {c3}"
        );
    }

    #[test]
    fn qmi_timing_write_updates_xip_config_when_auto_enabled() {
        let mut bus = crate::Bus::new();
        let mut cfg = XipTimingConfig::from_qmi_timing(2, 2);
        cfg.auto_qmi_timing = true;
        bus.set_xip_timing(cfg);
        let before = bus.xip_cache().timing.cs1_read_miss_cycles;

        // Program M0_TIMING (0x00C) clkdiv=3, M1_TIMING (0x020) clkdiv=6 (504 MHz / 84 MHz).
        bus.write32(0x400D_000C, 3, 0);
        bus.write32(0x400D_0020, 6, 0);
        assert!(bus.xip_cache().timing.cs1_read_miss_cycles > before);
        // Default 03h serial format. 8 command, 24 address and 64 data bits.
        assert_eq!(bus.xip_cache().timing.cs1_read_miss_cycles, 96 * 6);
        bus.write32(0x400D_0024, 0x612aa, 0);
        assert_eq!(bus.xip_cache().timing.cs1_read_miss_cycles, 30 * 6);
    }

    #[test]
    fn from_clocks_scales_wait_states_with_overclock_and_pagebreak_bursts() {
        let stock = XipTimingConfig::from_clocks(150_000_000, 75_000_000, 75_000_000);
        let oc_84 = XipTimingConfig::from_clocks(504_000_000, 100_000_000, 84_000_000);
        let oc_126 = XipTimingConfig::from_clocks(504_000_000, 100_000_000, 126_000_000);

        // Higher CPU/PSRAM clock ratio means more CPU wait cycles per PSRAM miss.
        assert!(oc_84.cs1_read_miss_cycles > oc_126.cs1_read_miss_cycles);
        assert!(oc_126.cs1_read_miss_cycles > stock.cs1_read_miss_cycles);
        assert!(oc_84.cs1_seq_read_miss_cycles < oc_84.cs1_read_miss_cycles);
        assert_eq!(oc_84.cs1_pagebreak_bytes, 1024);

        // Sequential reads inside a 1024-byte page pay seq wait; crossing 1024 breaks the burst.
        let mut cache = XipCache::new();
        cache.timing = oc_84;
        assert_eq!(cache.access_read(0x03F0, true, true), oc_84.cs1_read_miss_cycles);
        assert_eq!(cache.access_read(0x03F8, true, true), oc_84.cs1_seq_read_miss_cycles);
        assert_eq!(cache.access_read(0x0400, true, true), oc_84.cs1_read_miss_cycles);
    }

    #[test]
    fn qmi_timing_matches_rp2350_silicon_calibration() {
        // Captured on RP2350 A2 at 504 MHz: flash CLKDIV=11, PSRAM CLKDIV=4 and CLKDIV=6.
        let div4 = XipTimingConfig::from_qmi_timing(0x6381_970B, 0x607E_8604);
        assert_eq!(div4.cs0_read_miss_cycles, 429);
        assert_eq!(div4.cs0_seq_read_miss_cycles, 179);
        assert_eq!(div4.cs0_uncached_read_cycles, 341);
        assert_eq!(div4.cs1_read_miss_cycles, 135);
        assert_eq!(div4.cs1_seq_read_miss_cycles, 67);
        assert_eq!(div4.cs1_writeback_cycles, 108);
        assert_eq!(div4.cs1_uncached_read_cycles, 103);
        assert_eq!(div4.cs1_uncached_write_cycles, 73);

        let div6 = XipTimingConfig::from_qmi_timing(0x6381_970B, 0x607E_8606);
        assert_eq!(div6.cs1_read_miss_cycles, 195);
        assert_eq!(div6.cs1_seq_read_miss_cycles, 99);
        assert_eq!(div6.cs1_writeback_cycles, 156);
        assert_eq!(div6.cs1_uncached_read_cycles, 147);
        assert_eq!(div6.cs1_uncached_write_cycles, 105);
    }

    #[test]
    fn dma_cs1_bursts_pay_one_command_then_data_cycles() {
        use crate::Bus;
        use crate::bus::RESET_DMA;
        use crate::dma::DMA_BASE;
        const WORDS: u32 = 64;
        const SOURCE: u32 = 0x2000_1000;
        const TARGET: u32 = 0x2000_2000;
        // Enabled, word size, read and write increment, always ready.
        const CONTROL: u32 = 1 | (2 << 2) | (1 << 4) | (1 << 6) | (63 << 17);
        // Each byte of a continued burst takes 2 QMI clocks of 4 system clocks.
        const DATA: u32 = 4 * 8;
        let transfer = |bus: &mut Bus, source: u32, target: u32| {
            bus.write32(DMA_BASE, source, 0);
            bus.write32(DMA_BASE + 0x04, target, 0);
            bus.write32(DMA_BASE + 0x08, WORDS, 0);
            bus.write32(DMA_BASE + 0x0C, CONTROL, 0);
            for _ in 0..WORDS {
                bus.tick_dma();
            }
            bus.take_dma_wait_cycles()
        };

        let mut bus = Bus::new();
        bus.attach_psram(8 * 1024 * 1024);
        bus.set_xip_timing(XipTimingConfig::from_qmi_timing(0x6381_970B, 0x607E_8604));
        bus.write32(0x4002_0000 + 0x3000, 1u32 << RESET_DMA, 0);
        for i in 0..WORDS {
            bus.write32(SOURCE + 4 * i, i, 0);
        }

        // SRAM to uncached PSRAM: only the first word pays for the write command.
        assert_eq!(
            transfer(&mut bus, SOURCE, 0x1500_0000),
            u64::from(73 + (WORDS - 1) * DATA)
        );
        assert_eq!(bus.read32(0x1100_0000 + 4 * (WORDS - 1), 0), WORDS - 1);

        // A step without a DMA access deselects the PSRAM, so a continued address pays the command again.
        assert_eq!(bus.take_dma_wait_cycles(), 0);
        assert_eq!(
            transfer(&mut bus, SOURCE, 0x1500_0100),
            u64::from(73 + (WORDS - 1) * DATA)
        );

        // Uncached PSRAM to SRAM reads the same way.
        assert_eq!(
            transfer(&mut bus, 0x1500_0000, TARGET),
            u64::from(103 + (WORDS - 1) * DATA)
        );
        assert_eq!(bus.read32(TARGET + 4 * (WORDS - 1), 0), WORDS - 1);

        // PSRAM to PSRAM changes the direction after every access, so each access pays its command.
        assert_eq!(
            transfer(&mut bus, 0x1500_0000, 0x1500_0200),
            u64::from(WORDS * (103 + 73))
        );
        bus.set_xip_timing(XipTimingConfig::from_qmi_timing(0x6381_970B, 0x407E_8604));
        assert_eq!(
            transfer(&mut bus, SOURCE, 0x1500_0380),
            u64::from(73 + (WORDS - 1) * DATA),
            "PAGEBREAK=0 continues across the 1 KiB boundary"
        );
    }
}
