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

/// XIP_CTRL peripheral base address (RP2350 datasheet §4.4.5).
pub const XIP_CTRL_BASE: u32 = 0x400C_8000;

/// Maximum QMI CS0/CS1 window size (16 MiB each).
pub const QMI_WINDOW_SIZE: usize = 16 * 1024 * 1024;

const XIP_CACHE_SETS: usize = 1024;
const XIP_LINE_SHIFT: u32 = 3; // 8-byte cache lines
const XIP_SET_MASK: usize = XIP_CACHE_SETS - 1;
const INVALID_TAG: u32 = u32::MAX;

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
    /// When `true`, writes to QMI `M0_TIMING` (`0x00C`) or `M1_TIMING` (`0x020`)
    /// automatically recompute wait states via [`Self::from_qmi_timing`].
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
    /// Wait states match RP2350 A2 silicon DWT measurements for standard QSPI
    /// flash (`0xEB`, 1-bit prefix, 4 dummy cycles) and QPI PSRAM (`0xEB`/`0x38`,
    /// 6 dummy cycles).
    pub fn from_qmi_timing(m0_timing: u32, m1_timing: u32) -> Self {
        let decode = |reg: u32| -> (u32, u32, u32, u32, bool) {
            let clkdiv = match reg & 0xFF {
                0 => 256,
                d => d,
            };
            let rxdelay_sys = (((reg >> 8) & 0x7) + 1) / 2;
            let min_deselect_sys = ((reg >> 12) & 0x1F) + 1;
            let pagebreak = match (reg >> 28) & 0x3 {
                1 => 256,
                2 => 1024,
                3 => 4096,
                _ => 0,
            };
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
    dirty: bool,
}

impl CacheWay {
    const EMPTY: Self = Self {
        tag: INVALID_TAG,
        dirty: false,
    };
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

/// RP2350 16 KiB 2-way set-associative XIP cache and `XIP_CTRL` state.
pub struct XipCache {
    ways: Box<[[CacheWay; 2]]>,
    next_way: Box<[u8]>,
    /// `XIP_CTRL.CTRL` register (bits 0..1 enable caching, bit 11 enables CS1 writes).
    ctrl: u32,
    ctr_hit: u32,
    ctr_acc: u32,
    dirty_evictions: u64,
    /// Last QMI line-fill `(is_cs1, line_base_offset)` for COOLDOWN sequential burst tracking.
    last_read_line: Option<(bool, u32)>,
    pub timing: XipTimingConfig,
}

impl XipCache {
    pub fn new() -> Self {
        Self {
            ways: vec![[CacheWay::EMPTY; 2]; XIP_CACHE_SETS].into_boxed_slice(),
            next_way: vec![0u8; XIP_CACHE_SETS].into_boxed_slice(),
            // Default post-bootrom: EN_SECURE | EN_NONSECURE | WRITABLE_M1.
            ctrl: (1 << 0) | (1 << 1) | (1 << 11),
            ctr_hit: 0,
            ctr_acc: 0,
            dirty_evictions: 0,
            last_read_line: None,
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

    pub fn reset_counters(&mut self) {
        self.ctr_hit = 0;
        self.ctr_acc = 0;
        self.dirty_evictions = 0;
    }

    pub fn flush_all(&mut self) {
        for set in self.ways.iter_mut() {
            *set = [CacheWay::EMPTY; 2];
        }
        self.next_way.fill(0);
        self.last_read_line = None;
    }

    /// Account for a read access and return extra wait states beyond 1 cycle.
    pub fn access_read(&mut self, offset: u32, is_cs1: bool, cached: bool) -> u32 {
        if !self.timing.enabled {
            return 0;
        }
        if !cached || !self.cache_enabled() {
            self.last_read_line = None;
            return if is_cs1 {
                self.timing.cs1_uncached_read_cycles
            } else {
                self.timing.cs0_uncached_read_cycles
            };
        }
        self.lookup_or_fill(offset, is_cs1, false)
    }

    /// Account for a CS1 PSRAM write access and return extra wait states beyond 1 cycle.
    pub fn access_write_cs1(&mut self, offset: u32, cached: bool) -> u32 {
        if !self.timing.enabled {
            return 0;
        }
        if !cached || !self.cache_enabled() {
            self.last_read_line = None;
            return self.timing.cs1_uncached_write_cycles;
        }
        self.lookup_or_fill(offset, true, true)
    }

    fn lookup_or_fill(&mut self, offset: u32, is_cs1: bool, is_write: bool) -> u32 {
        self.ctr_acc = self.ctr_acc.wrapping_add(1);
        let (set_idx, tag) = Self::index_and_tag(offset, is_cs1);
        let set = &mut self.ways[set_idx];
        for way in 0..2 {
            if set[way].tag == tag {
                self.ctr_hit = self.ctr_hit.wrapping_add(1);
                if is_write {
                    set[way].dirty = true;
                }
                self.next_way[set_idx] = (1 - way) as u8;
                return 0;
            }
        }
        let victim = self.next_way[set_idx] as usize;
        let dirty_evict = set[victim].tag != INVALID_TAG && set[victim].dirty;
        let line_base = offset & !7;
        let pagebreak = if is_cs1 {
            self.timing.cs1_pagebreak_bytes
        } else {
            self.timing.cs0_pagebreak_bytes
        };
        let is_seq_burst = !dirty_evict
            && matches!(self.last_read_line, Some((prev_cs1, prev_line))
                if prev_cs1 == is_cs1
                    && line_base == prev_line.wrapping_add(8)
                    && (pagebreak == 0 || (line_base / pagebreak) == (prev_line / pagebreak)));
        let (cold_wait, seq_wait) = if is_cs1 {
            (
                self.timing.cs1_read_miss_cycles,
                self.timing.cs1_seq_read_miss_cycles,
            )
        } else {
            (
                self.timing.cs0_read_miss_cycles,
                self.timing.cs0_seq_read_miss_cycles,
            )
        };
        let mut wait = if is_seq_burst && seq_wait != 0 {
            seq_wait
        } else {
            cold_wait
        };
        if dirty_evict {
            wait += self.timing.cs1_writeback_cycles;
            self.dirty_evictions += 1;
        }
        set[victim] = CacheWay {
            tag,
            dirty: is_write,
        };
        self.next_way[set_idx] = (1 - victim) as u8;
        self.last_read_line = Some((is_cs1, line_base));
        wait
    }

    fn clean_or_invalidate_way(&mut self, set_idx: usize, way: usize, clean: bool) -> u32 {
        let entry = &mut self.ways[set_idx][way];
        if entry.tag == INVALID_TAG {
            return 0;
        }
        let mut wait = 0;
        if clean && entry.dirty && self.timing.enabled {
            wait = self.timing.cs1_writeback_cycles;
            self.dirty_evictions += 1;
            self.last_read_line = None;
        }
        if clean {
            entry.dirty = false;
        } else {
            *entry = CacheWay::EMPTY;
        }
        wait
    }

    /// Handle writes to the `0x1800_0000..0x1BFF_FFFF` XIP maintenance aperture.
    /// Returns any dirty write-back latency incurred by a clean operation.
    pub fn maintenance_write(&mut self, maint_offset: u32) -> u32 {
        let op = maint_offset & 0x7;
        let set_idx = ((maint_offset >> XIP_LINE_SHIFT) as usize) & XIP_SET_MASK;
        match op {
            // 0 = invalidate by set/way, 1 = clean by set/way
            0 | 1 => {
                let way = ((maint_offset >> 13) & 1) as usize;
                self.clean_or_invalidate_way(set_idx, way, op == 1)
            }
            // 2 = invalidate by address, 3 = clean by address
            2 | 3 => {
                let is_cs1 = ((maint_offset >> 24) & 1) != 0;
                let tag = Self::make_tag(maint_offset & 0x00FF_FFFF, is_cs1);
                let mut wait = 0;
                for way in 0..2 {
                    if self.ways[set_idx][way].tag == tag {
                        wait += self.clean_or_invalidate_way(set_idx, way, op == 3);
                    }
                }
                wait
            }
            _ => 0,
        }
    }

    /// Read `XIP_CTRL` register at `offset` (relative to `0x400C_8000`).
    pub fn read_ctrl(&self, offset: u32) -> u32 {
        match offset {
            0x00 => self.ctrl,
            0x04 => 0x03, // FLUSH_READY | FIFO_EMPTY
            0x0C => self.ctr_hit,
            0x10 => self.ctr_acc,
            _ => 0,
        }
    }

    /// Write `XIP_CTRL` register at `offset` (relative to `0x400C_8000`).
    pub fn write_ctrl(&mut self, offset: u32, val: u32, alias: u32) {
        match offset {
            0x00 => super::super::peripherals::apply_alias_rmw(&mut self.ctrl, val, alias),
            // Writing any value clears CTR_HIT / CTR_ACC (RP2350 §4.4.5).
            0x0C => self.ctr_hit = 0,
            0x10 => self.ctr_acc = 0,
            _ => {}
        }
    }

    #[inline]
    fn make_tag(offset: u32, is_cs1: bool) -> u32 {
        (offset >> 13) | ((is_cs1 as u32) << 12)
    }

    #[inline]
    fn index_and_tag(offset: u32, is_cs1: bool) -> (usize, u32) {
        let set_idx = ((offset >> XIP_LINE_SHIFT) as usize) & XIP_SET_MASK;
        (set_idx, Self::make_tag(offset, is_cs1))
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
        // Third line in same set 0 (0x4000): evicts dirty way 0 -> miss + writeback.
        assert_eq!(cache.access_read(0x4000, true, true), 30 + 24);
        assert_eq!(cache.dirty_evictions(), 1);
        assert_eq!(cache.ctr_acc(), 4);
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

        // Uncached CS1 read (0x1500_0100) observes the same PSRAM bytes and charges uncached wait.
        bus.reset_extra_wait_states();
        assert_eq!(bus.read32(0x1500_0100, 0), 0xCAFE_BABE);
        assert_eq!(bus.extra_wait_states(), cfg.cs1_uncached_read_cycles);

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

        // Evict set 0 (both ways) using two CS1 PSRAM lines at set 0 (0x1100_0000, 0x1100_2000).
        let _ = bus.read32(0x1100_0000, 0);
        let _ = bus.read32(0x1100_2000, 0);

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
        assert_eq!(
            bus.xip_cache().timing.cs1_read_miss_cycles,
            XipTimingConfig::from_qmi_timing(3, 6).cs1_read_miss_cycles
        );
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
