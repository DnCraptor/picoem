//! RP2350 XIP streaming reads (datasheet §4.4.3 and §4.4.5).
//! Timed reads respect the cooldown after a foreground miss. A transfer in progress cannot be preempted.
use super::{Bus, xip};
use crate::peripherals::apply_alias_rmw;

pub(super) const XIP_AUX_BASE: u32 = 0x5050_0000;
const STAT: u32 = 0x08;
const STREAM_ADDR: u32 = 0x14;
const STREAM_CTR: u32 = 0x18;
const STREAM_FIFO: u32 = 0x1c;
const FIFO_EMPTY: u32 = 1 << 1;
const FIFO_FULL: u32 = 1 << 2;

#[derive(Default)]
pub(crate) struct XipStream {
    address: u32,
    remaining: u32,
    cycles_left: u32,
    words: [u32; 2],
    level: usize,
}

impl XipStream {
    pub(super) fn ready(&self) -> bool {
        self.level != 0
    }

    pub(super) fn pop(&mut self) -> u32 {
        if !self.ready() {
            return 0;
        }
        let word = self.words[0];
        self.words[0] = self.words[1];
        self.level -= 1;
        word
    }

    fn status(&self) -> u32 {
        match self.level {
            0 => FIFO_EMPTY,
            2 => FIFO_FULL,
            _ => 0,
        }
    }

    fn can_fill(&self) -> bool {
        self.remaining != 0 && self.level < self.words.len()
    }
}

impl Bus {
    pub(super) fn read_xip_control(&mut self, offset: u32) -> u32 {
        match offset {
            STAT => self.xip_stream.status(),
            STREAM_ADDR => self.xip_stream.address,
            STREAM_CTR => self.xip_stream.remaining,
            STREAM_FIFO => self.xip_stream.pop(),
            _ => self.xip_cache.read_ctrl(offset),
        }
    }

    pub(super) fn write_xip_control(&mut self, offset: u32, val: u32, alias: u32) {
        match offset {
            STREAM_ADDR => {
                apply_alias_rmw(&mut self.xip_stream.address, val, alias);
                self.xip_stream.address &= !3;
            }
            STREAM_CTR => {
                // Stopping cancels the pending read. Previously buffered words remain available.
                apply_alias_rmw(&mut self.xip_stream.remaining, val, alias);
                self.xip_stream.remaining &= 0x003f_ffff;
                self.xip_stream.cycles_left = if self.xip_stream.can_fill() {
                    self.stream_word_cycles(false)
                } else {
                    0
                };
            }
            _ => {
                let enabled = self.xip_cache.cache_enabled();
                self.xip_cache.write_ctrl(offset, val, alias);
                if enabled != self.xip_cache.cache_enabled() {
                    self.pending_invalidation_regions |= super::invalidation_regions::XIP;
                }
            }
        }
    }

    fn stream_word_cycles(&mut self, sequential: bool) -> u32 {
        if let Some(qmi) = &mut self.xip_cache.qmi {
            let address = self.xip_stream.address;
            // The first word cannot start until STREAM_CTR crosses the APB bridge.
            let setup = if sequential {
                0
            } else {
                self.last_access_cycles
            };
            qmi.cycle = self.master_cycle + u64::from(setup);
            // The trigger's issue clock is already part of the APB transfer.
            return setup.saturating_sub(1) + qmi.stream_word(address & 0x0100_0000 != 0, address & 0x00ff_ffff);
        }
        let timing = &self.xip_cache.timing;
        if !timing.enabled {
            return 1;
        }
        let address = self.xip_stream.address;
        let (first, continued, page) = if address & 0x0100_0000 != 0 {
            (
                timing.cs1_uncached_read_cycles,
                timing
                    .cs1_uncached_dma_seq_cycles_per_byte
                    .saturating_mul(4),
                timing.cs1_pagebreak_bytes,
            )
        } else {
            (
                timing.cs0_uncached_read_cycles,
                timing.cs0_seq_read_miss_cycles.div_ceil(2),
                timing.cs0_pagebreak_bytes,
            )
        };
        if sequential
            && continued != 0
            && address & 0x00ff_ffff != 0
            && (page == 0 || !address.is_multiple_of(page))
        {
            continued
        } else {
            first.max(1)
        }
    }

    // The stream always reads the chip, even when STREAM_ADDR uses the cached alias.
    fn stream_word(&self) -> Option<u32> {
        let region = xip::decode_xip_region(self.xip_stream.address)?;
        let (offset, cs1, _) = region.access()?;
        let offset = self.qmi_offset(offset, cs1, region.is_translated())?;
        if cs1 {
            let start = self.psram_at(offset);
            if start + 4 > self.psram.len() {
                return None;
            }
            let mut bytes = [0; 4];
            self.xip_cache.cs1.read(&mut bytes, &self.psram, start);
            Some(u32::from_le_bytes(bytes))
        } else if self.flash_loaded {
            Some(self.read_flash_width(offset, 4))
        } else {
            None
        }
    }

    pub(crate) fn clocks_before_stream_word(&self) -> u32 {
        if self.xip_stream.can_fill() && !self.qmi.is_direct() {
            self.xip_stream.cycles_left.saturating_sub(1)
        } else {
            u32::MAX
        }
    }

    #[inline]
    pub(crate) fn advance_xip_stream(&mut self, mut clocks: u32) {
        while self.xip_stream.can_fill() && !self.qmi.is_direct() {
            if self.xip_stream.cycles_left == 0 {
                self.xip_stream.cycles_left = self.stream_word_cycles(true);
            }
            if clocks < self.xip_stream.cycles_left {
                self.xip_stream.cycles_left -= clocks;
                break;
            }
            clocks -= self.xip_stream.cycles_left;
            let word = self.stream_word().unwrap_or(u32::MAX);
            let stream = &mut self.xip_stream;
            stream.words[stream.level] = word;
            stream.level += 1;
            stream.remaining -= 1;
            stream.address = stream.address.wrapping_add(4);
            stream.cycles_left = 0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::peripherals::qmi::{M1_RFMT, M1_TIMING, QMI_BASE};
    use crate::bus::{RESET_DMA, XIP_CTRL_BASE, XipTimingConfig};
    use crate::dma::DMA_BASE;
    use crate::dreq::DREQ_XIP_STREAM;

    fn start(bus: &mut Bus, address: u32, count: u32) {
        bus.write32(XIP_CTRL_BASE + STREAM_ADDR, address, 0);
        bus.write32(XIP_CTRL_BASE + STREAM_CTR, count, 0);
    }

    #[test]
    fn cpu_and_dma_alias_share_two_words_with_backpressure() {
        let mut bus = Bus::new();
        bus.load_flash(&[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]);
        assert_eq!(bus.read32(XIP_CTRL_BASE + STAT, 0), FIFO_EMPTY);
        start(&mut bus, 0x1000_0003, 0x0040_0003);
        assert_eq!(bus.read32(XIP_CTRL_BASE + STREAM_ADDR, 0), 0x1000_0000);
        bus.tick_peripherals(100);
        assert_eq!(bus.read32(XIP_CTRL_BASE + STAT, 0), FIFO_FULL);
        assert_eq!(bus.read32(XIP_CTRL_BASE + STREAM_CTR, 0), 1);
        assert_eq!(bus.read32(XIP_CTRL_BASE + STREAM_ADDR, 0), 0x1000_0008);
        assert!(bus.dreq(DREQ_XIP_STREAM));
        assert_eq!(bus.read32(XIP_AUX_BASE, 0), 0x0403_0201);
        assert_eq!(bus.read32(XIP_CTRL_BASE + STAT, 0), 0);
        bus.tick_peripherals(1);
        assert_eq!(bus.read32(XIP_CTRL_BASE + STREAM_CTR, 0), 0);
        assert_eq!(bus.read32(XIP_CTRL_BASE + STREAM_FIFO, 0), 0x0807_0605);
        assert_eq!(bus.read32(XIP_AUX_BASE, 0), 0x0c0b_0a09);
        assert!(!bus.dreq(DREQ_XIP_STREAM));
        assert_eq!(bus.read32(XIP_CTRL_BASE + STAT, 0), FIFO_EMPTY);
    }

    #[test]
    fn stream_reads_the_physical_chip_even_for_a_cached_stream_address() {
        let mut bus = Bus::new();
        bus.attach_psram(4096);
        bus.write32(0x1500_0000, 11, 0);
        bus.write32(0x1100_0000, 22, 0);
        start(&mut bus, 0x1100_0000, 1);
        bus.tick_peripherals(1);
        assert_eq!(bus.read32(XIP_AUX_BASE, 0), 11);
        bus.write8(0x1900_0003, 0, 0);
        start(&mut bus, 0x1100_0000, 1);
        bus.tick_peripherals(1);
        assert_eq!(bus.read32(XIP_AUX_BASE, 0), 22);
        bus.write32(0x1500_0000, 33, 0);
        start(&mut bus, 0x1100_0000, 1);
        bus.tick_peripherals(1);
        assert_eq!(bus.read32(XIP_AUX_BASE, 0), 33);
        assert_eq!(bus.read32(0x1100_0000, 0), 22);
    }

    #[test]
    fn stopping_preserves_only_completed_words() {
        let mut bus = Bus::new();
        bus.attach_psram(4096);
        bus.write32(0x1500_0ffc, 11, 0);
        bus.write32(0x1500_0000, 22, 0);
        bus.set_xip_timing(XipTimingConfig {
            enabled: true,
            cs1_uncached_read_cycles: 5,
            ..Default::default()
        });
        start(&mut bus, 0x1100_0ffc, 4);
        bus.tick_peripherals(9);
        bus.write32(XIP_CTRL_BASE + STREAM_CTR, 0, 0);
        bus.tick_peripherals(10);
        assert_eq!(bus.read32(XIP_CTRL_BASE + STREAM_FIFO, 0), 11);
        assert!(!bus.dreq(DREQ_XIP_STREAM));
        start(&mut bus, 0x1100_1000, 1);
        bus.tick_peripherals(4);
        assert!(!bus.dreq(DREQ_XIP_STREAM));
        bus.tick_peripherals(1);
        assert_eq!(bus.read32(XIP_AUX_BASE, 0), 22);
    }

    #[test]
    fn stream_chains_only_while_the_qmi_keeps_cs_asserted() {
        let mut bus = Bus::new();
        bus.attach_psram(4096);
        bus.set_xip_timing(XipTimingConfig {
            auto_qmi_timing: true,
            ..Default::default()
        });
        bus.write32(QMI_BASE + M1_RFMT, 0x612aa, 0);
        for (reg, next) in [(0x4000_8604, 36), (0x6002_8604, 102)] {
            bus.write32(QMI_BASE + M1_TIMING, reg, 0);
            start(&mut bus, 0x1100_0000, 2);
            bus.tick_peripherals(94);
            assert!(!bus.dreq(DREQ_XIP_STREAM));
            bus.tick_peripherals(1);
            assert!(bus.dreq(DREQ_XIP_STREAM));
            bus.read32(XIP_AUX_BASE, 0);
            bus.tick_peripherals(next - 1);
            assert!(!bus.dreq(DREQ_XIP_STREAM));
            bus.tick_peripherals(1);
            assert!(bus.dreq(DREQ_XIP_STREAM));
            bus.read32(XIP_AUX_BASE, 0);
        }
    }

    #[test]
    fn stream_dma_crosses_a_qmi_page_without_charging_dma_waits() {
        const SRC: u32 = 0x1100_03f8;
        const DST: u32 = 0x2000_1000;
        const WORDS: u32 = 65;
        const CONTROL: u32 = 1 | (2 << 2) | (1 << 6) | ((DREQ_XIP_STREAM as u32) << 17);
        let mut bus = Bus::new();
        bus.attach_psram(8192);
        bus.write32(0x4002_3000, 1u32 << RESET_DMA, 0);
        for i in 0..WORDS {
            bus.write32((SRC | 0x0400_0000) + i * 4, 0xcafe_0000 + i, 0);
        }
        let timing = XipTimingConfig::from_qmi_timing(0x6381_970b, 0x607e_8604);
        bus.set_xip_timing(timing);
        bus.write32(DMA_BASE, XIP_AUX_BASE, 0);
        bus.write32(DMA_BASE + 4, DST, 0);
        bus.write32(DMA_BASE + 8, WORDS, 0);
        bus.write32(DMA_BASE + 12, CONTROL, 0);
        bus.tick_peripherals(64);
        assert_eq!(bus.read32(DMA_BASE + 8, 0), WORDS);
        start(&mut bus, SRC, WORDS);
        let duration = 2 * timing.cs1_uncached_read_cycles
            + (WORDS - 2) * 4 * timing.cs1_uncached_dma_seq_cycles_per_byte;
        bus.tick_peripherals(duration - 1);
        assert_eq!(bus.read32(DMA_BASE + 8, 0), 1);
        bus.tick_peripherals(1);
        assert_eq!(bus.read32(DMA_BASE + 8, 0), 0);
        assert_eq!(bus.take_dma_wait_cycles(), 0);
        assert_eq!(bus.xip_cache().ctr_acc(), 0);
        assert_eq!(bus.read32(XIP_CTRL_BASE + STAT, 0), FIFO_EMPTY);
        assert_eq!(bus.read32(XIP_CTRL_BASE + STREAM_ADDR, 0), SRC + 4 * WORDS);
        for i in 0..WORDS {
            assert_eq!(bus.read32(DST + i * 4, 0), 0xcafe_0000 + i);
        }
    }
}
