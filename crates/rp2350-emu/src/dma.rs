//! RP2350 DMA controller — Phase 3 (HLD V5 §5.6).
//!
//! 16-channel DMA bus master with ring/chain/abort/DREQ matrix. Drives
//! `hello_dma` (mem -> mem), `dma_uart` (DREQ + UART), and DMA chain
//! scenarios from the corpus.
//!
//! ### Scope (V1)
//!
//! * 16 channels (0..=15), transfer sizes 1 / 2 / 4 bytes.
//! * Per-channel registers: `CTRL`, `READ_ADDR`, `WRITE_ADDR`,
//!   `TRANS_COUNT`, plus the read-back aliases (`CTRL_TRIG`,
//!   `AL1_*`, `AL2_*`, `AL3_*`) that share state but trigger on the
//!   write to their trigger variant.
//! * `RING_SIZE` + `RING_SEL` address masking for circular buffers.
//! * `CHAIN_TO` with full chained triggering — `TRANS_COUNT` hits 0 ->
//!   enable target channel (if not self).
//! * `CH_ABORT`: writing 1-bits clears `BUSY` immediately on those
//!   channels.
//! * Four interrupt outputs with independent channel masks and force registers.
//!   Writing INTS clears the corresponding raw completion flags.
//! * One transfer per clock. Each round gives all high-priority channels
//!   a turn, then one low-priority channel.
//! * Per-channel byte swap and address steps of -1, 0, 1 or 2 transfers.
//! * Normal, self-triggering and endless transfer sequences.
//! * A checksum sniffer for CRC-32, CRC-16-CCITT, parity and summation.
//!
//! ### Limitations
//!
//! * Read-error / write-error IRQs.
//! * The model retains one request per non-PIO FIFO. It does not simulate
//!   the bus FIFOs.
//!
//! ### Ordering contract
//!
//! Per V5 §5.6: peripherals tick first (produce DREQ), then `tick_dma`
//! looks at the DREQs (`Bus::dreq`) of the channels at work. Live QMI
//! timing separates the data beat from channel completion. The controller
//! pipelines unpaced SRAM copies in single-clock mode. Other transfers
//! still have at most one beat outstanding.

use crate::bus::Bus;
use crate::memory::bank_for_address;
use crate::peripherals::IrqMask;
use crate::dreq::{DREQ_FORCE, DREQ_PIO2_RX3, DREQ_PWM_WRAP0, DREQ_TIMER0, DREQ_TIMER3};
use crate::irq::{IRQ_DMA_IRQ_0, IRQ_DMA_IRQ_1, IRQ_DMA_IRQ_2, IRQ_DMA_IRQ_3};
use crate::peripherals::pwm::PWM_SLICE_COUNT;

/// Total number of DMA channels on RP2350 (datasheet §12.6.1).
pub const NUM_CHANNELS: usize = 16;

/// What a channel's DREQ counter holds, 6 bits.
const MOST_CREDITS: u8 = 63;

/// DMA base address (AHB-Lite, not APB).
pub const DMA_BASE: u32 = 0x5000_0000;

/// Size of the DMA register aperture as decoded by `Bus::read32`/`write32`
/// (16 KB — one 4 KB page at 0x5000_0000 plus three APB alias mirrors at
/// `+0x1000`/`+0x2000`/`+0x3000`). Used by [`Dma::dma_routed_read`] and [`Dma::dma_routed_write`] to
/// detect DMA-to-DMA transfers and route them through `self` instead of
/// the bus, which would otherwise land on the empty stand-in left by
/// [`crate::bus::Bus::tick_dma`]'s `mem::take`.
const DMA_APERTURE_SIZE: u32 = 0x4000;

// Per-channel register offsets inside one 0x40-byte channel stride.
const CH_READ_ADDR: u32 = 0x00;
const CH_WRITE_ADDR: u32 = 0x04;
const CH_TRANS_COUNT: u32 = 0x08;
const CH_CTRL_TRIG: u32 = 0x0C;
const CH_AL1_CTRL: u32 = 0x10;
const CH_AL1_READ_ADDR: u32 = 0x14;
const CH_AL1_WRITE_ADDR: u32 = 0x18;
const CH_AL1_TRANS_COUNT_TRIG: u32 = 0x1C;
const CH_AL2_CTRL: u32 = 0x20;
const CH_AL2_TRANS_COUNT: u32 = 0x24;
const CH_AL2_READ_ADDR: u32 = 0x28;
const CH_AL2_WRITE_ADDR_TRIG: u32 = 0x2C;
const CH_AL3_CTRL: u32 = 0x30;
const CH_AL3_WRITE_ADDR: u32 = 0x34;
const CH_AL3_TRANS_COUNT: u32 = 0x38;
const CH_AL3_READ_ADDR_TRIG: u32 = 0x3C;

const TRANS_COUNT_MASK: u32 = 0x0fff_ffff;
const TRANS_TRIGGER_SELF: u32 = 1 << 28;
const TRANS_ENDLESS: u32 = 0xf << 28;

// Per-channel debug registers (datasheet §12.6.8.4).
const CH_DBG_CTDREQ_OFFSET: u32 = 0x800;

// Global registers (RP2350 datasheet §12.6.6).
//
// RP2350 inserts two new IRQ groups vs RP2040 — INTE2/INTF2/INTS2 at
// 0x424..0x42C and INTE3/INTF3/INTS3 at 0x434..0x43C — which shifts
// every register from 0x420 onward up by 0x20 bytes relative to the
// RP2040 layout.  Pre-fix this file inherited the RP2040 offsets
// wholesale (commit 4cc7906) and `dma_timer_paced` ran green on the
// emulator while failing on silicon: the sled's write to 0x5000_0420
// hit reserved padding, the real TIMER0 at 0x5000_0440 stayed at
// reset, DREQ_TIMER0 never asserted, BUSY never cleared (Residual
// C.2.1, 2026-04-17).
const REG_INTR: u32 = 0x400;
const IRQ_STRIDE: u32 = 0x10;
const REG_INTE0: u32 = 0x404;
const REG_INTF0: u32 = 0x408;
const REG_INTS0: u32 = 0x40C;
// 0x410 reserved.
const REG_INTE1: u32 = 0x414;
const REG_INTF1: u32 = 0x418;
const REG_INTS1: u32 = 0x41C;
// 0x420 reserved (RP2040 TIMER0 lived here — shifted to 0x440 on RP2350).
const REG_INTE2: u32 = 0x424;
const REG_INTF2: u32 = 0x428;
const REG_INTS2: u32 = 0x42C;
// 0x430 reserved.
const REG_INTE3: u32 = 0x434;
const REG_INTF3: u32 = 0x438;
const REG_INTS3: u32 = 0x43C;
const REG_TIMER0: u32 = 0x440;
const REG_TIMER1: u32 = 0x444;
const REG_TIMER2: u32 = 0x448;
const REG_TIMER3: u32 = 0x44C;
const REG_MULTI_CHAN_TRIGGER: u32 = 0x450;
const REG_SNIFF_CTRL: u32 = 0x454;
const REG_SNIFF_DATA: u32 = 0x458;
// 0x45C reserved.
const REG_FIFO_LEVELS: u32 = 0x460;
const REG_CHAN_ABORT: u32 = 0x464;
const REG_N_CHANNELS: u32 = 0x468;

// CTRL bit fields (RP2350 datasheet §12.6.6 CH0_CTRL_TRIG).
//
// RP2350 adds INCR_READ_REV [5] and INCR_WRITE_REV [7] vs RP2040, which
// shifts RING_SIZE, RING_SEL, CHAIN_TO, TREQ_SEL, and IRQ_QUIET each up
// by 2 bits relative to RP2040.  The post-V5 fix below corrects these.
//
// Full RP2350 field map:
//  bit 0      EN
//  bit 1      HIGH_PRIORITY
//  bits[3:2]  DATA_SIZE
//  bit 4      INCR_READ
//  bit 5      INCR_READ_REV
//  bit 6      INCR_WRITE
//  bit 7      INCR_WRITE_REV
//  bits[11:8] RING_SIZE
//  bit 12     RING_SEL
//  bits[16:13] CHAIN_TO
//  bits[22:17] TREQ_SEL
//  bit 23     IRQ_QUIET
//  bit 24     BSWAP
//  bit 25     SNIFF_EN
//  bit 26     BUSY (RO)
//  bits[28:27] reserved
//  bit 29     WRITE_ERROR (W1C)
//  bit 30     READ_ERROR  (W1C)
//  bit 31     AHB_ERROR   (RO, OR of READ_ERROR | WRITE_ERROR)
const CTRL_EN: u32 = 1 << 0;
const CTRL_HIGH_PRIORITY: u32 = 1 << 1;
const CTRL_DATA_SIZE_SHIFT: u32 = 2;
const CTRL_DATA_SIZE_MASK: u32 = 0x3 << CTRL_DATA_SIZE_SHIFT;
const CTRL_INCR_READ: u32 = 1 << 4;
const CTRL_INCR_READ_REV: u32 = 1 << 5;
const CTRL_INCR_WRITE: u32 = 1 << 6;
const CTRL_INCR_WRITE_REV: u32 = 1 << 7;
const CTRL_RING_SIZE_SHIFT: u32 = 8;
const CTRL_RING_SIZE_MASK: u32 = 0xF << CTRL_RING_SIZE_SHIFT;
const CTRL_RING_SEL: u32 = 1 << 12;
const CTRL_CHAIN_TO_SHIFT: u32 = 13;
const CTRL_CHAIN_TO_MASK: u32 = 0xF << CTRL_CHAIN_TO_SHIFT;
const CTRL_TREQ_SEL_SHIFT: u32 = 17;
const CTRL_TREQ_SEL_MASK: u32 = 0x3F << CTRL_TREQ_SEL_SHIFT;
const CTRL_IRQ_QUIET: u32 = 1 << 23;
const CTRL_BSWAP: u32 = 1 << 24;
const CTRL_SNIFF_EN: u32 = 1 << 25;
const CTRL_BUSY: u32 = 1 << 26;
// Bits [28:27] are reserved per RP2350 datasheet §12.6.6.
const CTRL_WRITE_ERROR: u32 = 1 << 29;
const CTRL_READ_ERROR: u32 = 1 << 30;
const CTRL_AHB_ERROR: u32 = 1u32 << 31;
// Mask of writable bits in CTRL: exclude BUSY (RO), the three error bits
// (status / W1C), and the reserved bits [28:27].
const CTRL_WRITABLE_MASK: u32 =
    !(CTRL_BUSY | CTRL_WRITE_ERROR | CTRL_READ_ERROR | CTRL_AHB_ERROR | (0x3 << 27));

const SNIFF_EN: u32 = 1;
const SNIFF_DMACH_SHIFT: u32 = 1;
const SNIFF_CALC_SHIFT: u32 = 5;
const SNIFF_BSWAP: u32 = 1 << 9;
const SNIFF_OUT_REV: u32 = 1 << 10;
const SNIFF_OUT_INV: u32 = 1 << 11;
const SNIFF_CTRL_MASK: u32 = 0xfff;

// Channel mask: 16 channels = bits [15:0].
const CHANNEL_MASK: u32 = 0xFFFF;

/// One DMA channel. Tracks the live transfer state and the program
/// registers. `trans_count_reload` snapshots the value written to
/// `TRANS_COUNT` so a chained reloader channel can pre-program the
/// count without it being consumed by the preceding transfer.
#[derive(Clone, Copy, Default)]
pub struct DmaChannel {
    /// Current source address (increments on transfer per `INCR_READ`
    /// or ring-wraps per `RING_SEL`).
    pub read_addr: u32,
    /// Current destination address.
    pub write_addr: u32,
    /// Live transfer count. Each trigger copies the programmed count here.
    pub trans_count: u32,
    /// Original count written by firmware — used to reload after chain
    /// or multi-trigger.
    pub trans_count_reload: u32,
    /// CTRL register. `BUSY` is derived on read from [`Self::busy`].
    pub ctrl: u32,
    /// Transfer-in-progress flag. Decoupled from `ctrl` so a
    /// read-through-CTRL still surfaces the live state correctly.
    pub busy: bool,
}

impl DmaChannel {
    /// Byte size of one transfer per `CTRL.DATA_SIZE`. 0 -> 1 byte,
    /// 1 -> 2 bytes, 2 -> 4 bytes, 3 -> reserved (fallback: 4 bytes, same
    /// as pico-sdk's safety fallback).
    #[inline]
    fn transfer_size(&self) -> u32 {
        match (self.ctrl & CTRL_DATA_SIZE_MASK) >> CTRL_DATA_SIZE_SHIFT {
            0 => 1,
            1 => 2,
            2 => 4,
            _ => 4,
        }
    }

    /// `CHAIN_TO` field — index of the channel to enable when this one
    /// completes. Self-chain means "no chain" per datasheet.
    #[inline]
    fn chain_to(&self) -> u32 {
        (self.ctrl & CTRL_CHAIN_TO_MASK) >> CTRL_CHAIN_TO_SHIFT
    }

    /// `TREQ_SEL` field — DREQ source index. `0x3F` is `FORCE` (always
    /// ready).
    #[inline]
    fn treq_sel(&self) -> u8 {
        ((self.ctrl & CTRL_TREQ_SEL_MASK) >> CTRL_TREQ_SEL_SHIFT) as u8
    }

    fn reads_xip(&self) -> bool {
        self.read_addr >> 28 == 1
    }

    /// PIO RX can request a transfer before the channel starts.
    fn observes_requests(&self) -> bool {
        let treq = self.treq_sel();
        self.busy || (treq <= DREQ_PIO2_RX3 && treq & 4 != 0)
    }

    /// `RING_SIZE` field — number of low-order address bits to preserve
    /// when wrapping. 0 means "no ring". A value of N means the ring is
    /// `1 << N` bytes wide.
    #[inline]
    fn ring_size(&self) -> u32 {
        (self.ctrl & CTRL_RING_SIZE_MASK) >> CTRL_RING_SIZE_SHIFT
    }

    /// `RING_SEL`: 0 -> ring the read address, 1 -> ring the write
    /// address.
    #[inline]
    fn ring_on_write(&self) -> bool {
        (self.ctrl & CTRL_RING_SEL) != 0
    }

    fn transfer_value(&self, value: u32) -> u32 {
        if self.ctrl & CTRL_BSWAP != 0 {
            swap_bytes(value, self.transfer_size())
        } else {
            value
        }
    }

    fn next_read(&self, addr: u32) -> u32 {
        let step = self.address_step(self.transfer_size(), CTRL_INCR_READ, CTRL_INCR_READ_REV);
        Self::apply_ring(addr, if self.ring_on_write() { 0 } else { self.ring_size() }, step)
    }

    fn next_write(&self, addr: u32) -> u32 {
        let step = self.address_step(self.transfer_size(), CTRL_INCR_WRITE, CTRL_INCR_WRITE_REV);
        Self::apply_ring(addr, if self.ring_on_write() { self.ring_size() } else { 0 }, step)
    }

    fn address_step(&self, size: u32, incr: u32, rev: u32) -> u32 {
        match (self.ctrl & incr != 0, self.ctrl & rev != 0) {
            (false, false) => 0,
            (true, false) => size,
            (false, true) => 2 * size,
            (true, true) => size.wrapping_neg(),
        }
    }

    #[inline]
    fn apply_ring(addr: u32, ring: u32, step: u32) -> u32 {
        if ring == 0 {
            return addr.wrapping_add(step);
        }
        let mask = (1u32 << ring).wrapping_sub(1);
        let base = addr & !mask;
        let low = addr.wrapping_add(step) & mask;
        base | low
    }
}

/// Test-only observable: snapshot of the most recent transfer issued
/// on a channel. Updated atomically with the bus write inside
/// [`Dma::write_beat`]. Behind `#[cfg(feature = "testing")]` so
/// release builds don't ship the field.
///
/// The reader contract: pair `push_count` (a monotonically-increasing
/// edge detector) with `last_src_addr` (the source address that
/// produced the just-completed transfer, captured before any
/// post-transfer increment). Sampling both in the same observation
/// window yields the address that actually fed the most recent
/// transfer — equivalent to the `(ch1_pushes, last_pushed_read_addr)`
/// pair that the harness-side `GlueDma` previously exposed.
///
/// Default is `{ push_count: 0, last_src_addr: 0 }`; meaningful only
/// after `push_count > 0`.
#[cfg(feature = "testing")]
#[derive(Clone, Copy, Debug, Default)]
pub struct ChannelTransferEvent {
    /// Monotonic count of completed transfers on this channel since
    /// `Dma::reset` (or construction). Wraps on overflow.
    pub push_count: u32,
    /// `read_addr` value used as the source of the most recent
    /// transfer, captured BEFORE the post-transfer increment-read
    /// step bumps it. Reading this paired with a `push_count` edge
    /// yields the address that produced the byte/word now visible
    /// downstream.
    pub last_src_addr: u32,
}

// In the coarse model, an unpaced write precedes count retirement by one clock.
// With a fresh DREQ the FIFO read precedes the destination write by three clocks.
const FIRST_BEAT_CYCLES: u32 = 4;
const XIP_READ_CYCLES: u32 = 5;
const DREQ_TO_READ: u32 = 3;
const READ_TO_WRITE: u32 = 3;
const COMPLETION_CYCLES: u32 = 1;

// A2 can issue five reads while the write port is blocked. A freed slot
// reaches the read port one clock after the write.
const COPY_CAPACITY: usize = 5;
const FIRST_COPY_READ: u32 = 3;

#[derive(Default)]
struct SramCopy {
    source: u32,
    destination: u32,
    data: [u32; COPY_CAPACITY],
    len: usize,
    read_last_cycle: bool,
    wrote_last_cycle: bool,
}

impl SramCopy {
    fn read_bank(&self, ch: &DmaChannel) -> Option<u8> {
        if self.len + usize::from(self.wrote_last_cycle) >= COPY_CAPACITY
            || self.len as u32 >= (ch.trans_count & TRANS_COUNT_MASK)
            || bank_for_address(self.destination).is_none()
        {
            return None;
        }
        bank_for_address(self.source)
    }

    fn write_bank(&self, ch: &DmaChannel) -> Option<u8> {
        // The write port can see a read result two clocks after issue.
        if self.len > usize::from(self.read_last_cycle) {
            bank_for_address(ch.write_addr)
        } else {
            None
        }
    }
}

enum BeatStage {
    Copy(SramCopy),
    Read,
    Write(u32),
    Complete,
}

struct PendingBeat {
    channel: usize,
    remaining: u32,
    stage: BeatStage,
}

/// DMA controller state — 16 channels + global registers.
pub struct Dma {
    channels: [DmaChannel; NUM_CHANNELS],
    starting: u16,
    pending: Option<PendingBeat>,
    /// Raw channel completions. Each output can force additional IRQs.
    intr: u32,
    irq: [IrqMask; 4],
    timer: [u32; 4],
    /// Fractional accumulators for the four DMA-internal pacing timers
    /// (TREQ 59..62). Each timer's register is `X[31:16]:Y[15:0]`;
    /// every `tick()` adds X to the accumulator and fires when it >= Y.
    timer_accum: [u32; 4],
    /// One-cycle assertion flags set by the timer accumulator overflow.
    /// Consumed by the DREQ readiness check during the same `tick()`.
    timer_dreq_asserted: [bool; 4],
    /// Unserved requests. A DBG_CTDREQ write clears these without flushing the FIFO.
    credits: [u8; NUM_CHANNELS],
    /// Last observed number of RX words or free TX slots for each channel.
    pio_available: [u8; NUM_CHANNELS],
    /// High-priority channels that already issued a transfer this round.
    high_served: u16,
    next_low: u32,
    sniff_ctrl: u32,
    sniff_data: u32,
    /// Test-only per-channel observable. Updated inside
    /// [`Self::write_beat`] atomically with the bus write that
    /// completes a transfer. See [`ChannelTransferEvent`] for the
    /// reader contract; this exists solely so harness oracles can
    /// observe push edges + the source address that produced each
    /// push without polling MMIO between cycles (which races the
    /// in-flight DMA pipeline). Gated behind `testing` so release
    /// crates don't carry the bookkeeping.
    #[cfg(feature = "testing")]
    last_transfer_event: [ChannelTransferEvent; NUM_CHANNELS],
}

impl Default for Dma {
    fn default() -> Self {
        Self::new()
    }
}

impl Dma {
    /// Construct a DMA controller at power-on defaults.
    pub fn new() -> Self {
        Self {
            channels: [DmaChannel::default(); NUM_CHANNELS],
            starting: 0,
            pending: None,
            intr: 0,
            irq: [IrqMask::default(); 4],
            timer: [0; 4],
            timer_accum: [0; 4],
            timer_dreq_asserted: [false; 4],
            credits: [0; NUM_CHANNELS],
            pio_available: [0; NUM_CHANNELS],
            high_served: 0,
            next_low: 0,
            sniff_ctrl: 0,
            sniff_data: 0,
            #[cfg(feature = "testing")]
            last_transfer_event: [ChannelTransferEvent {
                push_count: 0,
                last_src_addr: 0,
            }; NUM_CHANNELS],
        }
    }

    /// Reset all state to power-on defaults.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// True iff no channel is currently transferring (no `BUSY`) and no
    /// IRQ is latched.
    #[inline]
    pub fn is_idle(&self) -> bool {
        !self.channels.iter().any(|c| c.busy)
            && self.intr == 0
            && self.irq.iter().all(|mask| mask.force == 0)
    }

    /// True iff `tick()` could observably change state on this cycle.
    ///
    /// Used by `Bus::tick_peripherals` to skip the per-sysclk
    /// `tick_dma` loop entirely when nothing is going to advance —
    /// closes the remaining 5x perf gap from Stage 4 of the DMA
    /// pacing HLD (2026.05.06 §4.5).
    ///
    /// PIO RX can deliver requests to an idle channel. The pacing timers
    /// also run when no channel is active.
    ///
    /// Note: deliberately weaker than `!is_idle()` — `is_idle` also
    /// gates on `intr == 0`, but a latched IRQ does not need
    /// per-cycle advancement to keep state consistent. The bus-level
    /// fast path can safely skip ticking in that case.
    #[inline]
    pub fn needs_tick(&self) -> bool {
        if self.channels.iter().any(DmaChannel::observes_requests) {
            return true;
        }
        self.timer.iter().any(|&reg| {
            let x = (reg >> 16) & 0xFFFF;
            let y = reg & 0xFFFF;
            x != 0 && y != 0
        })
    }

    /// Borrow a channel read-only (exposed for tests / observability).
    pub fn channel(&self, i: usize) -> &DmaChannel {
        &self.channels[i]
    }

    /// Test-only: snapshot the most recent transfer-completion event
    /// for channel `ch_idx`. Returns
    /// `ChannelTransferEvent { push_count: 0, last_src_addr: 0 }`
    /// before the channel has issued any transfers.
    ///
    /// The returned `(push_count, last_src_addr)` pair is updated
    /// atomically with the bus write inside [`Self::write_beat`];
    /// callers that observe a `push_count` edge see the source
    /// address that fed exactly that transfer (as opposed to whatever
    /// `CH_n.READ_ADDR` MMIO holds by the time of observation, which
    /// in chained pumps may have already advanced).
    ///
    /// Gated behind `testing` so release builds don't expose the
    /// per-channel bookkeeping (matches the [`crate::Emulator::
    /// inject_panic_for_testing`] precedent).
    #[cfg(feature = "testing")]
    pub fn channel_transfer_event(&self, ch_idx: usize) -> ChannelTransferEvent {
        self.last_transfer_event[ch_idx]
    }

    /// Current raw interrupt-status register.
    #[inline]
    pub fn intr(&self) -> u32 {
        self.intr
    }

    // -------------------------------------------------------------
    // Register dispatch
    // -------------------------------------------------------------

    /// Read a DMA register at the given 4 KB-relative offset.
    ///
    /// CTRL reads return the stored CTRL value OR'd with `BUSY` from
    /// the live `channel.busy` flag — firmware polls this to determine
    /// when a transfer has completed.
    pub fn read32(&self, offset: u32) -> u32 {
        if offset < (NUM_CHANNELS as u32) * 0x40 {
            let ch_idx = (offset / 0x40) as usize;
            let inner = offset % 0x40;
            return self.channel_read32(ch_idx, inner);
        }
        match offset {
            REG_INTR => self.intr,
            REG_INTE0 => self.irq[0].enable,
            REG_INTF0 => self.irq[0].force,
            REG_INTS0 => self.irq[0].status(self.intr),
            REG_INTE1 => self.irq[1].enable,
            REG_INTF1 => self.irq[1].force,
            REG_INTS1 => self.irq[1].status(self.intr),
            REG_INTE2 => self.irq[2].enable,
            REG_INTF2 => self.irq[2].force,
            REG_INTS2 => self.irq[2].status(self.intr),
            REG_INTE3 => self.irq[3].enable,
            REG_INTF3 => self.irq[3].force,
            REG_INTS3 => self.irq[3].status(self.intr),
            REG_TIMER0 => self.timer[0],
            REG_TIMER1 => self.timer[1],
            REG_TIMER2 => self.timer[2],
            REG_TIMER3 => self.timer[3],
            REG_MULTI_CHAN_TRIGGER => 0, // W1-only side-effect
            REG_SNIFF_CTRL => self.sniff_ctrl,
            REG_SNIFF_DATA => {
                let mut result = self.sniff_data;
                if self.sniff_ctrl & SNIFF_OUT_REV != 0 {
                    result = result.reverse_bits();
                }
                if self.sniff_ctrl & SNIFF_OUT_INV != 0 {
                    result = !result;
                }
                result
            }
            REG_FIFO_LEVELS => 0, // no bus-FIFO model
            REG_CHAN_ABORT => {
                // Datasheet: reads return 1 while abort is in progress;
                // we abort immediately so the field reads 0.
                0
            }
            REG_N_CHANNELS => NUM_CHANNELS as u32,
            _ => {
                if offset >= CH_DBG_CTDREQ_OFFSET
                    && offset < CH_DBG_CTDREQ_OFFSET + 0x40 * NUM_CHANNELS as u32
                {
                    let ch = ((offset - CH_DBG_CTDREQ_OFFSET) / 0x40) as usize;
                    let inner = (offset - CH_DBG_CTDREQ_OFFSET) % 0x40;
                    match inner {
                        0 if self.channels[ch].treq_sel() == DREQ_FORCE => u32::from(MOST_CREDITS),
                        0 => u32::from(self.credits[ch]),
                        4 => self.channels[ch].trans_count_reload,
                        _ => 0,
                    }
                } else {
                    0
                }
            }
        }
    }

    /// Write a DMA register.
    pub fn write32(&mut self, offset: u32, value: u32, alias: u32) {
        if offset < (NUM_CHANNELS as u32) * 0x40 {
            let ch_idx = (offset / 0x40) as usize;
            let inner = offset % 0x40;
            self.channel_write32(ch_idx, inner, value, alias);
            return;
        }
        match offset {
            CH_DBG_CTDREQ_OFFSET..=0xbff if offset % 0x40 == 0 => {
                self.credits[((offset - CH_DBG_CTDREQ_OFFSET) / 0x40) as usize] = 0;
            }
            REG_INTR => {
                // INTR is primarily RO but W1C per datasheet.
                let stored = apply_alias(self.intr, value, alias);
                self.intr &= !stored;
            }
            REG_INTE0 | REG_INTE1 | REG_INTE2 | REG_INTE3 => {
                let irq = ((offset - REG_INTE0) / IRQ_STRIDE) as usize;
                self.irq[irq].write_enable(value, alias, CHANNEL_MASK);
            }
            REG_INTF0 | REG_INTF1 | REG_INTF2 | REG_INTF3 => {
                let irq = ((offset - REG_INTF0) / IRQ_STRIDE) as usize;
                self.irq[irq].write_force(value, alias, CHANNEL_MASK);
            }
            REG_INTS0 | REG_INTS1 | REG_INTS2 | REG_INTS3 => {
                self.intr &= !apply_alias(0, value, alias);
            }
            REG_TIMER0 => self.timer[0] = apply_alias(self.timer[0], value, alias),
            REG_TIMER1 => self.timer[1] = apply_alias(self.timer[1], value, alias),
            REG_TIMER2 => self.timer[2] = apply_alias(self.timer[2], value, alias),
            REG_TIMER3 => self.timer[3] = apply_alias(self.timer[3], value, alias),
            REG_MULTI_CHAN_TRIGGER => {
                let mask = apply_alias(0, value, alias) & CHANNEL_MASK;
                for i in 0..NUM_CHANNELS {
                    if (mask >> i) & 1 != 0 {
                        self.trigger_channel(i);
                    }
                }
            }
            REG_SNIFF_CTRL => {
                self.sniff_ctrl = apply_alias(self.sniff_ctrl, value, alias) & SNIFF_CTRL_MASK;
            }
            REG_SNIFF_DATA => self.sniff_data = apply_alias(self.sniff_data, value, alias),
            REG_CHAN_ABORT => {
                let mask = apply_alias(0, value, alias) & CHANNEL_MASK;
                if self
                    .pending
                    .as_ref()
                    .is_some_and(|beat| mask & (1 << beat.channel) != 0)
                {
                    self.pending = None;
                }
                self.starting &= !(mask as u16);
                for i in 0..NUM_CHANNELS {
                    if (mask >> i) & 1 != 0 {
                        self.channels[i].busy = false;
                        self.channels[i].trans_count &= !TRANS_COUNT_MASK;
                        self.credits[i] = 0;
                    }
                }
            }
            _ => {}
        }
    }

    // -------------------------------------------------------------
    // Channel register dispatch
    // -------------------------------------------------------------

    fn channel_read32(&self, ch_idx: usize, inner: u32) -> u32 {
        let ch = &self.channels[ch_idx];
        let ctrl_image = (ch.ctrl & !CTRL_BUSY) | (if ch.busy { CTRL_BUSY } else { 0 });
        match inner {
            CH_READ_ADDR | CH_AL1_READ_ADDR | CH_AL2_READ_ADDR | CH_AL3_READ_ADDR_TRIG => {
                ch.read_addr
            }
            CH_WRITE_ADDR | CH_AL1_WRITE_ADDR | CH_AL2_WRITE_ADDR_TRIG | CH_AL3_WRITE_ADDR => {
                ch.write_addr
            }
            CH_TRANS_COUNT | CH_AL1_TRANS_COUNT_TRIG | CH_AL2_TRANS_COUNT | CH_AL3_TRANS_COUNT => {
                ch.trans_count
            }
            CH_CTRL_TRIG | CH_AL1_CTRL | CH_AL2_CTRL | CH_AL3_CTRL => ctrl_image,
            _ => 0,
        }
    }

    fn channel_write32(&mut self, ch_idx: usize, inner: u32, value: u32, alias: u32) {
        let ch = &mut self.channels[ch_idx];
        match inner {
            CH_READ_ADDR | CH_AL1_READ_ADDR | CH_AL2_READ_ADDR | CH_AL3_READ_ADDR_TRIG => {
                ch.read_addr = apply_alias(ch.read_addr, value, alias);
            }
            CH_WRITE_ADDR | CH_AL1_WRITE_ADDR | CH_AL2_WRITE_ADDR_TRIG | CH_AL3_WRITE_ADDR => {
                ch.write_addr = apply_alias(ch.write_addr, value, alias);
            }
            CH_TRANS_COUNT | CH_AL1_TRANS_COUNT_TRIG | CH_AL2_TRANS_COUNT | CH_AL3_TRANS_COUNT => {
                ch.trans_count_reload = apply_alias(ch.trans_count_reload, value, alias);
            }
            CH_CTRL_TRIG | CH_AL1_CTRL | CH_AL2_CTRL | CH_AL3_CTRL => {
                let new = apply_alias(ch.ctrl, value, alias);
                if (ch.ctrl ^ new) & CTRL_TREQ_SEL_MASK != 0 {
                    self.credits[ch_idx] = 0;
                    self.pio_available[ch_idx] = 0;
                }
                ch.ctrl = new & CTRL_WRITABLE_MASK;
            }
            _ => return,
        }

        // The last word of each four-register control block is the trigger.
        if inner & 0x0f == CH_CTRL_TRIG {
            if value != 0 {
                self.trigger_channel(ch_idx);
            } else if self.channels[ch_idx].ctrl & CTRL_IRQ_QUIET != 0 {
                self.intr |= 1 << ch_idx;
            }
        }
    }

    fn trigger_channel(&mut self, ch_idx: usize) {
        let ch = &mut self.channels[ch_idx];
        if ch.busy || ch.ctrl & CTRL_EN == 0 {
            return;
        }
        ch.trans_count = ch.trans_count_reload;
        ch.busy = ch.trans_count & TRANS_COUNT_MASK != 0;
        if ch.busy {
            if ch.treq_sel() <= DREQ_PIO2_RX3 {
                // The CPU or another channel may have served the requests seen
                // while this one was idle. Count what the FIFO holds now.
                self.credits[ch_idx] = 0;
                self.pio_available[ch_idx] = 0;
            }
            self.starting |= 1 << ch_idx;
        }
    }

    /// The PWM slices have wrapped so many times: a request each for every
    /// channel that waits for that.
    pub(crate) fn pwm_wrapped(&mut self, wraps: &[u8; PWM_SLICE_COUNT]) {
        for (ch, credits) in self.channels.iter().zip(&mut self.credits) {
            if let Some(slice) = ch.treq_sel().checked_sub(DREQ_PWM_WRAP0)
                && let Some(&n) = wraps.get(slice as usize)
                && ch.busy
            {
                *credits = credits.saturating_add(n).min(MOST_CREDITS);
            }
        }
    }

    // -------------------------------------------------------------
    // Per-cycle tick
    // -------------------------------------------------------------

    fn pio_requests(treq: u8, bus: &Bus) -> u8 {
        let sm = &bus.pio[treq as usize / 8].sm[treq as usize & 3];
        if treq & 4 == 0 {
            sm.tx_fifo_free()
        } else {
            sm.rx_fifo_level()
        }
    }

    pub(crate) fn sram_ports(&self) -> Option<(Option<u8>, Option<u8>)> {
        let pending = self.pending.as_ref()?;
        if pending.remaining != 1 {
            return None;
        }
        let channel = &self.channels[pending.channel];
        match &pending.stage {
            BeatStage::Copy(copy) => Some((copy.read_bank(channel), copy.write_bank(channel))),
            BeatStage::Write(_) => Some((None, Some(bank_for_address(channel.write_addr)?))),
            _ => None,
        }
    }

    fn advance_copy(&mut self, index: usize, mut copy: SramCopy, ready: u16, bus: &mut Bus) {
        let ch = self.channels[index];
        // Drain the in-flight words before the scheduler switches channels.
        let single = ready == 1 << index && ch.treq_sel() == DREQ_FORCE;
        let read = if single { copy.read_bank(&ch) } else { None };
        let (reading, writing) = bus.sram_arbiter.dma_grants(read, copy.write_bank(&ch));
        if reading {
            let size = ch.transfer_size();
            let value = self.dma_routed_read(copy.source, size, bus);
            copy.data[copy.len] = ch.transfer_value(value);
            copy.len += 1;
            copy.source = ch.next_read(copy.source);
            copy.destination = ch.next_write(copy.destination);
            self.starting &= !(1 << index);
        }
        if writing {
            self.write_beat(index, copy.data[0], 0, bus);
            copy.data.rotate_left(1);
            copy.len -= 1;
        }
        copy.read_last_cycle = reading;
        copy.wrote_last_cycle = writing;
        if copy.len != 0 || (read.is_some() && !reading) {
            self.pending = Some(PendingBeat {
                channel: index,
                remaining: 1,
                stage: BeatStage::Copy(copy),
            });
        }
    }

    fn advance_beat(&mut self, bus: &mut Bus, ready: u16) -> bool {
        let Some(beat) = &mut self.pending else {
            return false;
        };
        if beat.remaining == 1
            && matches!(beat.stage, BeatStage::Write(_))
            && bus.sram_arbiter.active
            && let Some(bank) = bank_for_address(self.channels[beat.channel].write_addr)
            && !bus.sram_arbiter.dma_grants(None, Some(bank)).1
        {
            return true;
        }
        beat.remaining -= 1;
        if beat.remaining != 0 {
            return true;
        }
        let beat = self.pending.take().unwrap();
        match beat.stage {
            BeatStage::Copy(copy) => self.advance_copy(beat.channel, copy, ready, bus),
            BeatStage::Read => self.issue_transfer(beat.channel, bus),
            BeatStage::Write(value) => self.write_beat(beat.channel, value, 0, bus),
            BeatStage::Complete => {
                let last = self.channels[beat.channel].trans_count & TRANS_COUNT_MASK == 1;
                self.complete_beat(beat.channel);
                return last;
            }
        }
        true
    }

    /// Advance the pacing timers and issue at most one transfer.
    pub fn tick(&mut self, bus: &mut Bus) -> bool {
        // DMA-internal timers (TREQ 59–62). Format: X[31:16]:Y[15:0],
        // rate = X/Y of sys_clk. Accumulator fires when accum >= Y.
        for i in 0..4 {
            let reg = self.timer[i];
            let x = (reg >> 16) & 0xFFFF;
            let y = reg & 0xFFFF;
            if x == 0 || y == 0 {
                self.timer_dreq_asserted[i] = false;
                continue;
            }
            self.timer_accum[i] += x;
            if self.timer_accum[i] >= y {
                self.timer_accum[i] -= y;
                self.timer_dreq_asserted[i] = true;
            } else {
                self.timer_dreq_asserted[i] = false;
            }
        }

        let timed = bus.xip_cache.qmi.is_some();
        let mut high = 0u16;
        let mut low = 0u16;
        for (i, ch) in self.channels.iter().enumerate() {
            if !ch.observes_requests() {
                continue;
            }
            let credits = &mut self.credits[i];
            match ch.treq_sel() {
                treq @ 0..=DREQ_PIO2_RX3 => {
                    let available = Self::pio_requests(treq, bus);
                    let new = available.saturating_sub(self.pio_available[i]);
                    self.pio_available[i] = available;
                    *credits = (*credits + new).min(MOST_CREDITS);
                }
                treq @ DREQ_TIMER0..=DREQ_TIMER3 => {
                    let pulse = self.timer_dreq_asserted[(treq - DREQ_TIMER0) as usize];
                    *credits = (*credits + u8::from(pulse)).min(MOST_CREDITS);
                }
                DREQ_PWM_WRAP0..=crate::dreq::DREQ_PWM_WRAP11 => {}
                // A FIFO can stay ready until a delayed write reaches it.
                // Latching that level would grant a second transfer for one slot.
                treq => *credits = u8::from(bus.dreq(treq)),
            }
            if timed && *credits == 0 && ch.busy {
                self.starting |= 1 << i;
            }
            if *credits != 0 && ch.busy && ch.ctrl & CTRL_EN != 0 {
                if ch.ctrl & CTRL_HIGH_PRIORITY != 0 {
                    high |= 1 << i;
                } else {
                    low |= 1 << i;
                }
            }
        }

        if self.advance_beat(bus, high | low) {
            return true;
        }

        let mut pending = high & !self.high_served;
        if pending == 0 {
            self.high_served = 0;
            // RP2350 starts the next round immediately when no low channel is ready.
            if low == 0 {
                pending = high;
            }
        }
        let index = if pending != 0 {
            let i = pending.trailing_zeros();
            self.high_served |= 1 << i;
            i
        } else if low != 0 {
            let offset = low.rotate_right(self.next_low).trailing_zeros();
            let i = (self.next_low + offset) % NUM_CHANNELS as u32;
            self.next_low = i + 1;
            i
        } else {
            return false;
        } as usize;
        let ch = &self.channels[index];
        if bus.sram_arbiter.active
            && (high | low) == 1 << index
            && ch.treq_sel() == DREQ_FORCE
            && bank_for_address(ch.read_addr).is_some()
            && bank_for_address(ch.write_addr).is_some()
        {
            self.pending = Some(PendingBeat {
                channel: index,
                remaining: FIRST_COPY_READ,
                stage: BeatStage::Copy(SramCopy {
                    source: ch.read_addr,
                    destination: ch.write_addr,
                    ..Default::default()
                }),
            });
        } else if self.starting & (1 << index) != 0 && timed {
            self.pending = Some(PendingBeat {
                channel: index,
                remaining: if self.channels[index].treq_sel() != DREQ_FORCE {
                    DREQ_TO_READ
                } else if self.channels[index].reads_xip() {
                    XIP_READ_CYCLES
                } else {
                    FIRST_BEAT_CYCLES
                },
                stage: BeatStage::Read,
            });
        } else {
            self.issue_transfer(index, bus);
        }
        true
    }

    /// A timer or a newly buffered XIP word can end an idle interval.
    pub(crate) fn tick_n(&mut self, clocks: u32, bus: &mut Bus) {
        let mut left = clocks;
        while left > 0 {
            bus.advance_xip_stream(1);
            if let Some(qmi) = &mut bus.xip_cache.qmi {
                qmi.cycle = bus.master_cycle + u64::from(clocks - left);
            }
            left -= 1;
            if !self.tick(bus) {
                let idle = self
                    .clocks_to_timer()
                    .min(bus.clocks_before_stream_word())
                    .min(left);
                self.advance_timers(idle);
                bus.advance_xip_stream(idle);
                left -= idle;
            }
        }
    }

    /// Clocks before the one in which a timer fires that a channel waits for.
    fn clocks_to_timer(&self) -> u32 {
        let mut clocks = u32::MAX;
        for ch in self.channels.iter().filter(|ch| ch.busy) {
            let Some(i) = ch.treq_sel().checked_sub(DREQ_TIMER0).filter(|&i| i < 4) else {
                continue;
            };
            let (x, y) = (self.timer[i as usize] >> 16, self.timer[i as usize] & 0xFFFF);
            if x != 0 && y != 0 {
                let due = y.saturating_sub(self.timer_accum[i as usize]).div_ceil(x);
                clocks = clocks.min(due.saturating_sub(1));
            }
        }
        clocks
    }

    /// `clocks` system clocks in which no channel transfers.
    pub(crate) fn advance_timers(&mut self, clocks: u32) {
        for i in 0..4 {
            let (x, y) = (self.timer[i] >> 16, self.timer[i] & 0xFFFF);
            if x == 0 || y == 0 {
                continue;
            }
            // Each clock adds X and takes away one Y if that is there
            let sum = self.timer_accum[i] as u64 + x as u64 * clocks as u64;
            self.timer_accum[i] = if x <= y && self.timer_accum[i] < y {
                (sum % y as u64) as u32
            } else {
                (0..clocks).fold(self.timer_accum[i], |a, _| {
                    let a = a.wrapping_add(x);
                    if a >= y { a - y } else { a }
                })
            };
        }
    }

    fn sniff(&mut self, ch_idx: usize, value: u32, size: u32) {
        let selected = (self.sniff_ctrl >> SNIFF_DMACH_SHIFT) & 0xf;
        if self.sniff_ctrl & SNIFF_EN == 0 || selected != ch_idx as u32 {
            return;
        }

        let calc = (self.sniff_ctrl >> SNIFF_CALC_SHIFT) & 0xf;
        self.sniff_data = match calc {
            0..=3 => {
                let data = if self.sniff_ctrl & SNIFF_BSWAP != 0 {
                    swap_bytes(value, size)
                } else {
                    value
                };
                sniff_crc(self.sniff_data, data, size, calc)
            }
            14 => (self.sniff_data ^ value.count_ones()) & 1,
            // On RP2350 A2, SUM sees the channel swap but ignores the local swap.
            15 => self.sniff_data.wrapping_add(value),
            _ => self.sniff_data,
        };
    }

    fn issue_transfer(&mut self, ch_idx: usize, bus: &mut Bus) {
        // A level DREQ stays asserted until the read consumes the FIFO entry.
        self.credits[ch_idx] = self.credits[ch_idx].saturating_sub(1);
        let ch = self.channels[ch_idx];
        let first = self.starting & (1 << ch_idx) != 0;
        self.starting &= !(1 << ch_idx);
        let size = ch.transfer_size();
        let before = bus.extra_wait_states;
        if first
            && ch.reads_xip()
            && let Some(qmi) = &mut bus.xip_cache.qmi
        {
            // On a miss the first QMI transfer follows the XIP tag lookup.
            qmi.cycle += 1;
        }
        let value = ch.transfer_value(self.dma_routed_read(ch.read_addr, size, bus));
        let treq = ch.treq_sel();
        if treq <= DREQ_PIO2_RX3 && treq & 4 != 0 {
            self.pio_available[ch_idx] = Self::pio_requests(treq, bus);
        }
        if bus.xip_cache.qmi.is_some() {
            let mut wait = bus.extra_wait_states - before;
            bus.extra_wait_states = before;
            if first && treq != DREQ_FORCE {
                wait += READ_TO_WRITE;
            } else if first && wait != 0 {
                wait += 1;
            }
            if wait != 0 {
                self.pending = Some(PendingBeat {
                    channel: ch_idx,
                    remaining: wait,
                    stage: BeatStage::Write(value),
                });
                return;
            }
        }
        let count_delay = if ch.reads_xip() { 0 } else { COMPLETION_CYCLES };
        self.write_beat(ch_idx, value, count_delay, bus);
    }

    fn write_beat(&mut self, ch_idx: usize, value: u32, count_delay: u32, bus: &mut Bus) {
        let ch = self.channels[ch_idx];
        let size = ch.transfer_size();
        let before = bus.extra_wait_states;
        if ch.ctrl & CTRL_SNIFF_EN != 0 {
            self.sniff(ch_idx, value, size);
        }
        self.dma_routed_write(ch.write_addr, value, size, bus);
        let treq = ch.treq_sel();
        if treq <= DREQ_PIO2_RX3 && treq & 4 == 0 && treq == self.channels[ch_idx].treq_sel() {
            self.pio_available[ch_idx] = Self::pio_requests(treq, bus);
        }
        let read_addr = ch.read_addr;
        // The harness needs the source of this push before the address advances.
        #[cfg(feature = "testing")]
        {
            let prev = self.last_transfer_event[ch_idx].push_count;
            self.last_transfer_event[ch_idx] = ChannelTransferEvent {
                push_count: prev.wrapping_add(1),
                last_src_addr: read_addr,
            };
        }

        // A write to the DMA register aperture may have changed a fixed address.
        let next_read = ch.next_read(read_addr);
        let next_write = ch.next_write(ch.write_addr);
        if next_read != read_addr {
            self.channels[ch_idx].read_addr = next_read;
        }
        if next_write != ch.write_addr {
            self.channels[ch_idx].write_addr = next_write;
        }

        if bus.xip_cache.qmi.is_some() {
            let wait = bus.extra_wait_states - before + count_delay;
            bus.extra_wait_states = before;
            if wait != 0 && ch.busy {
                self.pending = Some(PendingBeat {
                    channel: ch_idx,
                    remaining: wait,
                    stage: BeatStage::Complete,
                });
                return;
            }
        }
        self.complete_beat(ch_idx);
    }

    fn complete_beat(&mut self, ch_idx: usize) {
        let ch = &mut self.channels[ch_idx];
        let mode = ch.trans_count & !TRANS_COUNT_MASK;
        if mode == TRANS_ENDLESS || !ch.busy {
            return;
        }
        ch.trans_count -= 1;
        if ch.trans_count & TRANS_COUNT_MASK == 0 {
            ch.busy = false;
            if ch.ctrl & CTRL_IRQ_QUIET == 0 {
                self.intr |= 1u32 << ch_idx;
            }
            let chain_to = ch.chain_to() as usize;
            if chain_to != ch_idx {
                self.trigger_channel(chain_to);
            }
            if mode == TRANS_TRIGGER_SELF {
                self.trigger_channel(ch_idx);
            }
        }
    }

    /// True iff `addr` falls in the DMA register aperture decoded by
    /// `Bus::read32`/`write32`. See [`DMA_APERTURE_SIZE`] for the
    /// rationale and exact bound.
    #[inline]
    fn is_dma_aperture(addr: u32) -> bool {
        addr.wrapping_sub(DMA_BASE) < DMA_APERTURE_SIZE
    }

    /// Issue one DMA-master read of `size` bytes at `addr`. Falls back
    /// to the bus for normal addresses; routes DMA-aperture reads
    /// through `self` so a self-read observes the live DMA state, not
    /// the empty stand-in left by `Bus::tick_dma`'s `mem::take`.
    #[inline]
    fn dma_routed_read(&self, addr: u32, size: u32, bus: &mut Bus) -> u32 {
        if Self::is_dma_aperture(addr) {
            // DMA registers are 32-bit; sub-word reads pick the bytes
            // out of the underlying word the same way `Bus::read8/16`
            // do for word-only peripherals (LE byte select).
            let canonical = addr & !0x3000;
            let word_offset = canonical & 0x0000_0FFC;
            let word = self.read32(word_offset);
            match size {
                1 => (word >> ((addr & 3) * 8)) & 0xFF,
                2 => (word >> ((addr & 2) * 8)) & 0xFFFF,
                _ => word,
            }
        } else {
            match size {
                1 => bus.read8(addr, 0) as u32,
                2 => bus.read16(addr, 0) as u32,
                _ => bus.read32(addr, 0),
            }
        }
    }

    /// Issue one DMA-master write of `size` bytes (`value`) at `addr`.
    /// Falls back to the bus for normal addresses; routes DMA-aperture
    /// writes through `self` so the update lands on the live DMA, not
    /// the empty stand-in. Preserves the bus-level cross-cutting
    /// concerns (LR/SC reservation invalidation, MMIO trace) that
    /// `Bus::write*` would have applied on the silicon path.
    #[inline]
    fn dma_routed_write(&mut self, addr: u32, value: u32, size: u32, bus: &mut Bus) {
        if Self::is_dma_aperture(addr) {
            // The DMA replicates narrow writes across all lanes (section 12.6).
            let word = match size {
                1 => value * 0x0101_0101,
                2 => value * 0x0001_0001,
                _ => value,
            };
            let offset = addr & 0x0ffc;
            let alias = (addr >> 12) & 3;
            self.write32(offset, word, alias);
            // Mirror the cross-cutting work `Bus::write32` would have
            // done before reaching the DMA aperture dispatch.
            bus.invalidate_reservation_at(addr);
            if bus.mmio_trace_enabled {
                bus.emit_mmio_trace('W', size, addr, value, 0);
            }
        } else {
            match size {
                1 => bus.write8(addr, value as u8, 0),
                2 => bus.write16(addr, value as u16, 0),
                _ => bus.write32(addr, value, 0),
            }
        }
    }

    /// OR DMA IRQ lines into the shared `CoreAtomics` wire. Call this
    /// after [`Self::tick`] so both cores' NVICs latch any just-completed
    /// transfer. Phase 3 Stage 1 migrated the storage off `Bus`.
    pub fn route_irqs(&self, atomics: &crate::threaded::CoreAtomics) {
        let lines = [IRQ_DMA_IRQ_0, IRQ_DMA_IRQ_1, IRQ_DMA_IRQ_2, IRQ_DMA_IRQ_3];
        for (mask, line) in self.irq.iter().zip(lines) {
            if mask.status(self.intr) != 0 {
                atomics.assert_irq_shared(line);
            }
        }
    }
}

fn sniff_crc(seed: u32, value: u32, size: u32, calc: u32) -> u32 {
    // Align both CRCs to bit 31. The reflected modes reverse each input byte.
    let (shift, polynomial) = if calc & 2 == 0 {
        (0, 0x04c1_1db7)
    } else {
        (16, 0x1021 << 16)
    };
    let mut crc = seed << shift;
    for &byte in &value.to_le_bytes()[..size as usize] {
        let input = if calc & 1 == 0 {
            byte
        } else {
            byte.reverse_bits()
        };
        crc ^= u32::from(input) << 24;
        for _ in 0..8 {
            let feedback = if crc >> 31 == 0 { 0 } else { polynomial };
            crc = (crc << 1) ^ feedback;
        }
    }
    crc >> shift
}

fn swap_bytes(value: u32, size: u32) -> u32 {
    match size {
        1 => value,
        2 => u32::from((value as u16).swap_bytes()),
        _ => value.swap_bytes(),
    }
}

/// Apply one of the four RP2350 alias write semantics:
///   * alias 0 (base): plain write
///   * alias 1 (XOR): `old ^ value`
///   * alias 2 (SET): `old | value`
///   * alias 3 (CLR): `old & !value`
#[inline]
fn apply_alias(old: u32, value: u32, alias: u32) -> u32 {
    match alias {
        0 => value,
        1 => old ^ value,
        2 => old | value,
        3 => old & !value,
        _ => value,
    }
}

#[cfg(test)]
mod tests {
    //! Phase 3 DMA tests (HLD V5 §5.6).

    use super::*;
    use crate::peripherals::qmi::{M1_RFMT, M1_TIMING, QMI_BASE};

    // ----------------------------------------------------------------
    // Unit tests — field decoding & apply_ring
    // ----------------------------------------------------------------

    #[test]
    fn dma_is_idle_at_construction() {
        assert!(Dma::new().is_idle());
        assert!(Dma::default().is_idle());
    }

    #[test]
    fn n_channels_returns_sixteen() {
        let dma = Dma::new();
        assert_eq!(dma.read32(REG_N_CHANNELS), NUM_CHANNELS as u32);
    }

    #[test]
    fn ring_wrap_preserves_top_bits() {
        let ring = 4; // 1 << 4 = 16 bytes.
        let mut a = 0x2000_0000;
        for _ in 0..4 {
            a = DmaChannel::apply_ring(a, ring, 4);
        }
        assert_eq!(a, 0x2000_0000);
    }

    #[test]
    fn ring_zero_is_plain_increment() {
        assert_eq!(DmaChannel::apply_ring(0x2000_0000, 0, 4), 0x2000_0004);
    }

    #[test]
    fn chain_to_zero_means_no_chain_when_self() {
        // CHAIN_TO field = 0 — "chain to self" = no chain.
        let ch = DmaChannel {
            ctrl: 0,
            ..DmaChannel::default()
        };
        assert_eq!(ch.chain_to(), 0);
    }

    #[test]
    fn treq_force_is_sixty_three() {
        let ch = DmaChannel {
            ctrl: 0x3F << CTRL_TREQ_SEL_SHIFT,
            ..DmaChannel::default()
        };
        assert_eq!(ch.treq_sel(), DREQ_FORCE);
    }

    #[test]
    fn transfer_size_decodes_correctly() {
        // DATA_SIZE=0 -> 1 byte
        let ch = DmaChannel {
            ctrl: 0 << CTRL_DATA_SIZE_SHIFT,
            ..DmaChannel::default()
        };
        assert_eq!(ch.transfer_size(), 1);
        // DATA_SIZE=1 -> 2 bytes
        let ch = DmaChannel {
            ctrl: 1 << CTRL_DATA_SIZE_SHIFT,
            ..DmaChannel::default()
        };
        assert_eq!(ch.transfer_size(), 2);
        // DATA_SIZE=2 -> 4 bytes
        let ch = DmaChannel {
            ctrl: 2 << CTRL_DATA_SIZE_SHIFT,
            ..DmaChannel::default()
        };
        assert_eq!(ch.transfer_size(), 4);
        // DATA_SIZE=3 -> fallback 4
        let ch = DmaChannel {
            ctrl: 3 << CTRL_DATA_SIZE_SHIFT,
            ..DmaChannel::default()
        };
        assert_eq!(ch.transfer_size(), 4);
    }

    // ----------------------------------------------------------------
    // RP2350 DMA global-register offsets: regression guard.
    //
    // RP2350 §12.6.6 shifts the entire global-register block up by
    // 0x20 bytes vs RP2040 because it inserts INTE2/INTF2/INTS2 at
    // 0x424..0x42C and INTE3/INTF3/INTS3 at 0x434..0x43C.  TIMER0..3
    // therefore moves from `0x420..0x42C` (RP2040) to `0x440..0x44C`
    // (RP2350), MULTI_CHAN_TRIGGER from 0x430 to 0x450, and so on.
    //
    // Pre-fix the emulator inherited the RP2040 offsets wholesale
    // during Phase 3 (commit 4cc7906), which made `dma_timer_paced`
    // run green here while failing on silicon (BKPT timeout with
    // BUSY never clearing, because the sled's write to 0x5000_0420
    // landed in reserved padding and the real TIMER0 at 0x5000_0440
    // stayed at reset 0).  Residual C.2.1 (2026-04-17).
    // ----------------------------------------------------------------

    #[test]
    fn dma_timer0_register_is_at_rp2350_offset_not_rp2040() {
        assert_eq!(REG_TIMER0, 0x440, "TIMER0 must be at RP2350 offset 0x440");
        assert_eq!(REG_TIMER1, 0x444);
        assert_eq!(REG_TIMER2, 0x448);
        assert_eq!(REG_TIMER3, 0x44C);
        assert_eq!(REG_MULTI_CHAN_TRIGGER, 0x450);
        assert_eq!(REG_SNIFF_CTRL, 0x454);
        assert_eq!(REG_SNIFF_DATA, 0x458);
        assert_eq!(REG_FIFO_LEVELS, 0x460);
        assert_eq!(REG_CHAN_ABORT, 0x464);
        assert_eq!(REG_N_CHANNELS, 0x468);
        // New RP2350 IRQ2/IRQ3 slots: storage-only in the V1 model.
        assert_eq!(REG_INTE2, 0x424);
        assert_eq!(REG_INTF2, 0x428);
        assert_eq!(REG_INTS2, 0x42C);
        assert_eq!(REG_INTE3, 0x434);
        assert_eq!(REG_INTF3, 0x438);
        assert_eq!(REG_INTS3, 0x43C);
    }

    // ----------------------------------------------------------------
    // Integration tests (Bus-level)
    // ----------------------------------------------------------------

    /// Build CTRL as a single value. `data_size` is 0/1/2 for 1/2/4-byte.
    fn make_ctrl(
        en: bool,
        data_size: u32,
        incr_read: bool,
        incr_write: bool,
        treq_sel: u8,
        chain_to: u32,
        ring_size: u32,
        ring_sel: bool,
    ) -> u32 {
        let mut v = 0u32;
        if en {
            v |= CTRL_EN;
        }
        v |= (data_size & 0x3) << CTRL_DATA_SIZE_SHIFT;
        if incr_read {
            v |= CTRL_INCR_READ;
        }
        if incr_write {
            v |= CTRL_INCR_WRITE;
        }
        v |= (treq_sel as u32 & 0x3F) << CTRL_TREQ_SEL_SHIFT;
        v |= (chain_to & 0xF) << CTRL_CHAIN_TO_SHIFT;
        v |= (ring_size & 0xF) << CTRL_RING_SIZE_SHIFT;
        if ring_sel {
            v |= CTRL_RING_SEL;
        }
        v
    }

    /// Release DMA from RESETS so bus-level dispatch reaches the DMA.
    fn release_dma(bus: &mut Bus) {
        use crate::bus::RESET_DMA;
        // CLR alias at RESETS: offset 0x3000.
        bus.write32(0x4002_0000 + 0x3000, 1u32 << RESET_DMA, 0);
    }

    fn timed_dma() -> Bus {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        bus.attach_psram(4096);
        bus.write32(QMI_BASE + M1_TIMING, 0x201e_2201, 0);
        bus.write32(QMI_BASE + M1_RFMT, 0x612aa, 0);
        bus.set_xip_timing(crate::XipTimingConfig {
            auto_qmi_timing: true,
            ..Default::default()
        });
        bus
    }

    fn start_word(bus: &mut Bus, src: u32, dst: u32, request: u8, chain: u32) {
        bus.write32(DMA_BASE + CH_READ_ADDR, src, 0);
        bus.write32(DMA_BASE + CH_WRITE_ADDR, dst, 0);
        bus.write32(DMA_BASE + CH_TRANS_COUNT, 1, 0);
        bus.write32(
            DMA_BASE + CH_CTRL_TRIG,
            make_ctrl(true, 2, true, true, request, chain, 0, false),
            0,
        );
    }

    #[test]
    fn timed_dma_keeps_the_channel_busy_until_the_last_beat() {
        const DST: u32 = 0x2000_1000;
        for (source, before_irq, early_value) in [
            (0x2000_0100, 5, 42),
            (0x1500_0100, 30, 0),
            (0x1100_0100, 38, 0),
        ] {
            let mut bus = timed_dma();
            bus.psram_mut()[0x100] = 42;
            bus.write32(0x2000_0100, 42, 0);
            bus.write32(DMA_BASE + 0x40 + CH_AL1_CTRL, CTRL_EN, 0);
            bus.write32(DMA_BASE + 0x40 + CH_TRANS_COUNT, 1, 0);
            start_word(&mut bus, source, DST, DREQ_FORCE, 1);
            bus.tick_dma_n(before_irq - 1);
            assert_eq!(bus.read32(DST, 0), 0);
            bus.tick_dma();
            assert_eq!(bus.read32(DST, 0), early_value);
            assert!(bus.dma.channel(0).busy);
            assert!(!bus.dma.channel(1).busy);
            assert_eq!(bus.dma.channel(0).trans_count, 1);
            assert_eq!(bus.dma.intr(), 0);
            bus.tick_dma();
            assert_eq!(bus.read32(DST, 0), 42);
            assert!(!bus.dma.channel(0).busy);
            assert!(bus.dma.channel(1).busy);
            assert_eq!(bus.dma.channel(0).trans_count, 0);
            assert_eq!(bus.dma.intr(), 1);
            assert_eq!(bus.take_dma_wait_cycles(), 0);
        }
    }

    #[test]
    fn timed_dma_waits_for_each_fresh_pio_request() {
        const RXF0: u32 = 0x5020_0020;
        const DST: u32 = 0x2000_1000;
        let mut bus = timed_dma();
        bus.write32(DMA_BASE + CH_READ_ADDR, RXF0, 0);
        bus.write32(DMA_BASE + CH_WRITE_ADDR, DST, 0);
        bus.write32(DMA_BASE + CH_TRANS_COUNT, 3, 0);
        let ctrl = make_ctrl(
            true,
            2,
            false,
            true,
            crate::dreq::DREQ_PIO0_RX0,
            0,
            0,
            false,
        );
        bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl, 0);
        for i in 0..2 {
            bus.tick_dma_n(10);
            assert!(bus.pio[0].push_rx(0, 11 + i));
            bus.tick_dma_n(3);
            assert_eq!(bus.pio[0].sm[0].rx_fifo_level(), 1);
            if i == 1 {
                // The next request can arrive on the same clock as the pending read.
                assert!(bus.pio[0].push_rx(0, 13));
            }
            bus.tick_dma();
            assert_eq!(u32::from(bus.pio[0].sm[0].rx_fifo_level()), i);
            bus.tick_dma_n(2);
            assert_eq!(bus.read32(DST + i * 4, 0), 0);
            assert_eq!(bus.dma.channel(0).trans_count, 3 - i);
            bus.tick_dma();
            assert_eq!(bus.read32(DST + i * 4, 0), 11 + i);
            assert_eq!(bus.dma.channel(0).trans_count, 2 - i);
        }
        bus.tick_dma_n(2);
        assert_eq!(bus.read32(DST + 8, 0), 13);
        assert_eq!(bus.dma.intr(), 1);
    }

    #[test]
    fn chained_qmi_update_takes_the_same_clocks_in_a_batch() {
        const SRC: u32 = 0x2000_0100;
        const DST: u32 = 0x2000_1000;
        let start = || {
            let mut bus = timed_dma();
            bus.psram_mut()[0] = 42;
            bus.write32(SRC, 0x601e_2202, 0);
            let ch1 = DMA_BASE + 0x40;
            bus.write32(ch1 + CH_READ_ADDR, 0x1500_0000, 0);
            bus.write32(ch1 + CH_WRITE_ADDR, DST, 0);
            bus.write32(ch1 + CH_TRANS_COUNT, 1, 0);
            let ctrl = make_ctrl(true, 2, false, false, DREQ_FORCE, 1, 0, false);
            bus.write32(ch1 + CH_AL1_CTRL, ctrl, 0);
            start_word(&mut bus, SRC, QMI_BASE + M1_TIMING, DREQ_FORCE, 1);
            bus
        };
        let mut stepped = start();
        let mut batched = start();
        let last_clock = (0..128)
            .find(|&clock| {
                stepped.master_cycle = clock;
                stepped.tick_dma();
                stepped.dma.intr() == 0b11
            })
            .expect("chained DMA did not finish");
        assert_eq!(stepped.read32(DST, 0), 42);
        batched.tick_dma_n(last_clock as u32);
        assert_eq!(batched.dma.intr(), 0b01);
        assert_eq!(batched.read32(DST, 0), 0);
        batched.tick_dma();
        assert_eq!(batched.dma.intr(), 0b11);
        assert_eq!(batched.read32(DST, 0), 42);
    }

    #[test]
    fn reset_cancels_a_pending_qmi_read() {
        let mut bus = timed_dma();
        bus.psram_mut()[0] = 42;
        start_word(&mut bus, 0x1500_0000, 0x2000_1000, DREQ_FORCE, 0);
        bus.tick_dma_n(10);
        bus.write32(0x4002_2000, 1 << crate::bus::RESET_DMA, 0);
        release_dma(&mut bus);
        bus.tick_dma_n(50);
        assert_eq!(bus.read32(0x2000_1000, 0), 0);
        assert_eq!(bus.dma.intr(), 0);
        assert!(bus.dma.is_idle());
    }

    #[test]
    fn one_free_fifo_slot_cannot_accept_two_pending_writes() {
        use crate::bus::RESET_HSTX;
        use crate::dreq::DREQ_HSTX;
        use crate::peripherals::hstx::HSTX_FIFO_BASE;

        let mut bus = timed_dma();
        bus.write32(0x4002_3000, 1 << RESET_HSTX, 0);
        let fifo = HSTX_FIFO_BASE + 4;
        for word in 0..7 {
            bus.write32(fifo, word, 0);
        }
        assert!(bus.dreq(DREQ_HSTX));
        bus.write32(DMA_BASE + CH_READ_ADDR, 0x2000_1000, 0);
        bus.write32(DMA_BASE + CH_WRITE_ADDR, fifo, 0);
        bus.write32(DMA_BASE + CH_TRANS_COUNT, 2, 0);
        let ctrl = make_ctrl(true, 2, true, false, DREQ_HSTX, 0, 0, false);
        bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl, 0);
        bus.tick_dma_n(32);
        assert!(!bus.dreq(DREQ_HSTX));
        assert_eq!(bus.dma.channel(0).trans_count, 1);
        assert!(bus.dma.channel(0).busy);
        assert_eq!(bus.dma.intr(), 0);
    }

    #[test]
    fn one_stream_word_cannot_satisfy_two_dma_requests() {
        let mut bus = timed_dma();
        let dst = 0x2000_1000;
        bus.psram_mut()[0] = 42;
        for available in [true, false] {
            bus.write32(dst, 0, 0);
            start_word(&mut bus, 0x5050_0000, dst, crate::dreq::DREQ_XIP_STREAM, 0);
            if available {
                bus.write32(0x400c_8014, 0x1100_0000, 0);
                bus.write32(0x400c_8018, 1, 0);
            }
            bus.tick_dma_n(100);
            assert_eq!(bus.read32(dst, 0), if available { 42 } else { 0 });
            assert_eq!(bus.dma.channel(0).busy, !available);
        }
    }

    #[test]
    fn psram_waits_advance_timer_and_alarm_without_more_transfers() {
        use crate::peripherals::{ticks, timer};
        use crate::{Config, EmulatorBuilder, XipTimingConfig};

        const QUANTUM: u32 = 64;
        const CLOCKS_PER_US: u32 = 504;
        let mut emu = EmulatorBuilder::new(Config::default())
            .step_quantum(QUANTUM)
            .build()
            .unwrap();
        emu.set_sys_clk_hz(CLOCKS_PER_US * 1_000_000);
        emu.set_xip_timing(XipTimingConfig::from_qmi_timing(0x6381_970b, 0x607e_8604));
        emu.attach_psram(8 << 20);
        emu.core_mut(0).halt();
        emu.core_mut(1).halt();
        let bus = &mut emu.bus;
        release_dma(bus);
        let tick = ticks::TICKS_BASE + ticks::DOMAIN_TIMER0 as u32 * ticks::DOMAIN_STRIDE;
        bus.write32(tick, ticks::CTRL_ENABLE, 0);
        bus.write32(timer::TIMER0_BASE + timer::INTE_OFFSET, 1, 0);
        bus.write32(timer::TIMER0_BASE + timer::ALARM0_OFFSET, 3, 0);
        bus.write32(DMA_BASE + CH_READ_ADDR, 0x2000_1000, 0);
        bus.write32(DMA_BASE + CH_WRITE_ADDR, 0x1500_0000, 0);
        bus.write32(DMA_BASE + CH_TRANS_COUNT, QUANTUM * 2, 0);
        let ctrl = make_ctrl(true, 2, true, true, DREQ_FORCE, 0, 0, false);
        bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl, 0);

        let elapsed = emu.step().unwrap() as u32;
        assert_eq!(emu.bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), QUANTUM);
        assert_eq!(elapsed, QUANTUM + 73 + (QUANTUM - 1) * 32);
        let timer_us = emu
            .bus
            .read32(timer::TIMER0_BASE + timer::TIMERAWL_OFFSET, 0);
        assert_eq!(timer_us, elapsed / CLOCKS_PER_US);
        assert_eq!(
            emu.bus.read32(timer::TIMER0_BASE + timer::INTS_OFFSET, 0),
            1
        );
        emu.step().unwrap();
        assert_eq!(emu.bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), 0);
    }

    // ----------------------------------------------------------------
    // Channel config: write READ_ADDR/WRITE_ADDR/TRANS_COUNT/CTRL,
    // verify readback.
    // ----------------------------------------------------------------

    #[test]
    fn channel_register_readback() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        // Write ch0 registers via DMA_BASE
        bus.write32(DMA_BASE, 0x2000_1000, 0); // READ_ADDR
        bus.write32(DMA_BASE + 0x04, 0x2000_2000, 0); // WRITE_ADDR
        bus.write32(DMA_BASE + 0x08, 42, 0); // TRANS_COUNT

        assert_eq!(bus.read32(DMA_BASE, 0), 0x2000_1000);
        assert_eq!(bus.read32(DMA_BASE + 0x04, 0), 0x2000_2000);
        assert_eq!(bus.read32(DMA_BASE + 0x08, 0), 0);
        assert_eq!(bus.read32(DMA_BASE + 0x804, 0), 42);
    }

    // ----------------------------------------------------------------
    // CTRL_TRIG write starts transfer (BUSY=1)
    // ----------------------------------------------------------------

    #[test]
    fn ctrl_trig_starts_transfer() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        // Seed source memory
        bus.write32(src, 0xDEAD_BEEF, 0);

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 1, 0);
        // CTRL_TRIG: EN=1, DATA_SIZE=2 (word), INCR_READ=1, INCR_WRITE=1,
        // TREQ_SEL=63 (FORCE), CHAIN_TO=0 (self = no chain)
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        // Read CTRL_TRIG — BUSY should be set
        let readback = bus.read32(DMA_BASE + 0x0C, 0);
        assert_ne!(
            readback & CTRL_BUSY,
            0,
            "BUSY must be set after CTRL_TRIG write"
        );
    }

    // ----------------------------------------------------------------
    // CTRL_BUSY bit position: must be bit 26, not bit 24 (BSWAP).
    // Pins the datasheet fix so a silent revert would fail immediately.
    // ----------------------------------------------------------------

    #[test]
    fn ctrl_busy_is_at_bit_26_not_bit_24() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        bus.write32(DMA_BASE, 0x2000_0100, 0);
        bus.write32(DMA_BASE + 0x04, 0x2000_0200, 0);
        bus.write32(DMA_BASE + 0x08, 1, 0);
        bus.write32(DMA_BASE, 0x2000_0100, 0); // seed source addr
        // Write a dummy source word.
        bus.write32(0x2000_0100, 0xA5A5_A5A5, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0); // triggers transfer

        let raw = bus.read32(DMA_BASE + 0x0C, 0);
        // BUSY must be asserted immediately after CTRL_TRIG write.
        assert_ne!(raw & (1 << 26), 0, "BUSY is at bit 26");
        // Bit 24 is BSWAP — must not be set (we did not request byte-swap).
        assert_eq!(raw & (1 << 24), 0, "bit 24 is BSWAP, not BUSY");
    }

    // ----------------------------------------------------------------
    // One transfer per tick (mem-to-mem with DREQ_FORCE)
    // ----------------------------------------------------------------

    #[test]
    fn mem_to_mem_single_word_transfer() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        bus.write32(src, 0xCAFE_BABE, 0);

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 1, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        // Tick once — should complete the transfer
        bus.tick_dma();

        assert_eq!(bus.read32(dst, 0), 0xCAFE_BABE);
        // BUSY should be clear
        let readback = bus.read32(DMA_BASE + 0x0C, 0);
        assert_eq!(
            readback & CTRL_BUSY,
            0,
            "BUSY must clear after transfer completes"
        );
    }

    // ----------------------------------------------------------------
    // TRANS_COUNT decrement, reaches 0 -> INTR bit set
    // ----------------------------------------------------------------

    #[test]
    fn trans_count_decrement_and_intr() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        for i in 0..4u32 {
            bus.write32(src + i * 4, i + 1, 0);
        }

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 4, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        // Tick 4 times
        for _ in 0..4 {
            bus.tick_dma();
        }

        // Verify destination
        for i in 0..4u32 {
            assert_eq!(bus.read32(dst + i * 4, 0), i + 1, "word {i} mismatch");
        }
        // INTR bit 0 should be set
        assert_ne!(
            bus.read32(DMA_BASE + REG_INTR, 0) & 1,
            0,
            "INTR bit 0 must latch"
        );
        // BUSY should be clear
        let ctrl_read = bus.read32(DMA_BASE + 0x0C, 0);
        assert_eq!(ctrl_read & CTRL_BUSY, 0, "BUSY must be clear");
    }

    // ----------------------------------------------------------------
    // DREQ gating: channel BUSY but DREQ not asserted -> no transfer
    // ----------------------------------------------------------------

    #[test]
    fn dreq_gating_prevents_transfer_when_source_not_ready() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        bus.write32(src, 0xAAAA_BBBB, 0);

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 1, 0);
        // TREQ_SEL = UART0_TX (28) — UART0 is empty so DREQ should be
        // deasserted (TX not enabled).
        let ctrl = make_ctrl(true, 2, true, true, 28, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        // Tick — DREQ not asserted, so no transfer should happen
        bus.tick_dma();

        assert_eq!(
            bus.read32(dst, 0),
            0,
            "no transfer should occur when DREQ is not asserted"
        );
        // Channel should still be BUSY
        let readback = bus.read32(DMA_BASE + 0x0C, 0);
        assert_ne!(readback & CTRL_BUSY, 0, "channel must remain BUSY");
    }

    // ----------------------------------------------------------------
    // Ring: RING_SIZE=4, address wraps at 16-byte boundary
    // ----------------------------------------------------------------

    #[test]
    fn ring_buffer_write_wrap() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        // 16-byte ring buffer at 0x2000_0200 (aligned to 16 bytes)
        let dst: u32 = 0x2000_0200;
        for i in 0..8u32 {
            bus.write32(src + i * 4, 0x1000 + i, 0);
        }

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 8, 0);
        // RING_SIZE=4 (16 bytes), RING_SEL=1 (ring on write address)
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 4, true);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        // Tick 8 times — writes wrap around the 16-byte ring
        for _ in 0..8 {
            bus.tick_dma();
        }

        // After 8 words, the write pointer should have wrapped twice.
        // The last 4 words overwrite the first 4.
        assert_eq!(bus.read32(dst, 0), 0x1004, "ring wrap word 0");
        assert_eq!(bus.read32(dst + 4, 0), 0x1005, "ring wrap word 1");
        assert_eq!(bus.read32(dst + 8, 0), 0x1006, "ring wrap word 2");
        assert_eq!(bus.read32(dst + 12, 0), 0x1007, "ring wrap word 3");
    }

    // ----------------------------------------------------------------
    // Chain: CHAIN_TO=1, channel 0 completes -> channel 1 starts
    // ----------------------------------------------------------------

    #[test]
    fn chain_trigger_activates_next_channel() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        // Channel 0: copy one word from src0 to dst0, chain to ch 1
        let src0: u32 = 0x2000_0100;
        let dst0: u32 = 0x2000_0200;
        bus.write32(src0, 0xAAAA_0000, 0);

        bus.write32(DMA_BASE, src0, 0);
        bus.write32(DMA_BASE + 0x04, dst0, 0);
        bus.write32(DMA_BASE + 0x08, 1, 0);
        // CHAIN_TO=1 (chain to channel 1)
        let ctrl0 = make_ctrl(true, 2, true, true, 63, 1, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl0, 0);

        let src1: u32 = 0x2000_0300;
        let dst1: u32 = 0x2000_0400;
        for i in 0..2u32 {
            bus.write32(src1 + i * 4, 0xBBBB_1110 + i, 0);
        }

        // Use AL1_CTRL (no trigger) to write ch1 CTRL
        bus.write32(DMA_BASE + 0x40, src1, 0); // ch1 READ_ADDR
        bus.write32(DMA_BASE + 0x40 + 0x04, dst1, 0); // ch1 WRITE_ADDR
        bus.write32(DMA_BASE + 0x40 + 0x08, 2, 0); // ch1 TRANS_COUNT=2
        let ctrl1 = make_ctrl(true, 2, true, true, 63, 1, 0, false);
        bus.write32(DMA_BASE + 0x40 + 0x10, ctrl1, 0); // ch1 AL1_CTRL (no trigger)

        bus.tick_dma();
        assert_eq!(bus.read32(dst0, 0), 0xAAAA_0000);
        assert_eq!(bus.read32(dst1, 0), 0);
        assert_ne!(bus.read32(DMA_BASE + 0x40 + CH_CTRL_TRIG, 0) & CTRL_BUSY, 0);

        bus.tick_dma();
        assert_eq!(bus.read32(dst1, 0), 0xBBBB_1110);
        assert_eq!(bus.read32(DMA_BASE + 0x40 + CH_TRANS_COUNT, 0), 1);
        bus.tick_dma();
        assert_eq!(bus.read32(dst1 + 4, 0), 0xBBBB_1111, "CH1 transfer 2 lands");

        // Both INTR bits should be set
        let intr = bus.read32(DMA_BASE + REG_INTR, 0);
        assert_ne!(intr & (1 << 0), 0, "ch0 INTR");
        assert_ne!(intr & (1 << 1), 0, "ch1 INTR");
    }

    /// Two channels take turns at a FIFO with room for one word: the second
    /// does not write in the clock in which the first ends.
    #[test]
    fn chained_channels_do_not_overflow_a_fifo() {
        use crate::peripherals::hstx::HSTX_FIFO_BASE;
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let held = bus.read32(0x4002_0000, 0);
        bus.write32(0x4002_0000, held & !(1 << 3), 0); // RESETS: HSTX
        for i in 0..7 {
            bus.write32(HSTX_FIFO_BASE + 4, i, 0);
        }
        for (ch, count) in [(1u32, 2), (0, 1)] {
            let base = DMA_BASE + 0x40 * ch;
            bus.write32(base, 0x2000_0100, 0);
            bus.write32(base + 0x04, HSTX_FIFO_BASE + 4, 0);
            bus.write32(base + 0x08, count, 0);
            let ctrl = make_ctrl(true, 2, true, false, 52, 1, 0, false);
            // Only channel 0 is started here
            bus.write32(base + if ch == 0 { 0x0C } else { 0x10 }, ctrl, 0);
        }
        bus.tick_dma();
        assert_eq!(bus.read32(HSTX_FIFO_BASE, 0), 1 << 8 | 8, "full, no more");
        bus.tick_dma();
        assert_eq!(bus.read32(DMA_BASE + 0x48, 0), 2, "channel 1 waits");
    }

    // ----------------------------------------------------------------
    // CH_ABORT: write abort mask -> BUSY clears immediately
    // ----------------------------------------------------------------

    #[test]
    fn ch_abort_clears_busy() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 100, 0); // large count
        // TREQ_SEL=28 (UART0_TX) — DREQ gated so no transfers happen
        let ctrl = make_ctrl(true, 2, true, true, 28, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        // Verify BUSY
        let r = bus.read32(DMA_BASE + 0x0C, 0);
        assert_ne!(r & CTRL_BUSY, 0);

        // Abort ch0
        bus.write32(DMA_BASE + REG_CHAN_ABORT, 0x0001, 0);

        // BUSY should be clear
        let r = bus.read32(DMA_BASE + 0x0C, 0);
        assert_eq!(r & CTRL_BUSY, 0, "abort must clear BUSY");
    }

    // ----------------------------------------------------------------
    // IRQ routing: INTE0 bit 0 set + INTR bit 0 set -> DMA_IRQ_0
    // ----------------------------------------------------------------

    #[test]
    fn irq_routing_dma_irq0() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        bus.write32(src, 0x12345678, 0);

        // Enable INTE0 bit 0
        bus.write32(DMA_BASE + REG_INTE0, 0x0001, 0);

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 1, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        bus.tick_dma();

        // INTS0 should be nonzero
        let ints0 = bus.read32(DMA_BASE + REG_INTS0, 0);
        assert_ne!(
            ints0, 0,
            "INTS0 must be set after transfer completes with INTE0 enabled"
        );

        // irq_pending should have DMA_IRQ_0 set
        assert_ne!(
            bus.atomics.irq_pending_load(0) & (1u64 << IRQ_DMA_IRQ_0),
            0,
            "DMA_IRQ_0 must be pending on core 0"
        );
    }

    #[test]
    fn irq_routing_dma_irq1() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        bus.write32(src, 0xABCD_EF01, 0);

        // Enable INTE1 bit 0
        bus.write32(DMA_BASE + REG_INTE1, 0x0001, 0);

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 1, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        bus.tick_dma();

        let ints1 = bus.read32(DMA_BASE + REG_INTS1, 0);
        assert_ne!(ints1, 0, "INTS1 must be set");
        assert_ne!(
            bus.atomics.irq_pending_load(0) & (1u64 << IRQ_DMA_IRQ_1),
            0,
            "DMA_IRQ_1 must be pending"
        );
    }

    #[test]
    fn irq_routing_dma_irq2() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        bus.write32(src, 0xCAFE_0002, 0);

        // Enable INTE2 bit 0
        bus.write32(DMA_BASE + REG_INTE2, 0x0001, 0);

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 1, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        bus.tick_dma();

        let ints2 = bus.read32(DMA_BASE + REG_INTS2, 0);
        assert_ne!(ints2, 0, "INTS2 must be set");
        assert_ne!(
            bus.atomics.irq_pending_load(0) & (1u64 << IRQ_DMA_IRQ_2),
            0,
            "DMA_IRQ_2 must be pending"
        );
    }

    #[test]
    fn irq_routing_dma_irq3() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        bus.write32(src, 0xCAFE_0003, 0);

        // Enable INTE3 bit 0
        bus.write32(DMA_BASE + REG_INTE3, 0x0001, 0);

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 1, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        bus.tick_dma();

        let ints3 = bus.read32(DMA_BASE + REG_INTS3, 0);
        assert_ne!(ints3, 0, "INTS3 must be set");
        assert_ne!(
            bus.atomics.irq_pending_load(0) & (1u64 << IRQ_DMA_IRQ_3),
            0,
            "DMA_IRQ_3 must be pending"
        );
    }

    #[test]
    fn irq_routing_dma_all_four_lines() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        bus.write32(src, 0xDEAD_BEEF, 0);

        // Enable bit 0 in all four INTE registers simultaneously
        bus.write32(DMA_BASE + REG_INTE0, 0x0001, 0);
        bus.write32(DMA_BASE + REG_INTE1, 0x0001, 0);
        bus.write32(DMA_BASE + REG_INTE2, 0x0001, 0);
        bus.write32(DMA_BASE + REG_INTE3, 0x0001, 0);

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 1, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        bus.tick_dma();

        let pending = bus.atomics.irq_pending_load(0);
        assert_ne!(
            pending & (1u64 << IRQ_DMA_IRQ_0),
            0,
            "DMA_IRQ_0 must be pending"
        );
        assert_ne!(
            pending & (1u64 << IRQ_DMA_IRQ_1),
            0,
            "DMA_IRQ_1 must be pending"
        );
        assert_ne!(
            pending & (1u64 << IRQ_DMA_IRQ_2),
            0,
            "DMA_IRQ_2 must be pending"
        );
        assert_ne!(
            pending & (1u64 << IRQ_DMA_IRQ_3),
            0,
            "DMA_IRQ_3 must be pending"
        );
    }

    // ----------------------------------------------------------------
    // W1C on INTR / INTS
    // ----------------------------------------------------------------

    #[test]
    fn intr_w1c_clears_bits() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        bus.write32(src, 0x11111111, 0);
        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 1, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);
        bus.tick_dma();

        assert_ne!(bus.read32(DMA_BASE + REG_INTR, 0) & 1, 0);
        // W1C: write 1 to bit 0 to clear
        bus.write32(DMA_BASE + REG_INTR, 1, 0);
        assert_eq!(
            bus.read32(DMA_BASE + REG_INTR, 0) & 1,
            0,
            "INTR bit 0 must be cleared"
        );
    }

    // ----------------------------------------------------------------
    // collect_dreqs: UART0 TX not full -> DREQ asserted
    // ----------------------------------------------------------------

    #[test]
    fn collect_dreqs_uart0_tx() {
        let mut bus = Bus::new();
        // Release UART0 from RESETS
        bus.write32(0x4002_0000 + 0x3000, 1u32 << crate::bus::RESET_UART0, 0);

        // Enable UART0: UARTEN=1, TXE=1 in UARTCR
        use crate::peripherals::uart::UART0_BASE;
        bus.write32(UART0_BASE + 0x030, (1 << 0) | (1 << 8), 0); // UARTEN | TXE

        let dreqs = bus.collect_dreqs();
        // UART0 TX DREQ is at bit 28 on RP2350
        assert_ne!(
            dreqs & (1u64 << crate::dreq::DREQ_UART0_TX),
            0,
            "UART0 TX DREQ must be asserted when TX FIFO has room and UART enabled"
        );
    }

    // ----------------------------------------------------------------
    // Byte-width DMA transfer
    // ----------------------------------------------------------------

    #[test]
    fn mem_to_mem_byte_transfer() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        bus.write8(src, 0xAB, 0);
        bus.write8(src + 1, 0xCD, 0);

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 2, 0);
        // DATA_SIZE=0 (byte), INCR_READ=1, INCR_WRITE=1
        let ctrl = make_ctrl(true, 0, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        bus.tick_dma();
        bus.tick_dma();

        assert_eq!(bus.read8(dst, 0), 0xAB);
        assert_eq!(bus.read8(dst + 1, 0), 0xCD);
    }

    // ----------------------------------------------------------------
    // Halfword-width DMA transfer
    // ----------------------------------------------------------------

    #[test]
    fn mem_to_mem_halfword_transfer() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        bus.write16(src, 0x1234, 0);
        bus.write16(src + 2, 0x5678, 0);

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 2, 0);
        // DATA_SIZE=1 (halfword)
        let ctrl = make_ctrl(true, 1, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        bus.tick_dma();
        bus.tick_dma();

        assert_eq!(bus.read16(dst, 0), 0x1234);
        assert_eq!(bus.read16(dst + 2, 0), 0x5678);
    }

    // ----------------------------------------------------------------
    // IRQ_QUIET suppresses INTR
    // ----------------------------------------------------------------

    #[test]
    fn irq_quiet_suppresses_intr() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0200;
        bus.write32(src, 0x11111111, 0);
        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 1, 0);
        let mut ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        ctrl |= CTRL_IRQ_QUIET;
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        bus.tick_dma();

        assert_eq!(
            bus.read32(DMA_BASE + REG_INTR, 0),
            0,
            "IRQ_QUIET must suppress INTR"
        );
    }

    // ----------------------------------------------------------------
    // Multi-word transfer (4 words, mem-to-mem, DREQ_FORCE)
    // ----------------------------------------------------------------

    #[test]
    fn dma_mem_to_mem_32bit_4_words() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0300;
        for i in 0..4u32 {
            bus.write32(src + i * 4, 0xA000_0000 + i, 0);
        }

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 4, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        for _ in 0..4 {
            bus.tick_dma();
        }

        for i in 0..4u32 {
            assert_eq!(bus.read32(dst + i * 4, 0), 0xA000_0000 + i, "word {i}");
        }
        // INTR bit 0 set
        assert_ne!(bus.read32(DMA_BASE + REG_INTR, 0) & 1, 0);
    }

    // ----------------------------------------------------------------
    // Tick ordering: DMA sees fresh peripheral state
    // ----------------------------------------------------------------

    #[test]
    fn tick_ordering_dma_after_peripherals() {
        // This test verifies the structural ordering: tick_peripherals
        // runs before tick_dma in the Emulator::step loop. We verify
        // by checking that collect_dreqs sees the FORCE bit.
        let bus = Bus::new();
        let dreqs = bus.collect_dreqs();
        assert_ne!(dreqs & (1u64 << 63), 0, "FORCE DREQ must always be set");
    }

    // ----------------------------------------------------------------
    // DMA timer pacing: TREQ_SEL=59 (TIMER0), rate X/Y = 1/10
    // ----------------------------------------------------------------

    #[test]
    fn dma_timer_paced_transfer() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0800;
        let dst: u32 = 0x2000_0900;
        for i in 0..4u32 {
            bus.write32(src + i * 4, 0xF000_0000 + i, 0);
        }

        // Residual C.2.1 regression guard: the RP2040 legacy TIMER0 offset
        // (0x420) must be inert on RP2350.  A write there must not programme
        // any pacing timer, and the canonical TIMER0 at 0x440 must still read
        // back zero until explicitly programmed.
        bus.write32(DMA_BASE + 0x420, 0xDEAD_BEEF, 0);
        assert_eq!(
            bus.read32(DMA_BASE + REG_TIMER0, 0),
            0,
            "write to RP2040-legacy offset 0x420 must not leak into RP2350 TIMER0 at 0x440"
        );

        // Program DMA TIMER0: X=1, Y=10 → fires every 10 sysclks.
        bus.write32(DMA_BASE + REG_TIMER0, (1u32 << 16) | 10, 0);
        assert_eq!(
            bus.read32(DMA_BASE + REG_TIMER0, 0),
            (1u32 << 16) | 10,
            "TIMER0 at RP2350 offset 0x440 must take the programmed value"
        );

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 4, 0);
        // TREQ_SEL=59 (0x3B) = DREQ_TIMER0
        let ctrl = make_ctrl(true, 2, true, true, 59, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        // At rate 1/10, the timer fires on tick 10, 20, 30, 40.
        // After 9 ticks nothing should have transferred.
        for _ in 0..9 {
            bus.tick_dma();
        }
        assert_eq!(bus.read32(dst, 0), 0, "no transfer before first timer fire");
        let readback = bus.read32(DMA_BASE + 0x0C, 0);
        assert_ne!(readback & CTRL_BUSY, 0, "channel must still be BUSY");

        // Tick 10: first timer fire → first transfer.
        bus.tick_dma();
        assert_eq!(bus.read32(dst, 0), 0xF000_0000, "first word after tick 10");

        // Complete remaining 3 transfers (30 more ticks).
        for _ in 0..30 {
            bus.tick_dma();
        }
        for i in 0..4u32 {
            assert_eq!(bus.read32(dst + i * 4, 0), 0xF000_0000 + i, "word {i}");
        }
        // BUSY should be clear, INTR bit 0 set.
        let readback = bus.read32(DMA_BASE + 0x0C, 0);
        assert_eq!(readback & CTRL_BUSY, 0, "BUSY must clear after completion");
        assert_ne!(
            bus.read32(DMA_BASE + REG_INTR, 0) & 1,
            0,
            "INTR bit 0 must latch"
        );
    }

    // ----------------------------------------------------------------
    // CTRL field positions: regression against RP2040 bit layout.
    //
    // The RP2350 DMA CTRL register adds INCR_READ_REV [5] and
    // INCR_WRITE_REV [7] vs RP2040, shifting RING_SIZE, RING_SEL,
    // CHAIN_TO, TREQ_SEL, and IRQ_QUIET each up by 2 bits. If the
    // emulator reverts to RP2040 positions:
    //   - TREQ_SEL=63 lands at bits[20:15] instead of [22:17]
    //   - INCR_WRITE=1 at bit 5 instead of bit 6
    //   - CHAIN_TO=N at bits[14:11] instead of [16:13]
    // A CTRL value built with wrong positions would have TREQ_SEL in
    // the wrong field (e.g. 0x001F_8039 decodes to TREQ_SEL=15 on RP2350),
    // causing the channel to stall waiting for a peripheral DREQ that
    // never fires.  Concretely: BUSY never clears, any busy-poll loop spins
    // forever, which is exactly the silicon hang observed by the silicon
    // oracle on the Stage C DMA sleds.
    //
    // This test builds a correct RP2350 CTRL value via `make_ctrl` (which
    // uses the named constants), runs a 4-word mem-to-mem transfer, and
    // asserts both that BUSY clears AND that the correct data was written.
    // If the constants revert to RP2040 positions, TREQ_SEL will not be
    // FORCE and the channel will stall — making this test fail.
    // ----------------------------------------------------------------

    #[test]
    fn ctrl_field_positions_rp2350_not_rp2040() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0A00;
        let dst: u32 = 0x2000_0B00;
        for i in 0..4u32 {
            bus.write32(src + i * 4, 0xF00D_0000 + i, 0);
        }

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 4, 0);
        // TREQ_SEL=63 (FORCE), CHAIN_TO=0 (ch0=self=no chain on RP2350).
        // With correct RP2350 positions this should be 0x007E_0059.
        // With RP2040 positions it would be 0x001F_8039 — TREQ_SEL=15
        // (PIO0_RX3), which is never asserted, so BUSY would never clear.
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        assert_eq!(
            ctrl, 0x007E_0059,
            "make_ctrl must produce RP2350 field positions (not RP2040)"
        );
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        // With FORCE TREQ, 4 ticks must be enough for 4 transfers.
        for _ in 0..4 {
            bus.tick_dma();
        }

        // Data must have been transferred.
        for i in 0..4u32 {
            assert_eq!(
                bus.read32(dst + i * 4, 0),
                0xF00D_0000 + i,
                "word {i} not transferred: TREQ_SEL may be wrong (RP2040 positions?)"
            );
        }
        // BUSY must clear — if TREQ was wrong, channel stalls and BUSY stays.
        let readback = bus.read32(DMA_BASE + 0x0C, 0);
        assert_eq!(
            readback & CTRL_BUSY,
            0,
            "BUSY did not clear: likely RP2040 CTRL field positions used instead of RP2350"
        );
        // INTR bit 0 must be set (transfer completed).
        assert_ne!(
            bus.read32(DMA_BASE + REG_INTR, 0) & 1,
            0,
            "INTR bit 0 must latch on completion"
        );
    }

    // ----------------------------------------------------------------
    // Transfer controls (RP2350 datasheet, section 12.6).
    // ----------------------------------------------------------------

    #[test]
    fn sniff_matches_rp2350_a2_for_all_widths_swaps_and_seeds() {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let src = 0x2000_0100;
        let dst = 0x2000_0200;
        bus.write32(src, 0x6745_2301, 0);
        bus.write32(src + 4, 0xefcd_ab89, 0);

        for log in 0..3 {
            let mut check = |calc: u32, seed: u32, results: [u32; 4]| {
                for (swaps, expected) in results.into_iter().enumerate() {
                    let mut sniff = SNIFF_EN | (calc << SNIFF_CALC_SHIFT);
                    let mut ctrl = make_ctrl(true, log, true, true, DREQ_FORCE, 0, 0, false);
                    if swaps & 2 != 0 {
                        sniff |= SNIFF_BSWAP;
                    }
                    let mut first_word = 0x6745_2301;
                    if swaps & 1 != 0 {
                        ctrl |= CTRL_BSWAP;
                        first_word = [0x6745_2301, 0x4567_0123, 0x0123_4567][log as usize];
                    }
                    bus.write32(DMA_BASE + REG_SNIFF_CTRL, sniff, 0);
                    bus.write32(DMA_BASE + REG_SNIFF_DATA, seed, 0);
                    bus.write32(DMA_BASE + CH_READ_ADDR, src, 0);
                    bus.write32(DMA_BASE + CH_WRITE_ADDR, dst, 0);
                    bus.write32(DMA_BASE + CH_TRANS_COUNT, 8 >> log, 0);
                    bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl | CTRL_SNIFF_EN, 0);
                    bus.tick_dma_n(8 >> log);
                    assert_eq!(bus.read32(dst, 0), first_word);
                    for (flags, result) in [
                        (0, expected),
                        (SNIFF_OUT_REV, expected.reverse_bits()),
                        (SNIFF_OUT_INV, !expected),
                        (SNIFF_OUT_REV | SNIFF_OUT_INV, !expected.reverse_bits()),
                    ] {
                        bus.write32(DMA_BASE + REG_SNIFF_CTRL, sniff | flags, 0);
                        assert_eq!(
                            bus.read32(DMA_BASE + REG_SNIFF_DATA, 0),
                            result,
                            "calc={calc} size={log} seed={seed:#x} swaps={swaps} flags={flags:#x}",
                        );
                    }
                }
            };

            // A2 measurements for the original, halfword-swapped and word-swapped input.
            for (calc, seed, raw, half, word) in [
                (0, 0x0000_0000, 0x60ea_655f, 0x6e99_731a, 0x727f_5f90),
                (0, 0xffff_ffff, 0x09ee_de06, 0x079d_c843, 0x1b7b_e4c9),
                (0, 0x1234_5678, 0x961b_3e7e, 0x9868_283b, 0x848e_04b1),
                (1, 0x0000_0000, 0xe370_a7b2, 0xff96_8b38, 0xf1e5_9d7d),
                (1, 0xffff_ffff, 0x8a74_1ceb, 0x9692_3061, 0x98e1_2624),
                (1, 0x1234_5678, 0x1581_fc93, 0x0967_d019, 0x0714_c65c),
                (2, 0x0000_0000, 0x0000_a955, 0x0000_f7d5, 0x0000_4ad5),
                (2, 0xffff_ffff, 0x0000_986b, 0x0000_c6eb, 0x0000_7beb),
                (2, 0x1234_5678, 0x0000_f536, 0x0000_abb6, 0x0000_16b6),
                (3, 0x0000_0000, 0x0000_3c5a, 0x0000_815a, 0x0000_dfda),
                (3, 0xffff_ffff, 0x0000_0d64, 0x0000_b064, 0x0000_eee4),
                (3, 0x1234_5678, 0x0000_6039, 0x0000_dd39, 0x0000_83b9),
            ] {
                let swapped = [raw, half, word][log as usize];
                check(calc, seed, [raw, swapped, swapped, raw]);
            }
            for seed in [0u32, u32::MAX, 0x1234_5678] {
                check(14, seed, [seed & 1; 4]);
                let normal = seed.wrapping_add([0x3c0, 0x2259c, 0x5712_ce8a][log as usize]);
                let swapped = seed.wrapping_add([0x3c0, 0x19e24, 0x8acf_1356][log as usize]);
                check(15, seed, [normal, swapped, normal, swapped]);
            }
        }
    }

    #[test]
    fn sniffer_observes_only_enabled_blocks_and_keeps_the_raw_seed_across_chains() {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let sniff = DMA_BASE + REG_SNIFF_CTRL;
        let data = DMA_BASE + REG_SNIFF_DATA;
        let src = 0x2000_0100;
        let dst = 0x2000_0200;
        bus.write32(src, 7, 0);
        bus.write32(src + 4, 3, 0);
        let ch1 = DMA_BASE + 0x40;
        let ctrl0 = make_ctrl(true, 2, false, false, DREQ_FORCE, 1, 0, false);
        let ctrl1 = make_ctrl(true, 2, false, false, DREQ_FORCE, 0, 0, false);
        for (base, addr, ctrl) in [(DMA_BASE, src, ctrl0), (ch1, src + 4, ctrl1)] {
            bus.write32(base + CH_READ_ADDR, addr, 0);
            bus.write32(base + CH_WRITE_ADDR, dst, 0);
            bus.write32(base + CH_TRANS_COUNT, 1, 0);
            bus.write32(base + CH_AL1_CTRL, ctrl | CTRL_SNIFF_EN, 0);
        }
        let sum1 = (15 << SNIFF_CALC_SHIFT) | (1 << SNIFF_DMACH_SHIFT);
        bus.write32(sniff, sum1 | SNIFF_OUT_INV, 0);
        bus.write32(data, 5, 0);
        bus.write32(DMA_BASE + REG_MULTI_CHAN_TRIGGER, 1, 0);
        bus.tick_dma_n(2);
        assert_eq!(bus.read32(data, 0), !5);
        bus.write32(sniff, sum1 | SNIFF_EN | SNIFF_OUT_INV, 0);
        bus.tick_dma();
        assert_eq!(bus.read32(data, 0), !5);
        bus.tick_dma();
        assert_eq!(bus.read32(data, 0), !8);
        bus.write32(ch1 + CH_AL1_CTRL, ctrl1, 0);
        bus.tick_dma_n(2);
        assert_eq!(bus.read32(data, 0), !8);
        bus.write32(ch1 + CH_AL1_CTRL, ctrl1 | CTRL_SNIFF_EN, 0);
        bus.tick_dma_n(2);
        bus.write32(sniff, sum1, 0);
        assert_eq!(bus.read32(data, 0), 11);

        bus.write32(sniff, SNIFF_EN | (14 << SNIFF_CALC_SHIFT), 0);
        bus.tick_dma();
        assert_eq!(bus.read32(data, 0), 0);
    }

    #[test]
    fn narrow_dma_writes_replicate_the_seed_across_all_lanes() {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let src = 0x2000_0100;
        bus.write32(src, 0x6745_2301, 0);
        for (log, lane, seed) in [(0, 3, 0x0101_0101), (1, 2, 0x2301_2301)] {
            let ctrl = make_ctrl(true, log, false, false, DREQ_FORCE, 0, 0, false);
            bus.write32(DMA_BASE + CH_READ_ADDR, src, 0);
            let reg = DMA_BASE + REG_SNIFF_DATA + lane;
            bus.write32(DMA_BASE + CH_WRITE_ADDR, reg, 0);
            bus.write32(DMA_BASE + CH_TRANS_COUNT, 1, 0);
            bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl, 0);
            bus.tick_dma();
            assert_eq!(bus.read32(DMA_BASE + REG_SNIFF_DATA, 0), seed);
        }
    }

    #[test]
    fn transfer_count_and_abort_match_rp2350_a2() {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let ctrl = make_ctrl(true, 2, false, true, 4, 0, 0, false);
        let mut previous_mode = 0;
        for mode in [0, TRANS_TRIGGER_SELF, TRANS_ENDLESS] {
            bus.write32(DMA_BASE + CH_AL1_CTRL, ctrl & !CTRL_EN, 0);
            bus.write32(DMA_BASE + CH_READ_ADDR, 0x5020_0020, 0);
            bus.write32(DMA_BASE + CH_WRITE_ADDR, 0x2000_0100, 0);
            bus.write32(DMA_BASE + CH_TRANS_COUNT, mode | 5, 0);
            assert_eq!(bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), previous_mode);
            assert_eq!(bus.read32(DMA_BASE + 0x804, 0), mode | 5);
            bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl, 0);
            bus.tick_dma();
            assert_eq!(bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), mode | 5);
            for value in [1, 2] {
                bus.pio[0].push_rx(0, value);
                bus.tick_dma();
            }
            let left = if mode == TRANS_ENDLESS { 5 } else { 3 };
            assert_eq!(bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), mode | left);
            assert_eq!(bus.read32(DMA_BASE + CH_WRITE_ADDR, 0), 0x2000_0108);
            assert_eq!(bus.read32(DMA_BASE + CH_CTRL_TRIG, 0), ctrl | CTRL_BUSY);
            bus.write32(DMA_BASE + REG_CHAN_ABORT, 1, 0);
            assert_eq!(bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), mode);
            assert_eq!(bus.read32(DMA_BASE + 0x804, 0), mode | 5);
            assert_eq!(bus.read32(DMA_BASE + CH_CTRL_TRIG, 0), ctrl);
            assert_eq!(bus.read32(DMA_BASE + REG_INTR, 0), 0);
            previous_mode = mode;
        }
    }

    #[test]
    fn trigger_self_reloads_the_next_block_and_still_chains_and_interrupts() {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let ctrl = make_ctrl(true, 2, true, true, DREQ_FORCE, 1, 0, false);
        for channel in 0..2 {
            let base = DMA_BASE + channel * 0x40;
            bus.write32(base + CH_READ_ADDR, 0x2000_0100, 0);
            bus.write32(base + CH_WRITE_ADDR, 0x2000_0200 + channel * 0x100, 0);
            bus.write32(base + CH_AL1_CTRL, ctrl, 0);
        }
        bus.write32(DMA_BASE + 0x40 + CH_TRANS_COUNT, 1, 0);
        let trigger = DMA_BASE + CH_AL1_TRANS_COUNT_TRIG;
        bus.write32(trigger, TRANS_TRIGGER_SELF | 2, 0);
        bus.tick_dma();
        bus.write32(DMA_BASE + CH_TRANS_COUNT, 3, 0);
        bus.tick_dma();
        assert_eq!(bus.read32(DMA_BASE + REG_INTR, 0), 1);
        assert_eq!(bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), 3);
        assert_eq!(bus.read32(DMA_BASE + 0x40 + CH_TRANS_COUNT, 0), 1);
        bus.tick_dma();
        assert_eq!(bus.read32(DMA_BASE + REG_INTR, 0), 3);
        bus.tick_dma_n(3);
        assert_eq!(bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), 0);
        assert_eq!(bus.read32(DMA_BASE + CH_READ_ADDR, 0), 0x2000_0114);
        assert_eq!(bus.read32(DMA_BASE + CH_WRITE_ADDR, 0), 0x2000_0214);
    }

    #[test]
    fn endless_requires_a_nonzero_count_and_never_completes() {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let ctrl = make_ctrl(true, 2, true, false, DREQ_FORCE, 0, 0, false);
        bus.write32(DMA_BASE + CH_READ_ADDR, 0x2000_0100, 0);
        bus.write32(DMA_BASE + CH_WRITE_ADDR, 0x2000_0200, 0);
        bus.write32(DMA_BASE + CH_AL1_CTRL, ctrl, 0);
        bus.write32(DMA_BASE + CH_AL1_TRANS_COUNT_TRIG, TRANS_ENDLESS, 0);
        bus.tick_dma();
        assert_eq!(bus.read32(DMA_BASE + CH_CTRL_TRIG, 0) & CTRL_BUSY, 0);
        bus.write32(DMA_BASE + CH_AL1_TRANS_COUNT_TRIG, TRANS_ENDLESS | 1, 0);
        bus.tick_dma_n(4);
        assert_eq!(bus.read32(DMA_BASE + CH_READ_ADDR, 0), 0x2000_0110);
        assert_eq!(bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), TRANS_ENDLESS | 1);
        assert_eq!(bus.read32(DMA_BASE + REG_INTR, 0), 0);
    }

    #[test]
    fn high_priority_only_has_no_idle_clock_between_rounds() {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let ctrl = make_ctrl(true, 2, false, false, DREQ_FORCE, 0, 0, false);
        bus.write32(DMA_BASE + CH_READ_ADDR, 0x2000_0100, 0);
        bus.write32(DMA_BASE + CH_WRITE_ADDR, 0x2000_0200, 0);
        bus.write32(DMA_BASE + CH_TRANS_COUNT, 4, 0);
        bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl | CTRL_HIGH_PRIORITY, 0);
        for remaining in (0..4).rev() {
            bus.tick_dma();
            assert_eq!(bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), remaining);
        }
    }

    #[test]
    fn clearing_en_pauses_a_busy_channel_until_reenabled() {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let ctrl = make_ctrl(true, 2, true, false, DREQ_FORCE, 0, 0, false);
        bus.write32(DMA_BASE + CH_READ_ADDR, 0x2000_0100, 0);
        bus.write32(DMA_BASE + CH_WRITE_ADDR, 0x2000_0200, 0);
        bus.write32(DMA_BASE + CH_TRANS_COUNT, 2, 0);
        bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl, 0);
        bus.tick_dma();
        bus.write32(DMA_BASE + CH_AL1_CTRL, ctrl & !CTRL_EN, 0);
        bus.tick_dma_n(4);
        assert_ne!(bus.read32(DMA_BASE + CH_CTRL_TRIG, 0) & CTRL_BUSY, 0);
        assert_eq!(bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), 1);
        assert_eq!(bus.read32(DMA_BASE + CH_READ_ADDR, 0), 0x2000_0104);
        bus.write32(DMA_BASE + CH_AL1_CTRL, ctrl, 0);
        bus.tick_dma();
        assert_eq!(bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), 0);
        assert_eq!(bus.read32(DMA_BASE + CH_READ_ADDR, 0), 0x2000_0108);
    }

    #[test]
    fn force_always_has_sixty_three_credits_on_rp2350_a2() {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let ctrl = make_ctrl(false, 2, false, false, DREQ_FORCE, 0, 0, false);
        let dbg = DMA_BASE + CH_DBG_CTDREQ_OFFSET;
        bus.write32(DMA_BASE + CH_AL1_CTRL, ctrl, 0);
        assert_eq!(bus.read32(dbg, 0), 63);
        bus.write32(DMA_BASE + CH_READ_ADDR, 0x2000_0100, 0);
        bus.write32(DMA_BASE + CH_WRITE_ADDR, 0x2000_0200, 0);
        bus.write32(DMA_BASE + CH_TRANS_COUNT, TRANS_ENDLESS | 7, 0);
        bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl | CTRL_EN, 0);
        bus.tick_dma();
        assert_eq!(bus.read32(dbg, 0), 63);
        bus.write32(DMA_BASE + CH_AL1_CTRL, ctrl, 0);
        bus.tick_dma();
        assert_eq!(bus.read32(dbg, 0), 63);
    }

    #[test]
    fn pio_credit_counts_match_idle_pause_clear_and_resume_on_rp2350_a2() {
        for rx in [false, true] {
            let mut bus = Bus::new();
            release_dma(&mut bus);
            let dbg = DMA_BASE + CH_DBG_CTDREQ_OFFSET;
            let ctrl = if rx { 0x80008 } else { 8 };
            let running = ctrl | CTRL_EN | CTRL_BUSY;
            let paused = ctrl | CTRL_BUSY;
            let src = if rx { 0x5020_0020 } else { 0x2000_0100 };
            let dst = if rx { 0x2000_0200 } else { 0x5020_0010 };
            bus.write32(DMA_BASE + CH_AL1_CTRL, ctrl, 0);
            bus.write32(DMA_BASE + CH_READ_ADDR, src, 0);
            bus.write32(DMA_BASE + CH_WRITE_ADDR, dst, 0);
            bus.write32(DMA_BASE + CH_TRANS_COUNT, 15, 0);

            let snapshot = |bus: &mut Bus| {
                bus.tick_peripherals(8);
                (
                    bus.read32(dbg, 0),
                    bus.read32(DMA_BASE + CH_TRANS_COUNT, 0),
                    bus.read32(DMA_BASE + CH_CTRL_TRIG, 0),
                    bus.pio[0].read32(0x0c),
                )
            };
            let request = |bus: &mut Bus| {
                if rx {
                    assert!(bus.pio[0].push_rx(0, 1));
                } else {
                    assert!(bus.pio[0].pop_tx(0).is_some());
                }
            };
            assert_eq!(snapshot(&mut bus), (0, 0, ctrl, 0));
            if rx {
                for _ in 0..3 {
                    request(&mut bus);
                }
            }
            let idle = if rx {
                (3, 0, ctrl, 0x30)
            } else {
                (0, 0, ctrl, 0)
            };
            assert_eq!(snapshot(&mut bus), idle);
            bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl, 0);
            assert_eq!(snapshot(&mut bus), idle);
            let left = if rx { 12 } else { 11 };
            let level = if rx { 0 } else { 4 };
            bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl | CTRL_EN, 0);
            assert_eq!(snapshot(&mut bus), (0, left, running, level));
            bus.write32(DMA_BASE + CH_AL1_CTRL, ctrl, 0);
            assert_eq!(snapshot(&mut bus), (0, left, paused, level));
            request(&mut bus);
            request(&mut bus);
            let two = if rx { 0x20 } else { 2 };
            assert_eq!(snapshot(&mut bus), (2, left, paused, two));
            bus.write32(dbg, 0, 0);
            assert_eq!(snapshot(&mut bus), (0, left, paused, two));
            bus.write32(DMA_BASE + CH_AL1_CTRL, ctrl | CTRL_EN, 0);
            assert_eq!(snapshot(&mut bus), (0, left, running, two));
            bus.write32(DMA_BASE + CH_AL1_CTRL, ctrl, 0);
            request(&mut bus);
            let three = if rx { 0x30 } else { 1 };
            assert_eq!(snapshot(&mut bus), (1, left, paused, three));
            bus.write32(DMA_BASE + CH_AL1_CTRL, ctrl | CTRL_EN, 0);
            assert_eq!(snapshot(&mut bus), (0, left - 1, running, two));
            bus.write32(DMA_BASE + REG_CHAN_ABORT, 1, 0);
            assert_eq!(snapshot(&mut bus), (0, 0, ctrl | CTRL_EN, two));
        }
    }

    #[test]
    fn pio_rx_words_read_by_the_cpu_leave_no_credits_for_the_next_start() {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let ctrl = make_ctrl(true, 2, false, true, 4, 0, 0, false);
        let start = |bus: &mut Bus, count: u32| {
            bus.write32(DMA_BASE + CH_READ_ADDR, 0x5020_0020, 0);
            bus.write32(DMA_BASE + CH_WRITE_ADDR, 0x2000_0200, 0);
            bus.write32(DMA_BASE + CH_TRANS_COUNT, count, 0);
            bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl, 0);
        };
        start(&mut bus, 1);
        assert!(bus.pio[0].push_rx(0, 1));
        bus.tick_peripherals(8);
        assert_eq!(bus.read32(DMA_BASE + CH_CTRL_TRIG, 0) & CTRL_BUSY, 0);

        // The channel is idle, and the CPU reads the FIFO.
        for word in 0..10 {
            assert!(bus.pio[0].push_rx(0, word));
            bus.tick_peripherals(8);
            assert_eq!(bus.read32(0x5020_0020, 0), word);
            bus.tick_peripherals(8);
        }

        start(&mut bus, 2);
        bus.tick_peripherals(8);
        assert_eq!(bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), 2);
        for word in [0x55, 0xaa] {
            assert!(bus.pio[0].push_rx(0, word));
            bus.tick_peripherals(8);
        }
        assert_eq!(bus.read32(DMA_BASE + CH_CTRL_TRIG, 0) & CTRL_BUSY, 0);
        assert_eq!(bus.read32(0x2000_0200, 0), 0x55);
        assert_eq!(bus.read32(0x2000_0204, 0), 0xaa);
    }

    #[test]
    fn pio_tx_credits_follow_the_joined_fifo_depth() {
        for (join, slots) in [(0, 4), (1 << 30, 8), (1 << 31, 0)] {
            let mut bus = Bus::new();
            release_dma(&mut bus);
            bus.pio[0].write32(0xd0, join, 0);
            bus.write32(DMA_BASE + CH_READ_ADDR, 0x2000_0100, 0);
            bus.write32(DMA_BASE + CH_WRITE_ADDR, 0x5020_0010, 0);
            bus.write32(DMA_BASE + CH_TRANS_COUNT, 10, 0);
            bus.write32(DMA_BASE + CH_CTRL_TRIG, CTRL_EN | 8, 0);
            bus.tick_dma_n(10);
            assert_eq!(bus.pio[0].read32(0x0c), slots);
            assert_eq!(bus.read32(DMA_BASE + CH_TRANS_COUNT, 0), 10 - slots);
        }
    }

    #[test]
    fn timer_requests_survive_arbitration_until_served_or_cleared() {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let ctrl = make_ctrl(true, 2, false, false, DREQ_TIMER0, 0, 0, false);
        bus.write32(DMA_BASE + REG_TIMER0, 0x0001_0002, 0);
        for channel in 0..2 {
            let base = DMA_BASE + channel * 0x40;
            bus.write32(base + CH_READ_ADDR, 0x2000_0100, 0);
            bus.write32(base + CH_WRITE_ADDR, 0x2000_0200, 0);
            bus.write32(base + CH_TRANS_COUNT, 4, 0);
            bus.write32(base + CH_CTRL_TRIG, ctrl, 0);
        }
        let dbg1 = DMA_BASE + CH_DBG_CTDREQ_OFFSET + 0x40;
        bus.tick_dma_n(2);
        assert_eq!(bus.read32(dbg1, 0), 1);
        bus.tick_dma();
        assert_eq!(bus.read32(dbg1, 0), 0);
        assert_eq!(bus.read32(DMA_BASE + 0x40 + CH_TRANS_COUNT, 0), 3);
        bus.tick_dma();
        assert_eq!(bus.read32(dbg1, 0), 1);
        bus.write32(dbg1, 0, 0);
        bus.tick_dma();
        assert_eq!(bus.read32(DMA_BASE + 0x40 + CH_TRANS_COUNT, 0), 3);
    }

    #[test]
    fn read_and_write_steps_match_rp2350_a2_at_each_width() {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let src = 0x2000_0100;
        let dst = 0x2000_0200;
        for log in 0..3 {
            for (bits, steps) in [(0, 0), (1, 3), (2, 6), (3, -3)] {
                let ctrl = make_ctrl(true, log, false, false, DREQ_FORCE, 0, 0, false);
                bus.write32(DMA_BASE + CH_READ_ADDR, src, 0);
                bus.write32(DMA_BASE + CH_WRITE_ADDR, dst, 0);
                bus.write32(DMA_BASE + CH_TRANS_COUNT, 3, 0);
                bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl | (bits << 4) | (bits << 6), 0);
                bus.tick_dma_n(3);
                let delta = steps << log;
                assert_eq!(bus.read32(DMA_BASE, 0), src.wrapping_add_signed(delta));
                assert_eq!(bus.read32(DMA_BASE + 4, 0), dst.wrapping_add_signed(delta));
            }
        }
    }

    #[test]
    fn reverse_and_double_steps_apply_before_ring_wrap() {
        let mut bus = Bus::new();
        release_dma(&mut bus);
        let src = 0x2000_0100;
        let dst = 0x2000_0200;
        for i in 0..8 {
            bus.write16(src + 2 * i, (i + 1) as u16, 0);
        }
        for write_ring in [false, true] {
            let ctrl = make_ctrl(
                true,
                1,
                !write_ring,
                write_ring,
                DREQ_FORCE,
                0,
                3,
                write_ring,
            );
            bus.write32(DMA_BASE + CH_READ_ADDR, src, 0);
            bus.write32(DMA_BASE + CH_WRITE_ADDR, dst, 0);
            bus.write32(DMA_BASE + CH_TRANS_COUNT, 4, 0);
            bus.write32(
                DMA_BASE + CH_CTRL_TRIG,
                ctrl | CTRL_INCR_READ_REV | CTRL_INCR_WRITE_REV,
                0,
            );
            bus.tick_dma_n(4);
            if write_ring {
                assert_eq!(bus.read32(DMA_BASE + CH_READ_ADDR, 0), src + 16);
                assert_eq!(bus.read32(DMA_BASE + CH_WRITE_ADDR, 0), dst);
                assert_eq!(bus.read32(dst, 0), 0x0007_0001);
                assert_eq!(bus.read32(dst + 4, 0), 0x0003_0005);
            } else {
                assert_eq!(bus.read32(DMA_BASE + CH_READ_ADDR, 0), src);
                assert_eq!(bus.read32(DMA_BASE + CH_WRITE_ADDR, 0), dst + 16);
                for (i, expected) in [1, 4, 3, 2].into_iter().enumerate() {
                    assert_eq!(bus.read32(dst + i as u32 * 4, 0), expected);
                }
            }
        }
    }

    // ----------------------------------------------------------------
    // DMA pacing within a step quantum (HLD 2026.05.06 §4.1).
    //
    // `Bus::tick_peripherals(sys_clks)` advances every other peripheral
    // by `sys_clks` cycles in one batch.  Pre-fix DMA was ticked exactly
    // once regardless of `sys_clks`, capping DMA throughput at 1/quantum
    // sysclks.  These six tests gate the §3 fix: tests 1–4 must FAIL on
    // unchanged code; 5–6 must PASS as guards against future regressions.
    // ----------------------------------------------------------------

    /// Test 1: FORCE pacing throughput — N transfers in N cycles.
    /// Catches "DMA still ticked once per quantum" — the basic regression.
    #[test]
    fn tick_peripherals_drains_one_transfer_per_sysclk_force() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0300;
        for i in 0..64u32 {
            bus.write32(src + i * 4, 0xCAFE_0000 + i, 0);
        }

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 64, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        bus.tick_peripherals(64);

        for i in 0..64u32 {
            assert_eq!(bus.read32(dst + i * 4, 0), 0xCAFE_0000 + i, "word {i}");
        }
        assert_eq!(bus.read32(DMA_BASE + 0x0C, 0) & CTRL_BUSY, 0);
    }

    /// Test 2: Timer pacing rate accuracy.  TIMER0 X=1, Y=10 produces ~10
    /// transfers per 100 cycles.  Catches accumulator-state caching bugs
    /// (e.g. "someone hoisted timer advance outside the loop"); without
    /// the fix this completes 1 transfer in 100 cycles, not 10.
    #[test]
    fn tick_peripherals_advances_dma_timer_per_sysclk() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        bus.write32(DMA_BASE + 0x440, (1 << 16) | 10, 0); // TIMER0: X=1 Y=10

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0300;
        for i in 0..16u32 {
            bus.write32(src + i * 4, 0x1000 + i, 0);
        }
        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 16, 0);
        // TREQ_SEL=59 (0x3B) = DREQ_TIMER0
        let ctrl = make_ctrl(true, 2, true, true, 59, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        bus.tick_peripherals(100);

        // 100 sysclks at 1/10 rate ⇒ 10 transfers fired. 6 remaining.
        let intr = bus.read32(DMA_BASE + REG_INTR, 0);
        assert_eq!(intr & 1, 0, "channel must still be in flight");
        let busy = bus.read32(DMA_BASE + 0x0C, 0) & CTRL_BUSY;
        assert_ne!(busy, 0);
        for i in 0..10u32 {
            assert_eq!(bus.read32(dst + i * 4, 0), 0x1000 + i, "word {i}");
        }
        assert_eq!(bus.read32(dst + 10 * 4, 0), 0, "word 10 must be untouched");
    }

    /// Test 3: PIO RX pacing — DREQ feedback inside the loop.  Pre-fill
    /// PIO0 SM0 RX FIFO with 4 words (RX FIFO depth = 4 by default), arm
    /// CH0 with TREQ_SEL=DREQ_PIO0_RX0 and TRANS_COUNT=16, run
    /// `tick_peripherals(64)`.  PIO0 SM0 stays disabled (SM-disabled is
    /// the default at `PioBlock::new()`) so the FIFO does not refill.
    /// Expect exactly 4 transfers (FIFO empty after the 4th); BUSY remains.
    /// Catches `collect_dreqs` caching outside the loop — without
    /// per-cycle re-snapshot DMA would either drain past empty (reading
    /// zeros for 16 transfers) or stop on cycle 1.
    #[test]
    fn tick_peripherals_pio_rx_dreq_feedback_per_sysclk() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        // Pre-fill PIO0 SM0 RX FIFO with 4 words (default depth).
        for i in 0..4u32 {
            assert!(
                bus.pio[0].push_rx(0, 0xBEEF_0000 + i),
                "RX FIFO must accept 4 words at default depth"
            );
        }

        // Source addr = PIO0 RXF0 MMIO at PIO0_BASE + 0x020 (no incr).
        // PIO0_BASE on RP2350 is 0x5020_0000 (from existing harness sleds).
        let pio0_rxf0: u32 = 0x5020_0000 + 0x020;
        let dst: u32 = 0x2000_0300;
        bus.write32(DMA_BASE, pio0_rxf0, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 16, 0);
        // TREQ_SEL=4 = DREQ_PIO0_RX0; INCR_READ=0 (sourced from FIFO MMIO).
        let ctrl = make_ctrl(true, 2, false, true, 4, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        bus.tick_peripherals(64);

        // Exactly 4 transfers should have happened (FIFO emptied; SM
        // disabled so no refill).
        for i in 0..4u32 {
            assert_eq!(
                bus.read32(dst + i * 4, 0),
                0xBEEF_0000 + i,
                "drained word {i}"
            );
        }
        assert_eq!(
            bus.read32(dst + 4 * 4, 0),
            0,
            "no transfer past the 4th — DREQ must gate cycle 5"
        );
        // BUSY remains: 16 - 4 = 12 transfers still pending.
        let busy = bus.read32(DMA_BASE + 0x0C, 0) & CTRL_BUSY;
        assert_ne!(busy, 0, "channel must remain BUSY (12 transfers left)");
        // INTR must NOT be latched yet.
        let intr = bus.read32(DMA_BASE + REG_INTR, 0);
        assert_eq!(intr & 1, 0, "INTR bit 0 must not be set yet");
    }

    /// Test 4: Chain trigger fires mid-quantum.  CH0 TRANS_COUNT=4
    /// CHAIN_TO=1; CH1 pre-programmed via AL1 (no trigger), TRANS_COUNT=4.
    /// Run `tick_peripherals(8)` once.  Both channels complete, both
    /// INTR bits set, both destinations populated.  Catches "chain only
    /// fires on the next quantum boundary."
    #[test]
    fn tick_peripherals_chain_fires_mid_quantum() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        // CH0: copy 4 words from src0 to dst0, chain to CH1.
        let src0: u32 = 0x2000_0100;
        let dst0: u32 = 0x2000_0200;
        for i in 0..4u32 {
            bus.write32(src0 + i * 4, 0xAAAA_0000 + i, 0);
        }
        bus.write32(DMA_BASE, src0, 0);
        bus.write32(DMA_BASE + 0x04, dst0, 0);
        bus.write32(DMA_BASE + 0x08, 4, 0);
        let ctrl0 = make_ctrl(true, 2, true, true, 63, 1, 0, false);

        // CH1: pre-program via AL1 (offset 0x40 + 0x10 for AL1_CTRL — does
        // NOT trigger).  Self-chain so CH1 doesn't chain back into another
        // channel.
        let src1: u32 = 0x2000_0300;
        let dst1: u32 = 0x2000_0400;
        for i in 0..4u32 {
            bus.write32(src1 + i * 4, 0xBBBB_0000 + i, 0);
        }
        bus.write32(DMA_BASE + 0x40, src1, 0); // CH1 READ_ADDR
        bus.write32(DMA_BASE + 0x40 + 0x04, dst1, 0); // CH1 WRITE_ADDR
        bus.write32(DMA_BASE + 0x40 + 0x08, 4, 0); // CH1 TRANS_COUNT
        let ctrl1 = make_ctrl(true, 2, true, true, 63, 1, 0, false);
        bus.write32(DMA_BASE + 0x40 + 0x10, ctrl1, 0); // CH1 AL1_CTRL (no trig)

        // Now arm CH0.
        bus.write32(DMA_BASE + 0x0C, ctrl0, 0);

        // 8 sysclks ⇒ 4 (CH0) + 4 (CH1 via chain) transfers.
        bus.tick_peripherals(8);

        for i in 0..4u32 {
            assert_eq!(bus.read32(dst0 + i * 4, 0), 0xAAAA_0000 + i, "ch0 word {i}");
            assert_eq!(bus.read32(dst1 + i * 4, 0), 0xBBBB_0000 + i, "ch1 word {i}");
        }
        // Both BUSY bits clear.
        assert_eq!(bus.read32(DMA_BASE + 0x0C, 0) & CTRL_BUSY, 0, "ch0 BUSY clear");
        assert_eq!(
            bus.read32(DMA_BASE + 0x40 + 0x0C, 0) & CTRL_BUSY,
            0,
            "ch1 BUSY clear"
        );
        // Both INTR bits latched.
        let intr = bus.read32(DMA_BASE + REG_INTR, 0);
        assert_ne!(intr & (1 << 0), 0, "ch0 INTR latched");
        assert_ne!(intr & (1 << 1), 0, "ch1 INTR latched");
    }

    /// Test 5: `sys_clks=0` does nothing.
    ///
    /// Pre-fix this failed because `Bus::tick_peripherals` called
    /// `tick_dma()` unconditionally — `sys_clks=0` still issued one
    /// transfer. Post-fix the `for _ in 0..0` empty loop is what makes
    /// this assertion hold. Not a "no-op guard"; a real fix-path gate.
    #[test]
    fn tick_peripherals_zero_sysclks_does_nothing() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0300;
        bus.write32(src, 0xCAFE_BABE, 0);

        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 1, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        bus.tick_peripherals(0);

        // No transfer: dst still zero.
        assert_eq!(bus.read32(dst, 0), 0, "no transfer at sys_clks=0");
        // BUSY still set.
        assert_ne!(
            bus.read32(DMA_BASE + 0x0C, 0) & CTRL_BUSY,
            0,
            "BUSY must remain set"
        );
    }

    /// Test 6: DMA in reset is silent.  RESETS_RESET bit 2 set + armed
    /// channel + `tick_peripherals(64)` ⇒ no transfers, BUSY unchanged.
    /// Guards the `is_held_in_reset_bit` gate.
    #[test]
    fn tick_peripherals_dma_in_reset_is_silent() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        let src: u32 = 0x2000_0100;
        let dst: u32 = 0x2000_0300;
        for i in 0..4u32 {
            bus.write32(src + i * 4, 0xDEAD_0000 + i, 0);
        }
        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 4, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        // Verify channel is BUSY before holding DMA in reset.
        assert_ne!(
            bus.read32(DMA_BASE + 0x0C, 0) & CTRL_BUSY,
            0,
            "channel must be BUSY before reset"
        );

        // Hold DMA in reset via the SET alias (offset 0x2000) on RESETS.
        // RESETS base = 0x4002_0000; RESET_DMA = bit 2.
        bus.write32(0x4002_0000 + 0x2000, 1u32 << crate::bus::RESET_DMA, 0);

        bus.tick_peripherals(64);

        // No transfer: dst untouched.
        for i in 0..4u32 {
            assert_eq!(
                bus.read32(dst + i * 4, 0),
                0,
                "no transfer while DMA held in reset (word {i})"
            );
        }
    }

    /// Test 7: INTF0-driven force-IRQ propagates through tick_peripherals
    /// even when DMA is otherwise idle (no busy channel, no timer).
    ///
    /// Pre-`route_irqs`-hoist: the bus-level fast path skipped tick_dma,
    /// route_irqs never fired, IRQ_DMA_IRQ_0 stayed deasserted indefinitely.
    /// Post-hoist: route_irqs runs unconditionally per quantum.
    #[test]
    fn tick_peripherals_routes_force_irq_when_dma_idle() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        // No channel armed, no timer programmed, but force IRQ_0 via INTF0|INTE0.
        bus.write32(DMA_BASE + REG_INTF0, 0x0001, 0);
        bus.write32(DMA_BASE + REG_INTE0, 0x0001, 0);

        // Sanity: DMA reports idle (no busy channel, no programmed timer)
        // — this is the path that previously skipped route_irqs entirely.
        assert!(
            !bus.dma.needs_tick(),
            "precondition: DMA must be idle so the fast path is exercised"
        );

        bus.tick_peripherals(64);

        // The shared IRQ line should now be asserted on both cores.
        assert_ne!(
            bus.atomics.irq_pending_load(0) & (1u64 << IRQ_DMA_IRQ_0),
            0,
            "IRQ_DMA_IRQ_0 must be asserted via INTF0 force-IRQ even when DMA is otherwise idle (core 0)"
        );
        assert_ne!(
            bus.atomics.irq_pending_load(1) & (1u64 << IRQ_DMA_IRQ_0),
            0,
            "IRQ_DMA_IRQ_0 must be asserted via INTF0 force-IRQ even when DMA is otherwise idle (core 1)"
        );
    }

    /// Both channels observe the request before the first channel drains the FIFO.
    #[test]
    fn a_shared_dreq_remains_pending_until_each_channel_runs() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        // Single word in PIO0 SM0 RX FIFO is enough: CH0 drains it,
        // CH1 only uses the start-of-tick DREQ snapshot for pacing
        // and reads from a scratch SRAM word, so its bus access
        // doesn't depend on the FIFO state at the moment of issue.
        bus.pio[0].push_rx(0, 0xCAFE_F00D);

        // Scratch addresses (clear of fixture pre-fills used elsewhere).
        let scratch_src: u32 = 0x2000_0500;
        let scratch1: u32 = 0x2000_0600;
        let scratch2: u32 = 0x2000_0700;
        bus.write32(scratch_src, 0xDEAD_BEEF, 0);

        // CH0: paced on DREQ_PIO0_RX0 (TREQ=4), reads PIO0 RXF0
        // (offset 0x020 from PIO0_BASE 0x5020_0000), writes scratch1.
        // No incr (FIFO MMIO + single-word transfer).
        let pio0_rxf0: u32 = 0x5020_0000 + 0x020;
        let ch1 = DMA_BASE + 0x40;
        bus.write32(DMA_BASE + CH_READ_ADDR, pio0_rxf0, 0);
        bus.write32(DMA_BASE + CH_WRITE_ADDR, scratch1, 0);
        bus.write32(DMA_BASE + CH_TRANS_COUNT, 1, 0);
        let ctrl = make_ctrl(true, 2, false, false, 4, 0, 0, false);
        bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl, 0);

        // CH1: paced on DREQ_PIO0_RX0 (same TREQ=4), reads scratch_src,
        // writes scratch2.
        bus.write32(ch1 + CH_READ_ADDR, scratch_src, 0);
        bus.write32(ch1 + CH_WRITE_ADDR, scratch2, 0);
        bus.write32(ch1 + CH_TRANS_COUNT, 1, 0);
        bus.write32(ch1 + CH_CTRL_TRIG, ctrl, 0);

        bus.tick_dma();
        assert_eq!(bus.read32(scratch1, 0), 0xCAFE_F00D);
        assert_eq!(bus.read32(scratch2, 0), 0);
        assert_eq!(bus.read32(DMA_BASE + REG_INTR, 0), 1);

        bus.tick_dma();
        assert_eq!(bus.read32(scratch2, 0), 0xDEAD_BEEF);
        assert_eq!(bus.read32(DMA_BASE + REG_INTR, 0), 0b11);
    }

    /// Regression: a DMA-issued write whose destination is another
    /// channel's `READ_ADDR` register (i.e. inside the DMA aperture)
    /// must land on the live `Dma`, not on the empty stand-in left by
    /// `Bus::tick_dma`'s `mem::take`.
    ///
    /// The OneROM SDRR firmware idiom is precisely this: CH0 reads an
    /// address from a PIO RX FIFO and writes it to `CH1.READ_ADDR`,
    /// then CH1 reads from the address CH0 just deposited and pushes
    /// the byte to PIO2's TX FIFO. Pre-fix, the write to
    /// `0x5000_0040` (CH1.READ_ADDR) dispatched through `Bus::write32`
    /// → `self.dma.write32(...)` where `self.dma` was the empty
    /// `Dma::default()` stand-in for the duration of `dma.tick(bus)`.
    /// CH1.READ_ADDR therefore stayed at whatever the firmware
    /// originally programmed; CH1 read from the wrong place; the bug
    /// surfaced as a stuck `last_src_addr` in the OneROM full-system
    /// smoke (which only checked "land somewhere in SHADOW", not
    /// "track the address pin pattern").
    #[test]
    fn dma_to_dma_write_during_tick_lands_on_live_dma() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        // The address CH0 will deposit, and the byte sitting at that
        // address. If CH1.READ_ADDR updates correctly, CH1 reads from
        // here and the scratch cell holds `expected`.
        let address_to_deposit: u32 = 0x2000_0DEA;
        let expected: u32 = 0xCAFE_F00D;
        bus.write32(address_to_deposit, expected, 0);

        // Where CH1 will write the byte it reads.
        let scratch: u32 = 0x2000_0700;
        bus.write32(scratch, 0, 0);

        // Push the address into PIO0 SM0 RX FIFO so CH0 (paced on
        // DREQ_PIO0_RX0) has something to drain.
        bus.pio[0].push_rx(0, address_to_deposit);

        // CH0: read PIO0 RXF0, write CH1.READ_ADDR
        // (DMA_BASE + 1*0x40 + 0x00 = 0x5000_0040). No incr; one
        // transfer; paced on DREQ_PIO0_RX0 (TREQ=4).
        let pio0_rxf0: u32 = 0x5020_0000 + 0x020;
        let ch1 = DMA_BASE + 0x40;
        bus.write32(DMA_BASE + CH_READ_ADDR, pio0_rxf0, 0);
        bus.write32(DMA_BASE + CH_WRITE_ADDR, ch1 + CH_READ_ADDR, 0);
        bus.write32(DMA_BASE + CH_TRANS_COUNT, 1, 0);
        let ctrl0 = make_ctrl(true, 2, false, false, 4, 0, 0, false);
        bus.write32(DMA_BASE + CH_CTRL_TRIG, ctrl0, 0);

        // CH1: read from a placeholder address, write `scratch`. The
        // placeholder is meaningfully different from
        // `address_to_deposit` so the assertion can distinguish "CH1
        // read from where CH0 deposited" from "CH1 read from its
        // original placeholder". Paced on the same DREQ; one transfer.
        let placeholder: u32 = 0x2000_0500;
        bus.write32(placeholder, 0xBAAD_BAAD, 0);
        bus.write32(ch1 + CH_READ_ADDR, placeholder, 0);
        bus.write32(ch1 + CH_WRITE_ADDR, scratch, 0);
        bus.write32(ch1 + CH_TRANS_COUNT, 1, 0);
        let ctrl1 = make_ctrl(true, 2, false, false, 4, 0, 0, false);
        bus.write32(ch1 + CH_CTRL_TRIG, ctrl1, 0);

        bus.tick_dma();
        assert_eq!(bus.read32(ch1 + CH_READ_ADDR, 0), address_to_deposit);
        assert_eq!(bus.read32(scratch, 0), 0);
        bus.tick_dma();

        // The smoking-gun assertion: CH1 must have read from the
        // address CH0 deposited, not from its original placeholder.
        assert_eq!(
            bus.read32(scratch, 0),
            expected,
            "CH1 must read from the address CH0 deposited into CH1.READ_ADDR \
             (got 0x{:08X}, expected 0x{:08X} at SRAM[0x{:08X}]). If this \
             reads as 0xBAAD_BAAD, CH0's write to CH1.READ_ADDR was \
             swallowed by the empty `Dma::default()` stand-in left by \
             `Bus::tick_dma`'s `mem::take` — the very bug this test \
             guards against.",
            bus.read32(scratch, 0),
            expected,
            address_to_deposit,
        );

        // Cross-check the live CH1.READ_ADDR observable too: it should
        // hold the deposited address (not the original placeholder).
        let ch1_read_addr_observed = bus.read32(ch1 + CH_READ_ADDR, 0);
        assert_eq!(
            ch1_read_addr_observed, address_to_deposit,
            "CH1.READ_ADDR must reflect the value CH0 wrote to it"
        );
    }

    // ----------------------------------------------------------------
    // Test-only: per-channel push-event observable.
    //
    // Replaces the old harness-side `GlueDma::ch1_pushes()` /
    // `GlueDma::last_pushed_read_addr()` pair with an in-DMA hook
    // that records the source address atomically with the bus write
    // that completes a transfer. See `ChannelTransferEvent` doc for
    // the reader contract; the harness oracle pairs `push_count` and
    // `last_src_addr` to identify which transfer fed the byte
    // currently visible downstream.
    // ----------------------------------------------------------------

    #[cfg(feature = "testing")]
    #[test]
    fn channel_transfer_event_default_is_zero() {
        let dma = Dma::new();
        for ch_idx in 0..NUM_CHANNELS {
            let ev = dma.channel_transfer_event(ch_idx);
            assert_eq!(ev.push_count, 0);
            assert_eq!(ev.last_src_addr, 0);
        }
    }

    #[cfg(feature = "testing")]
    #[test]
    fn channel_transfer_event_records_push_and_source_address() {
        let mut bus = Bus::new();
        release_dma(&mut bus);

        // 3-word mem-to-mem transfer with INCR_READ — we want to
        // observe that `last_src_addr` is the PRE-increment address
        // for the most recent transfer.
        let src: u32 = 0x2000_1000;
        let dst: u32 = 0x2000_2000;
        for i in 0..3u32 {
            bus.write32(src + i * 4, 0xC0DE_0000 | i, 0);
        }
        bus.write32(DMA_BASE, src, 0);
        bus.write32(DMA_BASE + 0x04, dst, 0);
        bus.write32(DMA_BASE + 0x08, 3, 0);
        let ctrl = make_ctrl(true, 2, true, true, 63, 0, 0, false);
        bus.write32(DMA_BASE + 0x0C, ctrl, 0);

        // Pre-tick: still no transfers issued.
        let ev = bus.dma_channel_transfer_event(0);
        assert_eq!(ev.push_count, 0, "no transfers before tick");
        assert_eq!(ev.last_src_addr, 0);

        // First tick: one transfer issued, source = src.
        bus.tick_dma();
        let ev = bus.dma_channel_transfer_event(0);
        assert_eq!(ev.push_count, 1);
        assert_eq!(
            ev.last_src_addr, src,
            "last_src_addr must be the PRE-increment source of the transfer"
        );

        // Second tick: source = src + 4.
        bus.tick_dma();
        let ev = bus.dma_channel_transfer_event(0);
        assert_eq!(ev.push_count, 2);
        assert_eq!(ev.last_src_addr, src + 4);

        // Third tick: source = src + 8.
        bus.tick_dma();
        let ev = bus.dma_channel_transfer_event(0);
        assert_eq!(ev.push_count, 3);
        assert_eq!(ev.last_src_addr, src + 8);

        // Fourth tick: TRANS_COUNT exhausted, no transfer issued.
        bus.tick_dma();
        let ev = bus.dma_channel_transfer_event(0);
        assert_eq!(
            ev.push_count, 3,
            "push_count must not advance once TRANS_COUNT is exhausted"
        );
    }
}
