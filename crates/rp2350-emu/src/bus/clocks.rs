//! Chip-side clock-tree re-exports.
//!
//! The pure-math primitives (`ClockTree`, `pll_output_hz`, `ROSC_FREQ_HZ`,
//! `XOSC_FREQ_HZ`) live in [`picoem_common::clocks`]. This module
//! re-exports them so the `Bus` register-write path and any tests that
//! reference the old `crate::bus::clocks::*` paths keep compiling.
//!
//! The chip-specific register-storage and `recompute_clock_tree` logic
//! stays on [`crate::bus::Bus`].

pub use picoem_common::clocks::{ClockTree, ROSC_FREQ_HZ, XOSC_FREQ_HZ, pll_output_hz};

/// `CLK_PERI`, `CLK_HSTX`, `CLK_USB`, `CLK_ADC`: `CTRL` and `DIV`, in the
/// order of their registers, 0x048 and on.
pub(crate) struct AuxClocks([[u32; 2]; 4]);

pub(crate) const CLK_PERI: usize = 0;
pub(crate) const CLK_HSTX: usize = 1;
pub(crate) const CLK_USB: usize = 2;
pub(crate) const CLK_ADC: usize = 3;
const AUX_FIRST: u32 = 0x048;
const AUX_STRIDE: u32 = 0x00C;
const ENABLE: u32 = 1 << 11;

impl Default for AuxClocks {
    fn default() -> Self {
        Self([[0, 1 << 16]; 4])
    }
}

/// What an `AUXSRC` field picks.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Source {
    ClkSys,
    PllSys,
    PllUsb,
    Rosc,
    Xosc,
    None,
}

impl AuxClocks {
    /// `CTRL` or `DIV` at `offset` of the CLOCKS block, if it is one.
    pub fn register(&mut self, offset: u32) -> Option<&mut u32> {
        let at = offset.checked_sub(AUX_FIRST)?;
        let (clock, register) = ((at / AUX_STRIDE) as usize, (at % AUX_STRIDE / 4) as usize);
        self.0.get_mut(clock)?.get_mut(register)
    }

    /// Where the clock comes from and its divider; `None`: it is stopped.
    pub fn source(&self, clock: usize) -> Option<(Source, u32)> {
        use Source::*;
        let [ctrl, div] = self.0[clock];
        if ctrl & ENABLE == 0 {
            return Option::None;
        }
        let sources = match clock {
            CLK_PERI => [ClkSys, PllSys, PllUsb, Rosc, Xosc],
            CLK_HSTX => [ClkSys, PllSys, PllUsb, None, None],
            _ => [PllUsb, PllSys, Rosc, Xosc, None],
        };
        let source = sources
            .get((ctrl >> 5 & 7) as usize)
            .copied()
            .unwrap_or(None);
        let int = if matches!(clock, CLK_PERI | CLK_HSTX) {
            div >> 16 & 3
        } else {
            div >> 16 & 15
        };
        // 0 is the largest divider and one more
        let largest = if matches!(clock, CLK_PERI | CLK_HSTX) {
            4
        } else {
            16
        };
        Some((source, if int == 0 { largest } else { int }))
    }
}
