//! An NES pad: a shift register that LATCH loads with the buttons and CLK
//! moves on.

/// The buttons in the order they come in; bit `n` of [`NesPad::set`].
pub const BUTTONS: [&str; 8] = ["A", "B", "Select", "Start", "Up", "Down", "Left", "Right"];

#[derive(Debug, Default)]
pub struct NesPad {
    held: u8,
    /// What is still to come, the next bit the lowest; 1: pressed.
    shift: u8,
    clk: bool,
}

impl NesPad {
    pub fn new() -> Self {
        Self::default()
    }

    /// The buttons that are down from now on.
    pub fn set(&mut self, held: u8) {
        self.held = held;
    }

    /// The levels of the pad's inputs now; the level of its output, low for a
    /// pressed button. After the eight it is high.
    pub fn tick(&mut self, latch: bool, clk: bool) -> bool {
        if latch {
            self.shift = self.held;
        } else if clk && !self.clk {
            self.shift >>= 1;
        }
        self.clk = clk;
        self.shift & 1 == 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sixteen_clocks() {
        let mut pad = NesPad::new();
        for held in [0, 0b1000_0001, 0b0101_1010] {
            pad.set(held);
            let mut level = pad.tick(true, false);
            let mut read = 0u16;
            for i in 0..16 {
                read |= u16::from(!level) << i;
                pad.tick(false, true);
                level = pad.tick(false, false);
            }
            assert_eq!(read, held.into());
        }
    }
}
