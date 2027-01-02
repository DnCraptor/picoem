//! What a monitor's input sees of a picture that a PIO block sends: eight
//! GPIOs in ten parts of each pixel.

const PARTS: u32 = 10;

pub(crate) struct PioScreen {
    pub(crate) first: u8,
    /// The pin whose rising edge begins a pixel.
    start: u8,
    dot_hz: u32,
    /// Clocks of `clk_sys` in a pixel.
    clocks: u32,
    at: u32,
    last: u8,
    parts: u32,
    dot: [u8; PARTS as usize],
    pub(crate) sent: Vec<[u8; PARTS as usize]>,
}

impl PioScreen {
    pub(crate) fn new(first: u8, start: u8, dot_hz: u32) -> Self {
        Self {
            first,
            start: 1 << start,
            dot_hz,
            clocks: PARTS,
            at: 0,
            last: 0,
            parts: 0,
            dot: [0; PARTS as usize],
            sent: Vec::new(),
        }
    }

    /// `clk_sys` from now on.
    pub(crate) fn at_clock(&mut self, hz: u32) {
        self.clocks = ((hz + self.dot_hz / 2) / self.dot_hz).max(PARTS);
    }

    /// The pins in the next clock.
    #[inline]
    pub(crate) fn see(&mut self, pins: u8) {
        if pins & !self.last & self.start != 0 || self.at >= self.clocks {
            self.at = 0;
            self.parts = 0;
        }
        self.last = pins;
        // In the middle of each part
        if self.at == (2 * self.parts + 1) * self.clocks / (2 * PARTS) && self.parts < PARTS {
            self.dot[self.parts as usize] = pins;
            self.parts += 1;
            if self.parts == PARTS {
                self.sent.push(self.dot);
            }
        }
        self.at += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ten_parts_from_the_edge_on() {
        for clocks in [10, 15, 20] {
            let mut screen = PioScreen::new(12, 1, 1_000_000);
            screen.at_clock(clocks * 1_000_000);
            let pins = |part: u32| (part as u8) << 2 | u8::from(part < 5) << 1;
            // A piece of a pixel, and two whole ones
            for part in [7, 8] {
                screen.see(pins(part));
            }
            for clock in 0..2 * clocks {
                screen.see(pins(clock % clocks * 10 / clocks));
            }
            let whole: [u8; 10] = std::array::from_fn(|i| pins(i as u32));
            assert_eq!(screen.sent, [whole, whole], "{clocks} clocks");
        }
    }
}
