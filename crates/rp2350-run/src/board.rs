//! Which GPIO is wired to what, on the boards that the key `BOARD` knows.

use rp2350_emu::SdPins;

use crate::keys::PadPins;

/// The eight GPIOs of the video socket.
#[derive(Debug, PartialEq, Eq)]
pub struct Video {
    /// VGA: blue, green, red (two each), HSYNC, VSYNC.
    pub first: u8,
    /// HDMI: which of them are CK-, CK+, D0-, D0+, D1-, D1+, D2-, D2+.
    pub hdmi: [u8; 8],
    /// There is a VGA adapter for it.
    pub vga: bool,
    /// HSTX reaches it; else a PIO block sends the picture.
    pub hstx: bool,
}

#[derive(Debug, PartialEq, Eq)]
pub struct Board {
    pub name: &'static str,
    pub video: Video,
    pub sd_spi: usize,
    pub sd: SdPins,
    /// PS/2: CLK; DATA is the next one.
    pub keyboard: Option<u32>,
    pub mouse: Option<u32>,
    pub pad: Option<PadPins>,
    /// Data, BCLK, LRCK
    pub i2s: Option<[u8; 3]>,
    /// The DAC is to be set up by I2C: at which one, and its address.
    pub codec: Option<(usize, u8)>,
    /// The right channel and the left.
    pub pwm: Option<[u8; 2]>,
    /// All pins with the PWM's low-pass filters, which are stronger than a
    /// pad's pull-up.
    pub filters: u64,
}

const fn sd([sck, mosi, miso, cs]: [u8; 4]) -> SdPins {
    SdPins {
        sck,
        mosi,
        miso,
        cs,
    }
}

const fn pad([clock, latch, data]: [u32; 3]) -> Option<PadPins> {
    Some(PadPins { clock, latch, data })
}

const IN_ORDER: [u8; 8] = [0, 1, 2, 3, 4, 5, 6, 7];
const ON_HSTX: Video = Video {
    first: 12,
    hdmi: IN_ORDER,
    vga: true,
    hstx: true,
};

/// The first one is taken without the key.
pub static BOARDS: [Board; 6] = [
    // Murmulator 2.0
    Board {
        name: "M2",
        video: ON_HSTX,
        sd_spi: 0,
        sd: sd([6, 7, 4, 5]),
        keyboard: Some(2),
        mouse: Some(0),
        pad: pad([20, 21, 26]),
        i2s: Some([9, 10, 11]),
        codec: None,
        pwm: Some([10, 11]),
        filters: 7 << 9,
    },
    // Murmulator 1.x
    Board {
        name: "M1",
        video: Video {
            first: 6,
            hstx: false,
            ..ON_HSTX
        },
        sd_spi: 0,
        sd: sd([2, 3, 4, 5]),
        keyboard: Some(0),
        mouse: Some(14),
        pad: pad([14, 15, 16]),
        i2s: Some([26, 27, 28]),
        codec: None,
        pwm: Some([26, 27]),
        filters: 7 << 26,
    },
    // Olimex RP2040-PICO-PC
    Board {
        name: "PC",
        video: Video {
            hdmi: [0, 1, 2, 3, 6, 7, 4, 5],
            ..ON_HSTX
        },
        sd_spi: 0,
        sd: sd([6, 7, 4, 22]),
        keyboard: Some(0),
        mouse: Some(2),
        pad: pad([5, 9, 20]),
        i2s: None,
        codec: None,
        pwm: Some([27, 28]),
        filters: 3 << 27,
    },
    // Olimex RP2350pc
    Board {
        name: "RP2350PC",
        video: Video {
            hdmi: [3, 2, 1, 0, 7, 6, 5, 4],
            vga: false,
            ..ON_HSTX
        },
        sd_spi: 1,
        sd: sd([10, 11, 24, 9]),
        keyboard: None,
        mouse: None,
        pad: None,
        i2s: Some([31, 30, 29]),
        codec: Some((0, 0x18)), // an ES8311
        pwm: None,
        filters: 0,
    },
    // Waveshare RP2350-PiZero
    Board {
        name: "PIZERO",
        video: Video {
            first: 32,
            hdmi: [7, 6, 5, 4, 3, 2, 1, 0],
            vga: true,
            hstx: false,
        },
        sd_spi: 1,
        sd: sd([30, 31, 40, 43]),
        keyboard: Some(2),
        mouse: Some(0),
        pad: pad([4, 5, 7]),
        i2s: Some([10, 11, 12]),
        codec: None,
        pwm: Some([10, 11]),
        filters: 7 << 10,
    },
    // FRANK Core 2
    Board {
        name: "CORE2",
        video: Video {
            vga: false,
            ..ON_HSTX
        },
        sd_spi: 0,
        sd: sd([6, 7, 4, 5]),
        keyboard: None,
        mouse: None,
        pad: None,
        i2s: Some([9, 10, 11]),
        codec: None,
        pwm: None,
        filters: 0,
    },
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_hdmi_wire_is_there_once() {
        for board in &BOARDS {
            let mut wires = board.video.hdmi;
            wires.sort_unstable();
            assert_eq!(wires, IN_ORDER, "{}", board.name);
        }
    }
}
