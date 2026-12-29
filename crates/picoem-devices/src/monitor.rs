//! A monitor: the picture that a DVI, HDMI or VGA signal on eight GPIOs
//! makes.
//!
//! [`Link::dot`] reads what the eight pins do during one pixel, and
//! [`Monitor`] puts those dots together to pictures, finding the syncs by
//! itself. The pins are wired as on the Murmulator 2.0, from GPIO 12 on:
//!
//! | Pins | DVI, HDMI                      | VGA           |
//! |------|--------------------------------|---------------|
//! | 0, 1 | clock, the negative wire first | blue, 2 bits  |
//! | 2, 3 | channel 0 (blue, the syncs)    | green, 2 bits |
//! | 4, 5 | channel 1 (green)              | red, 2 bits   |
//! | 6, 7 | channel 2 (red)                | HSYNC, VSYNC  |

/// The cable to the monitor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Link {
    /// Also HDMI, whose data islands (sound) are passed over.
    Dvi,
    /// Through a resistor ladder of two bits per colour. A pixel's levels
    /// are averaged, as the monitor's input does it.
    Vga,
}

/// One pixel's time on the cable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dot {
    /// Nothing that a monitor understands.
    Noise,
    /// VGA: colour (red first) and syncs are there all the time.
    Analog { rgb: [u8; 3], hs: bool, vs: bool },
    /// DVI outside the picture: VSYNC, and `CTL0` to `CTL3`.
    Control { vs: bool, ctl: u8 },
    /// DVI: a pixel, or part of a data island or of a guard band.
    Data([u8; 3]),
}

/// The control symbols of DVI 1.0, §3.2.2: C0 is HSYNC on channel 0.
const CONTROL: [u16; 4] = [0x354, 0x0AB, 0x154, 0x2AB];

/// A TMDS symbol of ten bits; `Err`: a control symbol's two bits.
fn symbol(q: u16) -> Result<u8, u8> {
    if let Some(c) = CONTROL.iter().position(|&s| s == q) {
        return Err(c as u8);
    }
    let q8 = if q & 0x200 != 0 { !q } else { q } as u8;
    let flip = if q & 0x100 != 0 { 0 } else { 0xFE };
    Ok(q8 ^ q8 << 1 ^ flip)
}

impl Link {
    /// What `pins` are during one pixel: for DVI the ten bits, for VGA any
    /// number of equal parts.
    pub fn dot(self, pins: impl IntoIterator<Item = u8>) -> Dot {
        match self {
            Link::Dvi => dvi(pins),
            Link::Vga => vga(pins),
        }
    }
}

fn dvi(pins: impl IntoIterator<Item = u8>) -> Dot {
    // The clock and the three channels, each ten bits, the first the lowest
    let mut bits = [0u16; 4];
    let mut n = 0;
    for p in pins {
        // Each pair of wires has a level and its opposite
        if n == 10 || (p ^ p >> 1) & 0x55 != 0x55 {
            return Dot::Noise;
        }
        for (pair, bits) in bits.iter_mut().enumerate() {
            *bits |= u16::from(p >> (2 * pair + 1) & 1) << n;
        }
        n += 1;
    }
    // The clock is up for one half of the pixel
    let [clock, channels @ ..] = bits;
    let edges = (clock ^ clock.rotate_left(1) ^ clock >> 9 & 1 ^ clock >> 15) & 0x3FF;
    if n != 10 || clock.count_ones() != 5 || edges.count_ones() != 2 {
        return Dot::Noise;
    }
    match channels.map(symbol) {
        [Err(syncs), Err(ctl01), Err(ctl23)] => Dot::Control {
            vs: syncs & 2 != 0,
            ctl: ctl01 | ctl23 << 2,
        },
        [Ok(b), Ok(g), Ok(r)] => Dot::Data([r, g, b]),
        _ => Dot::Noise,
    }
}

fn vga(pins: impl IntoIterator<Item = u8>) -> Dot {
    let mut sums = [0u32; 3];
    let mut n = 0;
    let mut last = 0;
    for p in pins {
        for (sum, shift) in sums.iter_mut().zip([4, 2, 0]) {
            *sum += u32::from(p >> shift & 3);
        }
        n += 1;
        last = p;
    }
    if n == 0 {
        return Dot::Noise;
    }
    Dot::Analog {
        rgb: sums.map(|sum| ((sum * 255 + 3 * n / 2) / (3 * n)) as u8),
        hs: last & 0x40 != 0,
        vs: last & 0x80 != 0,
    }
}

/// What the monitor shows, three bytes a pixel, red first.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Picture {
    pub width: usize,
    pub height: usize,
    pub rgb: Vec<u8>,
}

/// Which of the two levels of a sync is the pulse: the shorter one.
#[derive(Debug, Default)]
struct Sync {
    level: bool,
    length: u32,
    /// How long it was low and high the last time.
    lengths: [u32; 2],
}

impl Sync {
    /// The level now; whether a pulse begins with it.
    fn begins(&mut self, level: bool) -> bool {
        if level == self.level {
            self.length += 1;
            return false;
        }
        self.lengths[usize::from(self.level)] = self.length;
        self.level = level;
        self.length = 1;
        let next = self.lengths[usize::from(level)];
        next != 0 && next < self.lengths[usize::from(!level)]
    }
}

/// A VGA mode as the monitor knows it by its lines: where the picture is.
struct Mode {
    lines: usize,
    /// The first line after the beginning of the vertical pulse, and how
    /// many there are.
    top: usize,
    height: usize,
    /// The same for the dots of a line, in a line of so many.
    left: usize,
    width: usize,
    dots: usize,
}

const MODES: [Mode; 3] = [
    Mode {
        lines: 525,
        top: 35,
        height: 480,
        left: 144,
        width: 640,
        dots: 800,
    },
    Mode {
        lines: 449,
        top: 37,
        height: 400,
        left: 144,
        width: 640,
        dots: 800,
    },
    Mode {
        lines: 628,
        top: 27,
        height: 600,
        left: 216,
        width: 800,
        dots: 1056,
    },
];

/// Where a DVI signal is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Period {
    Control(u8),
    /// So many dots of a guard band are still to come.
    Video(u8),
    Island,
}

/// Dots to pictures.
#[derive(Debug)]
pub struct Monitor {
    hs: Sync,
    vs: Sync,
    period: Period,
    dvi_vs: bool,
    /// The line and the frame that are coming in. VGA: the whole frame, each
    /// line from the pulse on.
    line: Vec<[u8; 3]>,
    frame: Vec<Vec<[u8; 3]>>,
    picture: Picture,
    pictures: u64,
}

impl Default for Monitor {
    fn default() -> Self {
        Self::new()
    }
}

/// More lines than this without a vertical sync are no picture.
const MOST_LINES: usize = 2048;

impl Monitor {
    pub fn new() -> Self {
        Self {
            hs: Sync::default(),
            vs: Sync::default(),
            period: Period::Control(0),
            dvi_vs: false,
            line: Vec::new(),
            frame: Vec::new(),
            picture: Picture::default(),
            pictures: 0,
        }
    }

    /// The last whole picture; empty before the first.
    pub fn picture(&self) -> &Picture {
        &self.picture
    }

    /// How many pictures there have been.
    pub fn pictures(&self) -> u64 {
        self.pictures
    }

    /// The next dot.
    pub fn push(&mut self, dot: Dot) {
        match dot {
            Dot::Analog { rgb, hs, vs } => {
                if self.hs.begins(hs) {
                    let line = std::mem::take(&mut self.line);
                    self.end_line(line);
                    if self.vs.begins(vs) {
                        self.end_vga_frame();
                    }
                }
                if self.line.len() < 1 << 14 {
                    self.line.push(rgb);
                }
            }
            Dot::Control { vs, ctl } => {
                if matches!(self.period, Period::Video(_)) && !self.line.is_empty() {
                    let line = std::mem::take(&mut self.line);
                    self.end_line(line);
                }
                self.period = Period::Control(ctl);
                // Whichever way VSYNC goes, it does after the picture
                if vs != self.dvi_vs {
                    self.dvi_vs = vs;
                    let frame = std::mem::take(&mut self.frame);
                    let width = frame.first().map_or(0, Vec::len);
                    self.show(&frame, 0, width);
                }
            }
            Dot::Data(rgb) => {
                // What comes after a control period, HDMI says in its last
                // dots, the preamble (HDMI 1.3a §5.2.1.1). DVI says nothing.
                if let Period::Control(ctl) = self.period {
                    self.period = match ctl {
                        0b0101 => Period::Island,
                        0b0001 => Period::Video(2),
                        _ => Period::Video(0),
                    };
                }
                match self.period {
                    Period::Video(0) => self.line.push(rgb),
                    Period::Video(guard) => self.period = Period::Video(guard - 1),
                    _ => {}
                }
            }
            Dot::Noise => {
                self.line.clear();
                self.frame.clear();
                self.period = Period::Island;
            }
        }
    }

    fn end_line(&mut self, line: Vec<[u8; 3]>) {
        if self.frame.len() < MOST_LINES {
            self.frame.push(line);
        }
    }

    fn end_vga_frame(&mut self) {
        let frame = std::mem::take(&mut self.frame);
        // The first is from the middle of nowhere
        let dots = frame.last().map_or(0, Vec::len);
        match MODES.iter().find(|m| m.lines == frame.len()) {
            Some(m) => self.show(
                &frame[m.top..m.top + m.height],
                dots * m.left / m.dots,
                dots * m.width / m.dots,
            ),
            None => self.show(&frame, 0, dots),
        }
    }

    /// A picture of `width` dots from `left` on of each of `lines`.
    fn show(&mut self, lines: &[Vec<[u8; 3]>], left: usize, width: usize) {
        if lines.is_empty() || width == 0 {
            return;
        }
        self.picture.width = width;
        self.picture.height = lines.len();
        self.picture.rgb.clear();
        for line in lines {
            let dots = (left..left + width).map(|x| line.get(x).copied().unwrap_or_default());
            self.picture.rgb.extend(dots.flatten());
        }
        self.pictures += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The ten bits of a pixel, each channel's symbol given.
    fn wires(channels: [u16; 3]) -> Vec<u8> {
        (0..10)
            .map(|i| {
                let levels = [0x3E0, channels[0], channels[1], channels[2]];
                levels.iter().enumerate().fold(0, |p, (pair, bits)| {
                    let level = (bits >> i & 1) as u8;
                    p | (level << 1 | level ^ 1) << (2 * pair)
                })
            })
            .collect()
    }

    /// Without the choice for balance: that is the sender's.
    fn encode(data: u8) -> u16 {
        let ones = data.count_ones();
        let xnor = u16::from(ones > 4 || ones == 4 && data & 1 == 0);
        let mut q = u16::from(data & 1);
        for i in 1..8 {
            q |= (q >> (i - 1) ^ u16::from(data) >> i ^ xnor) << i & 1 << i;
        }
        q | (xnor ^ 1) << 8
    }

    #[test]
    fn dvi_symbols() {
        for i in 0..=255u8 {
            let q = encode(i);
            assert_eq!(symbol(q), Ok(i));
            assert_eq!(symbol(q ^ 0x2FF), Ok(i));
        }
        let pixel = wires([encode(3), encode(2), encode(1)]);
        assert_eq!(Link::Dvi.dot(pixel.clone()), Dot::Data([1, 2, 3]));
        let blank = wires([CONTROL[2], CONTROL[1], CONTROL[0]]);
        assert_eq!(
            Link::Dvi.dot(blank),
            Dot::Control {
                vs: true,
                ctl: 0b0001
            }
        );
        // The wires of a pair swapped or the same, or no clock
        assert_eq!(
            Link::Dvi.dot(pixel.iter().map(|p| p ^ 0x08)),
            Dot::Noise,
            "a pair with one level"
        );
        assert_eq!(
            Link::Dvi.dot(pixel.iter().map(|p| p & !3 | 2)),
            Dot::Noise,
            "no clock"
        );
        assert_eq!(Link::Dvi.dot(pixel[..9].iter().copied()), Dot::Noise);
    }

    #[test]
    fn vga_levels() {
        assert_eq!(
            Link::Vga.dot([0x40 | 0x30 | 0x08 | 0x01]),
            Dot::Analog {
                rgb: [255, 170, 85],
                hs: true,
                vs: false
            }
        );
        // Half of the time 1, half 2
        let Dot::Analog { rgb, .. } = Link::Vga.dot([0x15, 0x2A, 0x15, 0x2A]) else {
            panic!();
        };
        assert_eq!(rgb, [128; 3]);
    }

    /// The colour says where a dot is.
    fn colour(x: usize, y: usize) -> [u8; 3] {
        [x as u8, y as u8, (x >> 8 | y >> 8 << 4) as u8]
    }

    fn check(m: &Monitor, width: usize, height: usize) {
        let p = m.picture();
        assert_eq!((p.width, p.height), (width, height));
        for (i, dot) in p.rgb.chunks(3).enumerate() {
            assert_eq!(dot, colour(i % width, i / width));
        }
    }

    #[test]
    fn vga_picture_with_either_polarity() {
        for idle in [false, true] {
            let mut m = Monitor::new();
            for i in 0..800 * 525 * 3 {
                let (x, y) = (i % 800, i / 800 % 525);
                let rgb = if x >= 144 && x < 784 && y >= 35 && y < 515 {
                    colour(x - 144, y - 35)
                } else {
                    [0; 3]
                };
                m.push(Dot::Analog {
                    rgb,
                    hs: (x < 96) != idle,
                    vs: (y < 2) != idle,
                });
            }
            assert!(m.pictures() >= 1);
            check(&m, 640, 480);
        }
    }

    /// 40 by 10; `hdmi` has preambles, guard bands and data islands.
    fn digital(m: &mut Monitor, hdmi: bool) {
        for y in 0..14 {
            let vs = (1..3).contains(&y);
            let blank = |m: &mut Monitor, n, ctl| {
                (0..n).for_each(|_| m.push(Dot::Control { vs, ctl }));
            };
            blank(m, 8, 0);
            if hdmi {
                blank(m, 8, 0b0101);
                (0..36).for_each(|_| m.push(Dot::Data([1, 2, 3])));
                blank(m, 8, 0);
            }
            if y >= 4 {
                if hdmi {
                    blank(m, 8, 0b0001);
                    (0..2).for_each(|_| m.push(Dot::Data([9; 3])));
                }
                (0..40).for_each(|x| m.push(Dot::Data(colour(x, y - 4))));
            }
        }
    }

    #[test]
    fn dvi_and_hdmi_pictures() {
        for hdmi in [false, true] {
            let mut m = Monitor::new();
            (0..3).for_each(|_| digital(&mut m, hdmi));
            assert_eq!(m.pictures(), 2);
            check(&m, 40, 10);
        }
    }

    #[test]
    fn no_picture_out_of_noise() {
        let mut m = Monitor::new();
        digital(&mut m, false);
        m.push(Dot::Noise);
        m.push(Dot::Control { vs: true, ctl: 0 });
        assert_eq!(m.pictures(), 0);
    }
}
