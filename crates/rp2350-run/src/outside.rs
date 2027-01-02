//! What the keys plug into the board beside the memories: a monitor, a
//! listener at the sound, a keyboard, a mouse, a pad, the USB port and a serial
//! line. The pins are those of the key `BOARD`.

use std::collections::VecDeque;
use std::path::Path;

use picoem_devices::i2s_capture::{I2sCapture, write_wav};
use picoem_devices::monitor::Dot;
use picoem_devices::ps2::Lines;
use picoem_devices::{Keyboard, Link, Monitor, Mouse, NesPad, Picture};
use rp2350_emu::{Emulator, HstxSent};

use crate::board::{Board, Video};
use crate::keys::{Keys, PadPins, Screen, Sound};
use crate::serial::Wire;
use crate::usb::Port;

/// The PWM slice of a GPIO (below 32), and which of its outputs it is.
fn pwm(gpio: u8) -> (usize, usize) {
    (usize::from(gpio >> 1 & 7), usize::from(gpio & 1))
}

/// 640x480 at 60 Hz, the one mode that is looked for at a PIO block's pins.
const DOT_HZ: u32 = 25_200_000;

/// The screen's last words, enough for two pictures of any mode.
const KEPT_WORDS: usize = 4_000_000;
/// The same of a PIO block's pixels, 800 by 525 a picture.
const KEPT_DOTS: usize = 1_500_000;

struct MonitorInput {
    link: Link,
    /// The levels of the socket's GPIOs, as [`Link`] wants them.
    wires: Box<[u8; 256]>,
    /// Else a PIO block sends the picture.
    hstx: bool,
    sent: VecDeque<HstxSent>,
    words: usize,
    dots: VecDeque<[u8; 10]>,
}

impl MonitorInput {
    fn new(screen: Screen, video: &Video, emu: &mut Emulator) -> Self {
        let (link, order, start) = match screen {
            Screen::Hdmi => (Link::Dvi, video.hdmi, video.hdmi[0].max(video.hdmi[1])),
            Screen::Vga => (Link::Vga, std::array::from_fn(|i| i as u8), 6),
        };
        if video.hstx {
            emu.hstx_listen();
        } else {
            emu.pio_screen_listen(video.first, start, DOT_HZ);
        }
        let wired = |levels: usize| {
            let wires = order.iter().enumerate();
            wires.fold(0, |pins, (i, &at)| pins | (levels as u8 >> at & 1) << i)
        };
        Self {
            link,
            wires: Box::new(std::array::from_fn(wired)),
            hstx: video.hstx,
            sent: VecDeque::new(),
            words: 0,
            dots: VecDeque::new(),
        }
    }

    fn collect(&mut self, emu: &mut Emulator) {
        if self.hstx {
            self.keep(emu.hstx_take_sent());
        } else {
            self.dots.extend(emu.pio_screen_take_sent());
            let old = self.dots.len().saturating_sub(KEPT_DOTS);
            self.dots.drain(..old);
        }
    }

    fn dot(&self, pins: impl IntoIterator<Item = u8>) -> Dot {
        let wired = |levels| self.wires[usize::from(levels)];
        self.link.dot(pins.into_iter().map(wired))
    }

    fn keep(&mut self, sent: Vec<HstxSent>) {
        self.words += sent.iter().map(|s| s.words.len()).sum::<usize>();
        self.sent.extend(sent);
        while let Some(first) = self.sent.front()
            && self.words - first.words.len() >= KEPT_WORDS
        {
            self.words -= first.words.len();
            self.sent.pop_front();
        }
    }

    /// The last whole picture; empty if there is none.
    fn picture(&self) -> Picture {
        let mut monitor = Monitor::new();
        for &parts in &self.dots {
            monitor.push(self.dot(parts));
        }
        // Most of a picture is the same few words again and again
        let mut known = vec![(0, Dot::Noise); 4096];
        let mut wiring = None;
        for part in &self.sent {
            if wiring != Some(part.wiring) {
                wiring = Some(part.wiring);
                known.fill((0, self.dot(part.wiring.pins(0))));
            }
            for &word in &part.words {
                let slot = &mut known[(word.wrapping_mul(0x9E37_79B1) >> 20) as usize];
                if slot.0 != word {
                    *slot = (word, self.dot(part.wiring.pins(word)));
                }
                monitor.push(slot.1);
            }
        }
        monitor.picture().clone()
    }
}

enum Listener {
    Pwm {
        /// The right channel's slice and output, and the left's.
        at: [(usize, usize); 2],
        /// What came from each and is not in a frame yet.
        heard: [VecDeque<i16>; 2],
        frames: Vec<(i16, i16)>,
        rate: f64,
    },
    I2s {
        capture: I2sCapture,
        /// When the last frame came, in ns.
        last: u64,
        /// The time between frames, and how often it was counted.
        time: u64,
        count: u64,
    },
}

/// Two frames of sound that is on are never so far apart, in ns.
const PAUSE: u64 = 1_000_000;

/// All of it, in the order of the pins' owners.
pub struct Outside {
    board: &'static Board,
    monitor: Option<MonitorInput>,
    listener: Option<Listener>,
    pub keyboard: Option<Keyboard>,
    pub mouse: Option<Mouse>,
    pub pad: Option<(PadPins, NesPad)>,
    pub usb: Port,
    pub serial: Option<Wire>,
    now: u64,
    /// Pins that are held low all the time.
    low: u64,
    /// One of them has to look at the pins in each step.
    busy: bool,
}

impl Outside {
    pub fn new(keys: &Keys, emu: &mut Emulator) -> Result<Self, String> {
        let board = keys.board;
        let monitor = keys.screen;
        let monitor = monitor.map(|screen| MonitorInput::new(screen, &board.video, emu));
        let listener = keys.sound.map(|sound| match sound {
            Sound::Pwm => {
                let at = board.pwm.unwrap_or_default().map(pwm);
                at.iter().for_each(|&(slice, _)| emu.pwm_listen(slice));
                Listener::Pwm {
                    at,
                    heard: Default::default(),
                    frames: Vec::new(),
                    rate: 0.0,
                }
            }
            Sound::I2s => {
                let [data, bclk, lrck] = board.i2s.unwrap_or_default();
                if let Some((n, address)) = board.codec {
                    emu.attach_i2c_sink(n, address);
                }
                Listener::I2s {
                    capture: I2sCapture::new(emu.sys_clk_hz(), bclk, lrck, data),
                    last: 0,
                    time: 0,
                    count: 0,
                }
            }
        });
        let mut low = 0;
        if keys.screen == Some(Screen::Vga) {
            // The colours' resistor ladders, 470 and 1000 ohms to the
            // monitor's 75
            low |= 0x3F << board.video.first;
        }
        if keys.sound == Some(Sound::Pwm) {
            low |= board.filters;
        }
        emu.gpio_wire(low, 0);
        Ok(Self {
            board,
            monitor,
            listener,
            keyboard: keys.keyboard.then(Keyboard::new),
            mouse: keys.mouse.then(Mouse::new),
            pad: keys.pad.map(|pins| (pins, NesPad::new())),
            usb: Port::new(keys.usb, keys.stick.clone(), keys.usb_serial, emu)?,
            serial: match keys.serial {
                Some((tx, port)) => Some(Wire::new(tx, port, emu)?),
                None => None,
            },
            now: 0,
            low,
            busy: keys.keyboard
                || keys.mouse
                || keys.pad.is_some()
                || keys.sound == Some(Sound::I2s),
        })
    }

    /// After each step of the emulator, at `now` in ns.
    #[inline]
    pub fn step(&mut self, emu: &mut Emulator, now: u64) {
        self.now = now;
        if self.busy {
            self.wires(emu, now);
        }
    }

    fn wires(&mut self, emu: &mut Emulator, now: u64) {
        let pins = emu.gpio_read_all();
        let level = |pin: u32| pins >> pin & 1 != 0;
        if let Some(Listener::I2s {
            capture,
            last,
            time,
            count,
        }) = &mut self.listener
        {
            let frames = capture.frames().len();
            capture.tick(pins as u32, emu.cycles());
            if capture.frames().len() != frames {
                if now - *last < PAUSE {
                    *time += now - *last;
                    *count += 1;
                }
                *last = now;
            }
        }
        let mut wired = self.low;
        let mut high = 0;
        let at = |clk| Lines {
            clk: level(clk),
            data: level(clk + 1),
        };
        let mut hold = |clk: u32, lines: Lines| {
            wired |= 3 << clk;
            high |= (u64::from(lines.clk) | u64::from(lines.data) << 1) << clk;
        };
        if let (Some(keyboard), Some(clk)) = (&mut self.keyboard, self.board.keyboard) {
            keyboard.tick(now, at(clk));
            hold(clk, keyboard.lines());
        }
        if let (Some(mouse), Some(clk)) = (&mut self.mouse, self.board.mouse) {
            mouse.tick(now, at(clk));
            hold(clk, mouse.lines());
        }
        if let Some((pins, pad)) = &mut self.pad {
            wired |= 1 << pins.data;
            high |= u64::from(pad.tick(level(pins.latch), level(pins.clock))) << pins.data;
        }
        emu.gpio_wire(wired, high);
    }

    /// Now and then: takes what the chip has sent.
    pub fn collect(&mut self, emu: &mut Emulator) {
        if let Some(wire) = &mut self.serial {
            wire.exchange(emu);
        }
        if let Some(mut adapter) = self.usb.adapter() {
            adapter.exchange(self.now);
        }
        if let Some(monitor) = &mut self.monitor {
            monitor.collect(emu);
        }
        if let Some(Listener::Pwm {
            at,
            heard,
            frames,
            rate,
        }) = &mut self.listener
        {
            let mut taken: [Vec<[u16; 2]>; 2] = at.map(|(slice, _)| emu.pwm_take_heard(slice));
            if at[0].0 == at[1].0 {
                taken[1] = taken[0].clone();
            }
            for ((heard, taken), (slice, output)) in heard.iter_mut().zip(taken).zip(*at) {
                if !taken.is_empty() {
                    let (counts, periods) = emu.pwm_period(slice);
                    let sample = |level: u16| {
                        ((u32::from(level) * 0x1_0000 / counts) as i32 - 0x8000).min(0x7FFF) as i16
                    };
                    heard.extend(taken.iter().map(|levels| sample(levels[output])));
                    *rate = periods;
                }
            }
            let [right, left] = heard;
            let n = right.len().min(left.len());
            frames.extend(left.drain(..n).zip(right.drain(..n)));
        }
    }

    /// The keyboard, the mouse, the pad and the USB port have told the chip all.
    pub fn is_idle(&self) -> bool {
        self.keyboard.as_ref().is_none_or(Keyboard::is_idle)
            && self.mouse.as_ref().is_none_or(Mouse::is_idle)
            && self.usb.is_idle()
    }

    /// The screen into a PNG file; `Err` too if there is no picture.
    pub fn save_picture(&self, path: &str) -> Result<(), String> {
        let picture = self.monitor.as_ref().map(MonitorInput::picture);
        let Some(picture) = picture.filter(|p| p.width != 0) else {
            return Err(format!("{path}: no picture on the screen"));
        };
        crate::png::encode(&picture)
            .and_then(|file| std::fs::write(path, file))
            .map_err(|e| format!("{path}: {e}"))
    }

    /// The sound into a WAV file; `Err` too if there was none.
    pub fn save_sound(&self, path: &str) -> Result<(), String> {
        let (frames, rate) = match &self.listener {
            Some(Listener::Pwm { frames, rate, .. }) => (&frames[..], *rate),
            Some(Listener::I2s {
                capture,
                time,
                count,
                ..
            }) => (capture.frames(), *count as f64 * 1e9 / *time as f64),
            None => (&[][..], 0.0),
        };
        if frames.len() < 2 {
            return Err(format!("{path}: no sound"));
        }
        write_wav(Path::new(path), rate.round() as u32, frames).map_err(|e| format!("{path}: {e}"))
    }
}
