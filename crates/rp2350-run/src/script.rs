//! `SCRIPT=FILE`: what a user does, one command a line, one after the other.
//! README.md has the commands.

use picoem_devices::nes_pad;
use picoem_devices::ps2::{Key, LEFT, MIDDLE, RIGHT};
use rp2350_emu::Emulator;

use crate::keys::{Keys, text};
use crate::outside::Outside;

/// How long a key or a button is down, and then up, in ms.
const TAP: u64 = 50;
/// The same when text is typed.
const TYPING: u64 = 25;

#[derive(Debug, Clone, PartialEq, Eq)]
enum Step {
    Wait(u64),
    Until(Vec<u8>),
    Console(Vec<u8>),
    Down(Key),
    Up(Key),
    Move(i32, i32),
    Wheel(i32),
    ButtonDown(u8),
    ButtonUp(u8),
    Pad(u8),
    Picture(String),
}

#[derive(Debug)]
pub struct Script {
    /// With the number of its line.
    steps: Vec<(usize, Step)>,
    next: usize,
    /// The step that is waited for ends then, in ns.
    wake: Option<u64>,
    /// How much of the console `until` is past.
    read: usize,
}

fn key(name: &str) -> Result<Key, String> {
    Key::named(name).ok_or_else(|| format!("{name}: no such key"))
}

fn button(name: &str) -> Result<u8, String> {
    match name.to_ascii_lowercase().as_str() {
        "" | "left" => Ok(LEFT),
        "right" => Ok(RIGHT),
        "middle" => Ok(MIDDLE),
        _ => Err(format!("{name}: left, right or middle")),
    }
}

fn pad(names: &str) -> Result<u8, String> {
    names
        .split('+')
        .map(str::trim)
        .filter(|n| !n.is_empty())
        .try_fold(0, |held, name| {
            nes_pad::BUTTONS
                .iter()
                .position(|b| b.eq_ignore_ascii_case(name))
                .map(|i| held | 1 << i)
                .ok_or_else(|| format!("{name}: one of {:?}", nes_pad::BUTTONS))
        })
}

fn number<T: std::str::FromStr>(value: &str) -> Result<T, String> {
    value
        .parse()
        .map_err(|_| format!("{value:?} is not such a number"))
}

fn typing(text: &[u8]) -> Result<Vec<Step>, String> {
    let shift = key("Shift")?;
    let mut steps = Vec::new();
    for c in String::from_utf8_lossy(text).chars() {
        let (key, shifted) =
            Key::typing(c).ok_or_else(|| format!("{c:?} is on no key of a US keyboard"))?;
        if shifted {
            steps.push(Step::Down(shift));
        }
        steps.extend([Step::Down(key), Step::Wait(TYPING), Step::Up(key)]);
        if shifted {
            steps.push(Step::Up(shift));
        }
        steps.push(Step::Wait(TYPING));
    }
    Ok(steps)
}

/// The steps of a line. The device they are for has to be there.
fn line(line: &str, keys: &Keys) -> Result<Vec<Step>, String> {
    let (command, rest) = line.split_once(' ').unwrap_or((line, ""));
    let rest = rest.trim();
    let steps = match command {
        "wait" => vec![Step::Wait(number(rest)?)],
        "until" => vec![Step::Until(text(rest))],
        "console" => vec![Step::Console(text(rest))],
        "type" => typing(&text(rest))?,
        "key" => {
            let held = rest.split('+').map(key).collect::<Result<Vec<_>, _>>()?;
            let down = held.iter().map(|&k| Step::Down(k));
            let up = held.iter().rev().map(|&k| Step::Up(k));
            down.chain([Step::Wait(TAP)])
                .chain(up)
                .chain([Step::Wait(TAP)])
                .collect()
        }
        "press" => vec![Step::Down(key(rest)?)],
        "release" => vec![Step::Up(key(rest)?)],
        "mouse" => {
            let (x, y) = rest.split_once(' ').ok_or("mouse DX DY")?;
            vec![Step::Move(number(x)?, number(y.trim())?)]
        }
        "wheel" => vec![Step::Wheel(number(rest)?)],
        "click" => {
            let b = button(rest)?;
            vec![
                Step::ButtonDown(b),
                Step::Wait(TAP),
                Step::ButtonUp(b),
                Step::Wait(TAP),
            ]
        }
        "hold" => vec![Step::ButtonDown(button(rest)?)],
        "drop" => vec![Step::ButtonUp(button(rest)?)],
        "pad" => vec![Step::Pad(pad(rest)?)],
        "picture" if !rest.is_empty() => vec![Step::Picture(rest.into())],
        _ => return Err(format!("{command}: no such command")),
    };
    let (key, there) = match steps[0] {
        Step::Wait(_) | Step::Until(_) | Step::Console(_) => return Ok(steps),
        Step::Down(_) | Step::Up(_) => ("KEYBOARD=1", keys.keyboard),
        Step::Move(..) | Step::Wheel(_) | Step::ButtonDown(_) | Step::ButtonUp(_) => {
            ("MOUSE=1", keys.mouse)
        }
        Step::Pad(_) => ("PAD=1", keys.pad),
        Step::Picture(_) => ("SCREEN=", keys.screen.is_some()),
    };
    if !there {
        return Err(format!("{command} without {key}"));
    }
    Ok(steps)
}

impl Script {
    /// `name` is the file's, for messages.
    pub fn parse(name: &str, script: &str, keys: &Keys) -> Result<Self, String> {
        let mut steps = Vec::new();
        for (i, text) in script.lines().map(str::trim).enumerate() {
            if text.is_empty() || text.starts_with('#') {
                continue;
            }
            let of_line = line(text, keys).map_err(|e| format!("{name}:{}: {e}", i + 1))?;
            steps.extend(of_line.into_iter().map(|s| (i + 1, s)));
        }
        Ok(Self {
            steps,
            next: 0,
            wake: None,
            read: 0,
        })
    }

    /// The line it is at; `None` at its end.
    pub fn line(&self) -> Option<usize> {
        self.steps.get(self.next).map(|s| s.0)
    }

    /// Goes as far as it can at `now`, in ns. `said` is all that the console
    /// has said, `typed` what will be typed there.
    pub fn go(
        &mut self,
        now: u64,
        emu: &mut Emulator,
        outside: &mut Outside,
        said: &[u8],
        typed: &mut Vec<u8>,
    ) -> Result<(), String> {
        while let Some((_, step)) = self.steps.get(self.next) {
            // What the user does next, the chip has heard of the last
            if !outside.is_idle() {
                return Ok(());
            }
            let keyboard = outside.keyboard.as_mut();
            let mouse = outside.mouse.as_mut();
            match step {
                Step::Wait(ms) => {
                    if now < *self.wake.get_or_insert(now + ms * 1_000_000) {
                        return Ok(());
                    }
                    self.wake = None;
                }
                Step::Until(text) => {
                    let new = &said[self.read..];
                    let Some(at) = new.windows(text.len().max(1)).position(|w| w == text) else {
                        return Ok(());
                    };
                    self.read += at + text.len();
                }
                Step::Console(text) => typed.extend(text),
                Step::Down(key) => keyboard.into_iter().for_each(|k| k.press(*key)),
                Step::Up(key) => keyboard.into_iter().for_each(|k| k.release(*key)),
                Step::Move(x, y) => mouse.into_iter().for_each(|m| m.move_by(*x, *y)),
                Step::Wheel(n) => mouse.into_iter().for_each(|m| m.turn(*n)),
                Step::ButtonDown(b) => mouse.into_iter().for_each(|m| m.press(*b)),
                Step::ButtonUp(b) => mouse.into_iter().for_each(|m| m.release(*b)),
                Step::Pad(held) => outside.pad.iter_mut().for_each(|p| p.set(*held)),
                Step::Picture(path) => {
                    outside.collect(emu);
                    outside.save_picture(path)?;
                }
            }
            self.next += 1;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn keys(args: &[&str]) -> Keys {
        let args = ["a.uf2"].iter().chain(args).map(|s| s.to_string());
        Keys::parse(&args.collect::<Vec<_>>()).unwrap()
    }

    fn steps(script: &str) -> Result<Vec<(usize, Step)>, String> {
        let keys = keys(&["KEYBOARD=1", "MOUSE=1", "PAD=1", "SCREEN=VGA"]);
        Script::parse("s", script, &keys).map(|s| s.steps)
    }

    #[test]
    fn commands() {
        let k = |name| Key::named(name).unwrap();
        assert_eq!(
            steps("# a comment\n\nwait 20\nkey Win+F11\n").unwrap(),
            [
                (3, Step::Wait(20)),
                (4, Step::Down(k("Win"))),
                (4, Step::Down(k("F11"))),
                (4, Step::Wait(TAP)),
                (4, Step::Up(k("F11"))),
                (4, Step::Up(k("Win"))),
                (4, Step::Wait(TAP)),
            ]
        );
        assert_eq!(steps("type A").unwrap()[0].1, Step::Down(k("Shift")));
        assert_eq!(steps("type a\\r").unwrap().len(), 8);
        assert_eq!(steps("mouse -5 7").unwrap(), [(1, Step::Move(-5, 7))]);
        assert_eq!(steps("click right").unwrap().len(), 4);
        assert_eq!(steps("pad A+right").unwrap(), [(1, Step::Pad(0x81))]);
        assert_eq!(steps("pad").unwrap(), [(1, Step::Pad(0))]);
        assert_eq!(
            steps("console ls\\r").unwrap(),
            [(1, Step::Console(b"ls\r".into()))]
        );
    }

    #[test]
    fn mistakes_say_where() {
        for bad in ["jump", "wait x", "key Hyper", "mouse 5", "pad C", "picture"] {
            let e = steps(&format!("wait 1\n{bad}")).unwrap_err();
            assert!(e.starts_with("s:2: "), "{e}");
        }
        let e = Script::parse("s", "key a", &keys(&[])).unwrap_err();
        assert_eq!(e, "s:1: key without KEYBOARD=1");
    }
}
