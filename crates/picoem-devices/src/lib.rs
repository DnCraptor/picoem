//! Off-chip device models for the picoem emulator workspace.
//!
//! This crate holds external (board-level) devices that compose with the
//! chip emulators (`rp2040_emu`, `rp2350_emu`) but are not part of the chips
//! themselves. Each device is a concrete struct with its own API — no
//! trait polymorphism.
//!
//! Devices fall into two categories:
//!
//! * **Pin-driving** (e.g. PSRAM) — participates in the per-cycle GPIO
//!   merge inside the emulator's `update_gpio()`. Hosted on `Bus` as a
//!   typed field.
//! * **Observer** (e.g. LCD decoder, I2S capture, monitor) — reads GPIO
//!   state from outside the step loop. Called by the app or harness, not by
//!   the emulator core.
//!
//! The PS/2 keyboard and mouse and the NES pad are both: the app gives them
//! the levels of their pins between the emulator's steps, and gets the levels
//! they hold them at.

pub mod i2s_capture;
pub mod lcd;
pub mod monitor;
pub mod nes_pad;
pub mod ps2;
pub mod psram;

pub use i2s_capture::I2sCapture;
pub use lcd::{LcdDecoder, LcdState};
pub use monitor::{Link, Monitor, Picture};
pub use nes_pad::NesPad;
pub use ps2::{Keyboard, Mouse};
pub use psram::Psram;
