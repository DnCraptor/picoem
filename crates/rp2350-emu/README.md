# rp2350-emu

> **Status:** Personal research project — no maintenance commitments.
> See the [project repository](https://github.com/0x4D44/picoem).

[![Crates.io](https://img.shields.io/crates/v/rp2350-emu.svg)](https://crates.io/crates/rp2350-emu)
[![Docs.rs](https://docs.rs/rp2350-emu/badge.svg)](https://docs.rs/rp2350-emu)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](https://github.com/0x4D44/picoem)

A firmware emulator with configurable timing for the **Raspberry Pi RP2350 / RP2354**
(dual Arm Cortex-M33 @ 150 MHz, 520 KB SRAM, FPU, coprocessors, PIO).

`rp2350-emu` is the RP2350-side of the [picoem](https://github.com/0x4D44/picoem)
workspace. It boots the real Raspberry Pi bootrom, runs ARMv8-M Mainline
firmware, and is differentially validated against both QEMU's Cortex-M33 and
real RP2354 silicon via SWD.

## Quick start

To use the APIs in this fork, add the Git dependency to `Cargo.toml`. Use a tested commit for repeatable comparisons.

```toml
[dependencies]
rp2350-emu = { git = "https://github.com/xrip/picoem.git", branch = "main" }
```

Minimal usage:

```rust,no_run
use rp2350_emu::{EmulatorBuilder, ExecutionModel};

let bootrom = std::fs::read("bootrom-combined.bin")?;
let firmware = std::fs::read("my_firmware.bin")?;

let mut emu = EmulatorBuilder::new(Default::default())
    .execution(ExecutionModel::Serial)
    .build()?;

emu.load_bootrom(&bootrom);
emu.load_flash(&firmware);
emu.reset();
emu.run(1_000_000)?;

# Ok::<(), Box<dyn std::error::Error>>(())
```

The Raspberry Pi RP2350 bootrom is published by Raspberry Pi at
<https://github.com/raspberrypi/pico-bootrom-rp2350> under BSD-3-Clause.

## What's modelled

- **Dual Cortex-M33 cores** (ARMv8-M Mainline). All Thumb-16 and the
  modelled Thumb-32 subset, IT blocks, exception entry/return, lazy FP
  context save, NVIC, MPU seams.
- **VFPv5 single-precision FPU** with lazy FP context save (FPCCR/FPCAR),
  two-register `VMOV`, and doubleword `VLDR.64`/`VSTR.64`/`VLDM.64`/`VSTM.64`
  transfers aliasing `D0..D15` onto `S0..S31`.
- **Coprocessors** — GPIO/CP0 → SIO; DCP on CP4/CP5; RCP on CP7.
- **AHB5 bus fabric** with cycle accounting and APB-bridge latency.
- **520 KB SRAM** across 10 banks, 32 KB bootrom, XIP flash, optional
  QMI CS1 PSRAM (`attach_psram`), and a 16 KB 2-way XIP cache with
  `XIP_CTRL` counters, maintenance (`0x1800_0000..0x1BFF_FFFF`), and
  opt-in RP2350 A2 silicon-calibrated wait-state timing (`XipTimingConfig`).
- **Single-cycle IO** (SIO) — GPIO, spinlocks, FIFOs, and `INTERP0`/`INTERP1`
  (rotate-and-mask, `ADD_RAW`, `BLEND`, `CROSS_RESULT`, `FORCE_MSB`,
  `PEEK_FULL`/`POP_FULL`).
- **16-channel DMA** with all four control-block trigger aliases
  (`CTRL_TRIG`, `AL1_TRANS_COUNT_TRIG`, `AL2_WRITE_ADDR_TRIG`,
  `AL3_READ_ADDR_TRIG`), `DBG_TCR`, `RING_*`, `CHAIN_TO`, `IRQ_QUIET`,
  `CH_ABORT`, priority rounds, DREQ pacing and four interrupt outputs.
- **Three PIO blocks** with four state machines per block, FIFOs, clock
  dividers, forced instructions and side-set. Some PIO v1 functions such
  as neighbour IRQs still need work.
- **Clocks** — ROSC / XOSC / PLL_SYS / PLL_USB / dividers, all
  reprogrammable at runtime.
- **Peripherals** — TIMER0/1, TICKS, POWMAN, UART0/1, SPI0/1, I2C0/1,
  PWM, ADC, WATCHDOG, OTP, TRNG, SHA256, PSM, IO_BANK0, PADS_BANK0,
  CoreSight trace.

## External PSRAM and XIP timing

External QMI CS1 PSRAM (`0x1100_0000` cached, `0x1500_0000` uncached) and
XIP wait-state accounting are opt-in and disabled by default, so existing
single-cycle tests keep identical cycle counts.

Firmware can stream words from flash or PSRAM through `XIP_CTRL.STREAM_ADDR`
and `STREAM_CTR`. The two entries in the FIFO are shared by `STREAM_FIFO`
and `XIP_AUX` at `0x5050_0000`. For DMA, keep the read address fixed and
select `DREQ_XIP_STREAM` (49). Stopping a stream leaves buffered words
available. Drain them before starting an unrelated transfer.

The serial runtime tracks changes to the QMI timing and read/write formats
on both windows. Use one clock per step to check DMA data, BUSY and IRQ
ordering. Set up the memory before running the firmware. For a payload that
skips firmware initialization, use `mmio_write32` for QMI and BUSCTRL
registers. The raw memory method `poke` bypasses peripheral side effects.

```rust,no_run
use rp2350_emu::{EmulatorBuilder, XipTimingConfig};

let mut emu = EmulatorBuilder::new(Default::default())
    .step_quantum(1)
    .build()?;
emu.attach_psram_on_cs(8 << 20, 47)?;
emu.set_xip_timing(XipTimingConfig {
    auto_qmi_timing: true,
    ..Default::default()
});
# Ok::<(), Box<dyn std::error::Error>>(())
```

`attach_psram_on_cs` checks the mux and output path on GPIO0, 8, 19 or 47.
Use `attach_psram` for an SRAM test that skips pin configuration.
`XipTimingConfig::from_clocks` and `from_qmi_timing` provide fixed cost
estimates for tests that do not program the QMI registers.

Live timing includes the actual transfer size, wire format, receive
delay, chip-select timing and sequential bursts. A foreground miss delays
the next background stream request. At one clock per step, the serial
Cortex-M33 runtime arbitrates instruction fetches, scalar data accesses and
DMA requests in each SRAM bank. `BUSCTRL.BUS_PRIORITY` selects the higher
priority. Equal priorities rotate. A single unpaced SRAM copy can read
and write in the same clock on different banks. Other transfers still use
one outstanding beat. Contention between both cores remains approximate.
See [measured errors on RP2350B A2](../../docs/rp2350-a2.md).

## Execution models

`rp2350-emu` ships two interchangeable execution backends, selectable per
emulator instance:

- **`ExecutionModel::Serial`** (default) — single host thread runs both
  cores interleaved per `step_quantum`. The oracle-validated reference
  path (QEMU diff, silicon diff). Recommended for most uses.
- **`ExecutionModel::Threaded`** — six-thread worker runtime,
  barrier-synchronised at the quantum boundary. Faster for compute-heavy
  workloads. Currently supported on **x86_64 Windows and x86_64 Linux**;
  on other platforms `Builder::build()` returns
  `ConfigError::ThreadingUnavailable`.

## Features

- `threading` — feature-gates the threaded runtime. Opt-in for V1 so
  `cargo add rp2350-emu` works cross-platform out of the box; on x86_64
  Windows or x86_64 Linux, enable with
  `cargo add rp2350-emu --features threading` to use `ThreadedEmulator`.
- `testing` — opt-in panic-injection APIs for the panic-containment test
  suite. **Do not enable in production builds.**
- `test-hooks` — exposes test-only PIO hooks for cross-crate testing.

## Workspace context

This crate is part of the `picoem` workspace; the project also publishes:

- [`rp2040-emu`](https://crates.io/crates/rp2040-emu) — RP2040 (Cortex-M0+) emulator.
- [`picoem-common`](https://crates.io/crates/picoem-common) — shared primitives.
- [`picoem-devices`](https://crates.io/crates/picoem-devices) — off-chip device models.

The full workspace, including TUI applications, the test harness, the
QEMU + silicon differential oracles, and design documents, lives at
<https://github.com/0x4D44/picoem>.

## License

Dual-licensed under either:

- Apache License, Version 2.0
- MIT license

at your option.

*Raspberry Pi*, *RP2350*, and *RP2354* are trademarks of Raspberry Pi Ltd.
*Arm* and *Cortex-M33* are trademarks or registered trademarks of Arm
Limited. This project is independent and not affiliated with or endorsed
by either company.
