//! What firmware built with the pico-sdk does before and beside its `main`,
//! each thing by itself.

use crate::bus::Bus;
use crate::core::CortexM33;
use crate::peripherals::spi::SpiDevice;

const DATA: u32 = 0x2000_1000;

fn core_and_bus() -> (CortexM33, Bus) {
    let mut bus = Bus::new();
    bus.resets_state = 0;
    (CortexM33::new(0, bus.atomics.clone()), bus)
}

/// `ldaex*` and `stlex*`, with the SDK's software spin lock `strexb`, as the
/// assembler has them, and `lda*`, `stl*`.
#[test]
fn acquire_and_release() {
    let (mut cpu, mut bus) = core_and_bus();
    cpu.set_reg(1, DATA);
    for (size, mask) in [(0, 0xFFu32), (1, 0xFFFF), (2, 0xFFFF_FFFF)] {
        let form = size << 4;
        bus.write32(DATA, 0x8765_4321, 0);
        cpu.execute_one_wide_with_bus(0xE8D1, 0x0FCF | form, &mut bus); // ldaex r0, [r1]
        assert_eq!(cpu.reg(0), 0x8765_4321 & mask);
        cpu.set_reg(0, 0x1234_5678);
        for refused in [0, 1] {
            cpu.execute_one_wide_with_bus(0xE8C1, 0x0FC2 | form, &mut bus); // stlex r2, r0, [r1]
            assert_eq!(cpu.reg(2), refused, "size {size}");
            assert_eq!(
                bus.read32(DATA, 0),
                0x8765_4321 & !mask | 0x1234_5678 & mask
            );
            cpu.set_reg(0, 0);
        }
        cpu.set_reg(0, 0xFFFF_FFFF);
        cpu.execute_one_wide_with_bus(0xE8C1, 0x0F8F | form, &mut bus); // stl r0, [r1]
        assert_eq!(bus.read32(DATA, 0) & mask, mask);
        cpu.set_reg(0, 0);
        cpu.execute_one_wide_with_bus(0xE8D1, 0x0F8F | form, &mut bus); // lda r0, [r1]
        assert_eq!(cpu.reg(0), mask);
    }
    // spin_lock_unsafe_blocking: ldaexb, cmp, strexb
    bus.write32(DATA, 0, 0);
    cpu.execute_one_wide_with_bus(0xE8D1, 0x0FCF, &mut bus);
    cpu.set_reg(0, 1);
    cpu.execute_one_wide_with_bus(0xE8C1, 0x0F42, &mut bus);
    assert_eq!((cpu.reg(2), bus.read32(DATA, 0)), (0, 1));
}

/// `ldmia.w sp!, {r4, pc}` and `ldr.w pc, [sp], #4` end a handler as `pop`
/// does: the frame is above what they take off the stack.
#[test]
fn a_wide_pop_ends_a_handler() {
    for (hw0, hw1, words) in [(0xE8BDu16, 0x8010u16, 2u32), (0xF85D, 0xFB04, 1)] {
        let (mut cpu, mut bus) = core_and_bus();
        cpu.regs.msp = 0x2000_2000;
        cpu.regs.r[13] = cpu.regs.msp;
        cpu.regs.set_pc(0x2000_0400);
        cpu.set_reg(0, 0x1111);
        cpu.ppb.vtor = 0x2000_4000;
        bus.write32(0x2000_4000 + 14 * 4, 0x2000_0201, 0);
        cpu.test_enter_exception(14, &mut bus);
        cpu.set_reg(0, 0);
        cpu.regs.r[13] -= 4 * words;
        let sp = cpu.regs.r[13];
        bus.write32(sp, 0x4444, 0);
        bus.write32(sp + 4 * (words - 1), cpu.regs.r[14], 0);
        cpu.execute_one_wide_with_bus(hw0, hw1, &mut bus);
        assert!(cpu.pending_fault.is_none(), "{:?}", cpu.pending_fault);
        assert_eq!(
            (cpu.regs.ipsr(), cpu.regs.sp(), cpu.reg(0), cpu.regs.pc()),
            (0, 0x2000_2000, 0x1111, 0x2000_0400),
            "{hw0:04x} {hw1:04x}"
        );
    }
}

#[test]
fn cps_names_its_masks() {
    let (mut cpu, _) = core_and_bus();
    cpu.execute_one(0xB672); // cpsid i
    assert_eq!((cpu.regs.primask, cpu.regs.faultmask), (1, 0));
    cpu.execute_one(0xB662); // cpsie i
    cpu.execute_one(0xB671); // cpsid f
    assert_eq!((cpu.regs.primask, cpu.regs.faultmask), (0, 1));
    cpu.execute_one(0xB661); // cpsie f
    assert_eq!((cpu.regs.primask, cpu.regs.faultmask), (0, 0));
}

/// The SDK enables CP10 alone; that is all of the FPU.
#[test]
fn cp10_enables_the_fpu() {
    let (mut cpu, mut bus) = core_and_bus();
    cpu.ppb.cpacr = 3 << 20;
    cpu.set_reg(0, 0x4000_0000);
    for (hw0, hw1) in [(0xEE00, 0x0A10), (0xED2D, 0x8B02)] {
        // vmov s0, r0; vpush {d8}, which is CP11's
        cpu.regs.r[13] = 0x2000_2000;
        cpu.execute_one_wide_with_bus(hw0, hw1, &mut bus);
        assert!(cpu.pending_fault.is_none(), "{hw0:04x} {hw1:04x}");
    }
    cpu.ppb.cpacr = 3 << 22;
    cpu.execute_one_wide_with_bus(0xEE00, 0x0A10, &mut bus);
    assert!(cpu.pending_fault.is_some());
}

#[test]
fn absent_cs1_never_reads_cs0() {
    let (_, mut bus) = core_and_bus();
    bus.attach_flash(4 << 20);
    bus.program_flash(0x240, &0x1234_5678u32.to_le_bytes());
    for addr in [0x1100_0240, 0x1500_0240, 0x1d00_0240] {
        assert_eq!(bus.read32(addr, 0), 0);
        assert!(bus.bus_fault(0));
        assert_eq!(bus.bus_fault_addr(0), addr);
        bus.clear_bus_fault(0);
    }
    assert_eq!(bus.read32(0x1000_0240, 0), 0x1234_5678);
}

#[test]
fn forced_irqs_reach_both_cores_with_the_enable_mask_clear() {
    use crate::irq::*;
    use crate::peripherals::{adc, pwm};
    for (force, source, line) in [
        (0x5000_0408, 1, IRQ_DMA_IRQ_0),
        (0x5000_0418, 2, IRQ_DMA_IRQ_1),
        (0x5000_0428, 4, IRQ_DMA_IRQ_2),
        (0x5000_0438, 8, IRQ_DMA_IRQ_3),
        (pwm::PWM_BASE + pwm::INTF0, 1 << 11, IRQ_PWM_IRQ_WRAP_0),
        (pwm::PWM_BASE + pwm::INTF1, 1, IRQ_PWM_IRQ_WRAP_1),
        (adc::ADC_BASE + adc::INTF, 1, IRQ_ADC_IRQ_FIFO),
    ] {
        let mut bus = Bus::new();
        bus.write32(force, source, 0);
        bus.tick_peripherals(1);
        assert_eq!(bus.read32(force + 4, 0), source);
        for core in 0..2 {
            assert_ne!(bus.atomics.irq_pending_load(core) & (1 << line), 0);
        }
        bus.write32(force + 0x3000, source, 0);
        assert_eq!(bus.read32(force + 4, 0), 0);
    }
}

#[test]
fn sio_high_bank_has_a_reserved_byte() {
    use crate::core::bus_trait::{CoreBus, GpioOp};
    let mut bus = Bus::new();
    for (oe, base) in [(false, 0xd000_0014), (true, 0xd000_0034)] {
        bus.write32(base, u32::MAX, 0);
        assert_eq!(bus.gpio_read(oe, 1), 0xff00_ffff);
        bus.gpio_write(oe, 1, GpioOp::Xor, u32::MAX);
        assert_eq!(bus.read32(base, 0), 0);
        bus.write32(base + 8, u32::MAX, 0);
        assert_eq!(bus.read32(base, 0), 0xff00_ffff);
    }
}

#[test]
fn wired_clock_release_is_visible_within_a_quantum() {
    use crate::core::bus_trait::{CoreBus, GpioOp};
    let mut emu = crate::Emulator::new(Default::default());
    for pin in [0, 46] {
        let bit = 1 << (pin % 32);
        let bank = pin / 32;
        emu.gpio_wire(1 << pin, 1 << pin);
        crate::pio_tests::select_gpio(&mut emu, pin, 5);
        let bus = &mut emu.bus;
        let input = 0xd000_0004 + bank * 4;
        assert_eq!(bus.read32(input, 0) & bit, bit);
        bus.write32(0xd000_0038 + bank * 4, bit, 0);
        assert_eq!(bus.gpio_read_in(bank as usize) & bit, 0);
        bus.gpio_write(true, bank as usize, GpioOp::Clear, bit);
        assert_eq!(bus.read32(input, 0) & bit, bit);
        bus.gpio_write(true, bank as usize, GpioOp::Set, bit);
        bus.write32(0xd000_0040 + bank * 4, bit, 0);
        assert_eq!(bus.gpio_read_in(bank as usize) & bit, bit);
        let events = bus.read32(0x4002_8230 + pin / 8 * 4, 0);
        assert_eq!((events >> (pin % 8 * 4)) & 15, 0xe);
    }
}

#[test]
fn inover_applies_to_sio_but_not_the_irq_input() {
    let mut emu = crate::Emulator::new(Default::default());
    emu.bus.write32(GPIO_CTRL + 46 * 8, 2 << 16 | 31, 0);
    emu.gpio_write(46, true);
    assert_eq!(emu.bus.read32(0xd000_0008, 0) & (1 << 14), 0);
    assert_eq!(emu.bus.read32(0x4002_8244, 0) >> 24 & 15, 10);
}

#[test]
fn bank0_edge_reaches_only_the_selected_core() {
    let mut emu = crate::Emulator::new(Default::default());
    emu.core_mut(0).halt();
    emu.core_mut(1).halt();
    emu.bus.write32(0x4002_82a4, 8 << 24, 0);
    emu.gpio_write(46, true);
    emu.step().unwrap();
    let line = 1 << crate::irq::IRQ_IO_IRQ_BANK0;
    assert_eq!(emu.bus.atomics.irq_pending_load(0) & line, 0);
    assert_ne!(emu.bus.atomics.irq_pending_load(1) & line, 0);
    assert_eq!(emu.bus.read32(0x4002_8214, 0), 1 << 14);
    emu.bus.write32(0x4002_8244, 8 << 24, 0);
    assert_eq!(emu.bus.read32(0x4002_8214, 0), 0);
}

const GPIO_CTRL: u32 = 0x4002_8004;
const GPIO_PAD: u32 = 0x4003_8004;
const M1_UNCACHED: u32 = 0x1500_0000;
const M1_CACHED: u32 = 0x1100_0000;
const QMI: u32 = 0x400d_0000;

fn psram_id(bus: &mut Bus) -> u16 {
    const DIRECT_CS1: u32 = 1 | (1 << 3);
    const NO_PUSH: u32 = 1 << 20;
    bus.write32(QMI, DIRECT_CS1, 0);
    for byte in [0x9f, 0, 0, 0] {
        bus.write32(QMI + 4, NO_PUSH | byte, 0);
    }
    bus.write32(QMI + 4, 0, 0);
    bus.write32(QMI + 4, 0, 0);
    let id = bus.read32(QMI + 8, 0) << 8 | bus.read32(QMI + 8, 0);
    bus.write32(QMI, 0, 0);
    id as u16
}

#[test]
fn narrow_bank0_writes_replicate_across_the_register() {
    let mut bus = Bus::new();
    bus.write8(GPIO_CTRL + 2, 0x13, 0);
    assert_eq!(bus.read32(GPIO_CTRL, 0), 0x1003_1013);
    bus.write16(GPIO_CTRL + 2, 0x3123, 0);
    assert_eq!(bus.read32(GPIO_CTRL, 0), 0x3003_3003);
    bus.write8(GPIO_PAD + 1, 0x51, 0);
    assert_eq!(bus.read32(GPIO_PAD, 0), 0x151);
}

#[test]
fn psram_cs_tracks_pin_mux_isolation_and_output_overrides() {
    let mut emu = crate::Emulator::new(Default::default());
    for pin in [1, 20, 46, 48, 255] {
        assert!(emu.attach_psram_on_cs(4096, pin).is_err());
    }
    for pin in [0, 8, 19, 47] {
        emu.attach_psram_on_cs(4096, pin).unwrap();
        let ctrl = GPIO_CTRL + 8 * u32::from(pin);
        let pad = GPIO_PAD + 4 * u32::from(pin);
        let bus = &mut emu.bus;
        bus.write32(ctrl, 9, 0);
        assert_eq!(psram_id(bus), 0, "isolated pad");
        bus.write32(pad, 0x5a, 0);
        assert_eq!(psram_id(bus), 0x0d5d);
        for bits in [3 << 12, 2 << 14] {
            bus.write32(ctrl + 0x2000, bits, 0);
            assert_eq!(psram_id(bus), 0);
            bus.write32(ctrl + 0x3000, bits, 0);
            assert_eq!(psram_id(bus), 0x0d5d);
        }
        bus.write32(pad, 0xda, 0);
        assert_eq!(psram_id(bus), 0, "pad output disabled");
        bus.write32(pad, 0x5a, 0);
        bus.write32(ctrl, 5, 0);
        assert_eq!(psram_id(bus), 0, "SIO selected");
        emu.reset();
        assert_eq!(psram_id(&mut emu.bus), 0);
    }
    emu.attach_psram(4096);
    assert_eq!(psram_id(&mut emu.bus), 0x0d5d);
}

#[test]
fn cs1_disconnect_only_affects_external_transfers() {
    let mut emu = crate::Emulator::new(Default::default());
    emu.attach_psram_on_cs(4096, 47).unwrap();
    let bus = &mut emu.bus;
    let ctrl = GPIO_CTRL + 8 * 47;
    bus.write32(QMI + 0x24, 0x612aa, 0);
    bus.write32(GPIO_PAD + 4 * 47, 0x5a, 0);
    bus.write32(GPIO_CTRL + 8 * 8, 9, 0);
    bus.write32(GPIO_PAD + 4 * 8, 0x5a, 0);
    assert_eq!(
        psram_id(bus),
        0,
        "GPIO8 cannot select a chip wired to GPIO47"
    );
    bus.write32(ctrl, 9, 0);
    bus.write32(M1_UNCACHED, 123, 0);
    bus.write32(M1_UNCACHED + 4, 456, 0);
    assert_eq!(bus.read32(M1_CACHED, 0), 123);
    bus.write32(ctrl, 9 | (3 << 12), 0);
    bus.write32(M1_UNCACHED, 789, 0);
    assert_eq!(bus.read32(M1_CACHED, 0), 123);
    assert_eq!(bus.read32(M1_UNCACHED + 4, 0), 0x4444_4444);
    assert_eq!(bus.read8(0x1d00_000b, 0), 0xbb);
    assert_eq!(bus.read16(M1_UNCACHED + 6, 0), 0x6666);
    assert_eq!(bus.read32(M1_CACHED + 12, 0), 0x8888_8888);
    bus.write32(0x400c_8014, M1_CACHED + 4, 0);
    bus.write32(0x400c_8018, 1, 0);
    bus.tick_peripherals(1);
    assert_eq!(bus.read32(0x400c_801c, 0), 0x4444_4444);
    bus.write32(M1_CACHED + 4, 999, 0);
    bus.write32(M1_CACHED + 16, 111, 0);
    bus.write8(0x1900_0003, 0, 0);
    bus.write32(ctrl, 9, 0);
    assert_eq!(bus.read32(M1_UNCACHED, 0), 123);
    assert_eq!(bus.read32(M1_UNCACHED + 4, 0), 456);
    assert_eq!(bus.read32(M1_CACHED + 4, 0), 999);
    bus.write8(0x1900_0013, 0, 0);
    assert_eq!(bus.read32(M1_UNCACHED + 16, 0), 111);
    assert!(!bus.bus_fault(0));
}

/// How murr finds a PSRAM's size: it writes where a smaller chip has its
/// start again.
#[test]
fn a_small_psram_repeats() {
    const MB: u32 = 1 << 20;
    let (_, mut bus) = core_and_bus();
    bus.attach_psram(2 * MB as usize);
    bus.write32(0x400C_8000, 0b11 << 10 | 0b11, 0); // XIP_CTRL.WRITABLE_M0, _M1
    bus.write32(0x1500_0000, 0x1234_5678, 0);
    for at in [0x1500_0000 + 2 * MB, 0x1500_0000 + 6 * MB] {
        assert_eq!(bus.read32(at, 0), 0x1234_5678, "{at:x}");
    }
    bus.write32(0x1500_0000 + 2 * MB, 0xAA, 0);
    assert_eq!(bus.read32(0x1500_0000, 0), 0xAA);
}

/// `ATRANS` moves the flash of the cached and the uncached window, and not
/// that of the third one, where the boot ROM reads.
#[test]
fn the_untranslated_window() {
    let (_, mut bus) = core_and_bus();
    bus.attach_flash(4 << 20);
    bus.program_flash(0, &1u32.to_le_bytes());
    bus.program_flash(0x10_0000, &2u32.to_le_bytes());
    bus.write32(0x400D_0034, 0x400 << 16 | 0x100, 0); // ATRANS0: from 1 MB
    assert_eq!(bus.read32(0x1400_0000, 0), 2);
    assert_eq!(bus.read32(0x1C00_0000, 0), 1);
}

/// `clock_get_hz()` believes what it has set; `frequency_count_khz()` counts.
#[test]
fn clocks_can_be_counted() {
    let (_, mut bus) = core_and_bus();
    let count = |bus: &mut Bus, src: u32| {
        bus.write32(0x4001_00A0, src, 0); // FC0_SRC
        assert_eq!(bus.read32(0x4001_00A4, 0) & 1 << 4, 1 << 4, "DONE");
        bus.read32(0x4001_00A8, 0) >> 5
    };
    let sys = count(&mut bus, 9);
    assert_eq!(sys, bus.clock_tree.sys_clk_hz / 1000, "clk_sys");
    bus.write32(0x4001_0048, 1 << 11, 0); // CLK_PERI_CTRL.ENABLE, from clk_sys
    assert_eq!(count(&mut bus, 0x0A), sys);
    bus.write32(0x4001_004C, 2 << 16, 0); // CLK_PERI_DIV
    assert_eq!(count(&mut bus, 0x0A), sys / 2);
}

/// GPIO 32 to 47 of the SIO.
#[test]
fn the_pins_above_31() {
    let (_, mut bus) = core_and_bus();
    bus.write32(0xD000_003C, 1 << 15, 0); // GPIO_HI_OE_SET: GPIO 47
    bus.write32(0xD000_001C, 1 << 15 | 1, 0); // GPIO_HI_OUT_SET
    bus.write32(0xD000_0024, 1, 0); // GPIO_HI_OUT_CLR
    assert_eq!(bus.read32(0xD000_0014, 0), 1 << 15);
    assert_eq!(bus.read32(0xD000_0034, 0), 1 << 15);
    assert_eq!(bus.read32(0xD000_0010, 0), 0, "the other bank");
}

#[test]
fn spi1_chip_select_uses_the_physical_high_pad() {
    const SPI1: u32 = 0x4008_8000;
    let (_, mut bus) = core_and_bus();
    bus.spi[1].attach(Box::new(Echo(0)), 43);
    bus.write32(SPI1 + 0x10, 2, 0);
    bus.write32(SPI1, 7, 0);
    bus.write32(SPI1 + 4, 2, 0);
    let receive = |bus: &mut Bus| {
        bus.write32(SPI1 + 8, 0, 0);
        bus.tick_peripherals(2000);
        bus.read32(SPI1 + 8, 0)
    };
    bus.write32(0xd000_003c, 1 << 11, 0);
    bus.write32(GPIO_CTRL + 43 * 8, 5, 0);
    assert_eq!(
        receive(&mut bus),
        0xff,
        "an isolated output cannot select SPI1"
    );
    bus.write32(GPIO_PAD + 43 * 4, 0x16, 0);
    assert_eq!(receive(&mut bus), 0x11);
    bus.write32(0xd000_001c, 1 << 11, 0);
    assert_eq!(receive(&mut bus), 0xff);
}

struct Echo(u8);
impl SpiDevice for Echo {
    fn select(&mut self, selected: bool) {
        self.0 = if selected { 0x10 } else { 0 };
    }
    fn exchange(&mut self, byte: u8) -> u8 {
        self.0 += 1;
        byte ^ self.0
    }
}

/// Every frame that goes out brings one in: the device's while its chip
/// select is low, else ones. The ninth has no room.
#[test]
fn spi_receives_what_it_sends_for() {
    const SPI0: u32 = 0x4008_0000;
    let (_, mut bus) = core_and_bus();
    bus.spi[0].attach(Box::new(Echo(0)), 5);
    bus.write32(GPIO_CTRL + 5 * 8, 5, 0);
    bus.write32(GPIO_PAD + 5 * 4, 0x56, 0);
    bus.write32(SPI0 + 0x10, 2, 0); // CPSR
    bus.write32(SPI0, 7, 0); // CR0: 8 bits
    bus.write32(SPI0 + 4, 2, 0); // CR1.SSE
    bus.write32(0xD000_0038, 1 << 5, 0); // GPIO_OE_SET
    let exchange = |bus: &mut Bus, bytes: &[u32]| {
        for &b in bytes {
            bus.write32(SPI0 + 8, b, 0);
        }
        bus.tick_peripherals(2000);
        let mut got = Vec::new();
        while bus.read32(SPI0 + 0x0C, 0) & 4 != 0 {
            got.push(bus.read32(SPI0 + 8, 0)); // SR.RNE
        }
        got
    };
    bus.write32(0xD000_0018, 1 << 5, 0);
    bus.tick_peripherals(1);
    assert_eq!(exchange(&mut bus, &[1, 2]), [0xFF, 0xFF]);
    bus.write32(0xD000_0020, 1 << 5, 0);
    bus.tick_peripherals(1);
    assert_eq!(exchange(&mut bus, &[0x80, 0]), [0x91, 0x12]);
    exchange(&mut bus, &[0]);
    for _ in 0..9 {
        bus.write32(SPI0 + 8, 0, 0);
        bus.tick_peripherals(200);
    }
    assert_eq!(bus.read32(SPI0 + 0x18, 0) & 1, 1, "RIS.ROR");
}

/// The host at a UART's pins: it hears what is sent and types.
#[test]
fn uart_has_a_host() {
    const UART0: u32 = 0x4007_0000;
    let (_, mut bus) = core_and_bus();
    bus.uart[0].listen();
    assert!(!bus.uart[0].receive(b'x'), "it is off");
    bus.write32(UART0 + 0x24, 1, 0); // IBRD
    bus.write32(UART0 + 0x2C, 0x70, 0); // LCR_H: 8 bits, FIFOs
    bus.write32(UART0 + 0x30, 0x301, 0); // CR: UARTEN, TXE, RXE
    for b in b"ok\n" {
        bus.write32(UART0, *b as u32, 0);
    }
    bus.tick_peripherals(10_000);
    assert_eq!(bus.uart[0].take_heard(), b"ok\n");
    assert!(bus.uart[0].take_heard().is_empty());
    assert!(
        (0..100).any(|_| !bus.uart[0].receive(b'y')),
        "the FIFO is full"
    );
    assert_eq!(bus.read32(UART0, 0) & 0xFF, b'y' as u32);
    assert!(bus.uart[0].receive(b'z'));
}
