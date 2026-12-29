use super::bus_trait::GpioOp;
use super::{CoreBus, CortexM33, Fault};

/// The RCP's booleans (pico-sdk `hardware/rcp.h`); no other value is one.
const RCP_TRUE: u32 = 0xA500_A500;
const RCP_FALSE: u32 = 0x00C3_00C3;

fn rcp_bvalid(v: u32) -> bool {
    v == RCP_TRUE || v == RCP_FALSE
}

/// One pin of 0 to 47: `GPIO_OUT` or `GPIO_OE` of its bank.
fn gpio_write_pin<B: CoreBus>(bus: &mut B, oe: bool, pin: u32, op: GpioOp) {
    bus.gpio_write(oe, (pin >> 5 & 1) as usize, op, 1 << (pin & 31));
}

impl CortexM33 {
    /// Top-level coprocessor dispatch.
    pub(crate) fn thumb32_coprocessor<B: CoreBus>(
        &mut self,
        hw0: u16,
        hw1: u16,
        bus: &mut B,
    ) -> u32 {
        let coproc = ((hw1 >> 8) & 0xF) as u8;

        // Check CPACR (2 bits per coprocessor). Phase 0b.1 Commit B:
        // per-core PPB (including CPACR) now lives on `self.ppb`.
        // CP10's field is for the whole FPU: Armv8-M ignores CP11's, and the
        // pico-sdk sets CP10's alone.
        let cpacr = self.ppb.cpacr;
        let field = if coproc == 11 { 10 } else { coproc as u32 };
        let access = (cpacr >> (field * 2)) & 0x3;
        if access == 0 {
            self.pending_fault = Some(Fault::UsageFault);
            return 0;
        }

        match coproc {
            0 => self.cp0_gpioc(hw0, hw1, bus),
            4 => self.cp4_dcp(hw0, hw1, bus),
            7 => self.cp7_rcp(hw0, hw1, bus),
            10 | 11 => self.fpu_execute(hw0, hw1, bus),
            _ => {
                self.pending_fault = Some(Fault::UsageFault);
                0
            }
        }
    }

    /// CP0 (GPIOC): the instructions of the pico-sdk's
    /// `hardware/gpio_coproc.h`.
    ///
    /// | Instruction                       | Does                            |
    /// |-----------------------------------|---------------------------------|
    /// | `mcr p0, #op, Rt, c0, cR`         | op 0-3: register R with Rt;     |
    /// |                                   | op 5-7: its pin number Rt       |
    /// | `mcrr p0, #op, Rt, Rt2, cR`       | op 0-3: both banks, Rt2 high;   |
    /// |                                   | op 4: pin Rt becomes Rt2;       |
    /// |                                   | op 5-7: pin Rt, if Rt2;         |
    /// |                                   | op 8-11: bank Rt2 with Rt       |
    /// | `mrc p0, #0, Rt, c0, cR`          | reads register R                |
    /// | `mrrc p0, #0, Rt, Rt2, cR`        | reads both banks                |
    ///
    /// The lower two bits of op: 0 put, 1 xor, 2 set, 3 clear. Register: 0
    /// OUT, 4 OE, 8 IN, and 1 more for the pins from 32 on; the forms for
    /// both banks and for single pins name the lower one. Cycle cost: 1.
    fn cp0_gpioc<B: CoreBus>(&mut self, hw0: u16, hw1: u16, bus: &mut B) -> u32 {
        let rt = ((hw1 >> 12) & 0xF) as usize;
        let crm = (hw1 & 0xF) as usize;
        let (bank, oe) = (crm & 1, crm & 4 != 0);
        let read = |bus: &mut B, bank: usize| match crm & !1 {
            8 => bus.gpio_read_in(bank),
            _ => bus.gpio_read(oe, bank),
        };
        let known = match hw0 & 0xFFF0 {
            // MCR, MRC: opc1 in hw0[7:5], CRn in hw0[3:0], opc2 in hw1[7:5]
            _ if hw0 >> 8 == 0xEE && hw1 & 0x10 != 0 => {
                let op = (hw0 >> 5) & 0x7;
                let is_mrc = hw0 & 0x10 != 0;
                if hw0 & 0xF != 0 || (hw1 >> 5) & 0x7 != 0 {
                    false
                } else if is_mrc {
                    if op == 0 && matches!(crm, 0 | 1 | 4 | 5 | 8 | 9) {
                        self.regs.r[rt] = read(bus, bank);
                    }
                    op == 0 && matches!(crm, 0 | 1 | 4 | 5 | 8 | 9)
                } else {
                    let value = self.regs.r[rt];
                    match op {
                        0..=3 if matches!(crm, 0 | 1 | 4 | 5) => {
                            bus.gpio_write(oe, bank, GpioOp::from(op), value);
                            true
                        }
                        5..=7 if matches!(crm, 0 | 4) => {
                            gpio_write_pin(bus, oe, value, GpioOp::from(op));
                            true
                        }
                        _ => false,
                    }
                }
            }
            // MCRR: opc1 in hw1[7:4], Rt2 in hw0[3:0]
            0xEC40 if matches!(crm, 0 | 4) => {
                let op = (hw1 >> 4) & 0xF;
                let (a, b) = (self.regs.r[rt], self.regs.r[(hw0 & 0xF) as usize]);
                match op {
                    0..=3 => {
                        bus.gpio_write(oe, 0, GpioOp::from(op), a);
                        bus.gpio_write(oe, 1, GpioOp::from(op), b);
                    }
                    4 => {
                        let op = if b & 1 != 0 {
                            GpioOp::Set
                        } else {
                            GpioOp::Clear
                        };
                        gpio_write_pin(bus, oe, a, op);
                    }
                    5..=7 if b & 1 != 0 => gpio_write_pin(bus, oe, a, GpioOp::from(op)),
                    5..=7 => {}
                    8..=11 if b < 2 => bus.gpio_write(oe, b as usize, GpioOp::from(op), a),
                    _ => {}
                }
                op < 12
            }
            // MRRC
            0xEC50 if matches!(crm, 0 | 4 | 8) && (hw1 >> 4) & 0xF == 0 => {
                self.regs.r[rt] = read(bus, 0);
                self.regs.r[(hw0 & 0xF) as usize] = read(bus, 1);
                true
            }
            _ => false,
        };
        if !known {
            self.pending_fault = Some(Fault::UsageFault);
        }
        1
    }

    /// CP7 (RCP): Redundancy coprocessor. Dispatches MCR/MRC (0xEE/0xFE)
    /// and MCRR/MRRC (0xEC/0xFC) encoding families.
    fn cp7_rcp<B: CoreBus>(&mut self, hw0: u16, hw1: u16, bus: &mut B) -> u32 {
        let hw0_high = (hw0 >> 8) & 0xFF;
        match hw0_high {
            0xEE | 0xFE => self.cp7_mcr_mrc_family(hw0, hw1, bus),
            0xEC | 0xFC => self.cp7_mcrr_mrrc_family(hw0, hw1, bus),
            _ => 1, // Not a recognized CP7 encoding
        }
    }

    /// CP7 MCR/MRC/CDP family dispatch (Phase 7 Stage E).
    ///
    /// Discriminates on bit 4 of hw1 (1 = MCR/MRC, 0 = CDP), L bit of hw0
    /// (0 = to-coproc / MCR, 1 = from-coproc / MRC), and then (opc1, opc2)
    /// to reach the specific RCP instruction. Encoding table at the test
    /// module's top — all patterns marked "bootrom" are verified against
    /// `roms/rp2350/arm-bootrom.dis`.
    ///
    /// On assertion failure: `self.pending_fault = Some(Fault::Nmi)`.
    /// The existing `step()`/`deliver_fault` path turns that into an NMI
    /// exception (`enter_exception(2, bus)`).
    fn cp7_mcr_mrc_family<B: CoreBus>(&mut self, hw0: u16, hw1: u16, _bus: &mut B) -> u32 {
        let is_cdp = hw1 & (1 << 4) == 0;
        if is_cdp {
            return self.cp7_cdp(hw0, hw1);
        }
        let is_mrc = (hw0 >> 4) & 1 != 0; // L bit
        let opc1 = ((hw0 >> 5) & 0x7) as u8;
        let crn = (hw0 & 0xF) as u8;
        let opc2 = ((hw1 >> 5) & 0x7) as u8;
        let rt = ((hw1 >> 12) & 0xF) as usize;
        let crm = (hw1 & 0xF) as u8;
        let core = self.core_id as usize;

        if is_mrc {
            match (opc1, opc2) {
                (0, 1) => {
                    // rcp_canary_get Rt, imm — returns salt ^ 0xDEADBEEF.
                    // The immediate (CRn<<4)|CRm is a "tag" for SDK
                    // bookkeeping; we ignore it (bootrom pairs get/check
                    // with the same tag and relies only on consistency).
                    self.regs.r[rt] = self.atomics.rcp_salt_load(core) ^ 0xDEAD_BEEF;
                }
                (1, 0) if rt == 15 => {
                    // rcp_canary_status pc: write NZCV to APSR.
                    // N = salt_valid[core]; Z=0, C=0, V=0.
                    let n = if self.atomics.rcp_salt_is_valid(core) {
                        1u32 << 31
                    } else {
                        0
                    };
                    self.regs.xpsr = (self.regs.xpsr & 0x0FFF_FFFF) | n;
                }
                (1, 0) => {
                    // rcp_canary_status Rt
                    let valid = self.atomics.rcp_salt_is_valid(core);
                    self.regs.r[rt] = if valid { RCP_TRUE } else { RCP_FALSE };
                }
                // rcp_random_byte Rt: a byte of the salt, not a PRNG
                (2, 0) if rt != 15 => {
                    self.regs.r[rt] = self.atomics.rcp_salt_load(core) >> 8 & 0xFF;
                }
                _ => {} // unrecognized MRC: silent NOP
            }
            return 1;
        }

        // MCR path — assertions (may raise Fault::Nmi).
        match (opc1, opc2) {
            (0, 1) => {
                // rcp_canary_check Rt, imm — assert Rt == salt ^ 0xDEADBEEF.
                //
                // Salt-invalid divergence from silicon (HLD §8.4 skip list):
                // when `rcp_salt_valid[core] == false`, both sides of the
                // comparison compute `0 ^ 0xDEADBEEF` and the check passes.
                // Real silicon raises NMI on any canary op while salt is
                // unseeded. We preserve the divergence so the bootrom can
                // execute its own salt-seeding path — which contains
                // canary_get/check pairs that would otherwise trip before
                // the salt is written — and continue to boot through.
                let expected = self.atomics.rcp_salt_load(core) ^ 0xDEAD_BEEF;
                if self.regs.r[rt] != expected {
                    self.pending_fault = Some(Fault::Nmi);
                }
            }
            (1, 0) => {
                // rcp_bvalid Rt
                self.rcp_assert(rcp_bvalid(self.regs.r[rt]));
            }
            // rcp_btrue Rt
            (2, 0) => self.rcp_assert(self.regs.r[rt] == RCP_TRUE),
            // rcp_bfalse Rt
            (3, 1) => self.rcp_assert(self.regs.r[rt] == RCP_FALSE),
            (4, 0) => {
                // rcp_count_init imm — set the redundancy counter to imm.
                self.atomics
                    .rcp_count_set(core, ((crn as u32) << 4) | (crm as u32));
            }
            (5, 1) => {
                // rcp_count_check imm — assert counter == imm, then increment.
                let expected = ((crn as u32) << 4) | (crm as u32);
                if self.atomics.rcp_count_check(core, expected).is_err() {
                    self.pending_fault = Some(Fault::Nmi);
                }
            }
            _ => {
                // Unrecognized MCR encoding — silent NOP (HLD §8.4).
                // Notably `rcp_ifgte` (opc1=6, opc2=0) and `rcp_iflte`
                // (opc1=6, opc2=1) are *NOT implemented — silent NOP*; no
                // caller has materialized in the bootrom disassembly and we
                // refuse to speculate the encoding.
            }
        }
        1
    }

    /// CP7 CDP / CDP2 dispatch. One mnemonic currently handled:
    ///   - `rcp_panic` (opc1=0, opc2=1): unconditional NMI.
    ///
    /// Other CDP encodings — notably the speculative `rcp_switch`
    /// (opc1=0, opc2=2) — are *NOT implemented — silent NOP*. They do not
    /// appear in the bootrom disassembly; per HLD §8.4 we refuse to commit
    /// to an encoding until a real caller demands it.
    fn cp7_cdp(&mut self, hw0: u16, hw1: u16) -> u32 {
        let opc1 = ((hw0 >> 4) & 0xF) as u8;
        let opc2 = ((hw1 >> 5) & 0x7) as u8;
        // unrecognized CDP: silent NOP (HLD §8.4)
        if (opc1, opc2) == (0, 1) {
            // rcp_panic — unconditional NMI (bootrom encoding 0xEE00_0720).
            self.pending_fault = Some(Fault::Nmi);
        }
        1
    }

    /// An RCP assertion that does not hold is an NMI.
    fn rcp_assert(&mut self, holds: bool) {
        if !holds {
            self.pending_fault = Some(Fault::Nmi);
        }
    }

    fn cp7_mcrr_mrrc_family<B: CoreBus>(&mut self, hw0: u16, hw1: u16, _bus: &mut B) -> u32 {
        let l_bit = (hw0 >> 4) & 1;
        if l_bit != 0 {
            return 1; // MRRC2 from CP7: not used by bootrom
        }

        // MCRR2 dispatch: discriminator is opc1 in hw1[7:4]; CRm in hw1[3:0].
        // Rt in hw1[15:12], Rt2 in hw0[3:0].
        let opc1 = ((hw1 >> 4) & 0xF) as u8;
        let crm = (hw1 & 0xF) as u8;
        let rt = ((hw1 >> 12) & 0xF) as usize;
        let rt2 = (hw0 & 0xF) as usize;

        let (a, b) = (self.regs.r[rt], self.regs.r[rt2]);
        match opc1 {
            // rcp_b2valid, rcp_b2and, rcp_b2or
            0 => self.rcp_assert(rcp_bvalid(a) && rcp_bvalid(b)),
            1 => self.rcp_assert(a == RCP_TRUE && b == RCP_TRUE),
            2 => {
                self.rcp_assert(rcp_bvalid(a) && rcp_bvalid(b) && (a == RCP_TRUE || b == RCP_TRUE))
            }
            // rcp_bxorvalid, rcp_bxortrue, rcp_bxorfalse: value, mask
            3 => self.rcp_assert(rcp_bvalid(a ^ b)),
            4 => self.rcp_assert(a ^ b == RCP_TRUE),
            5 => self.rcp_assert(a ^ b == RCP_FALSE),
            // rcp_ivalid: value, parity
            6 => self.rcp_assert(a ^ b == 0x9600_9600),
            // rcp_iequal
            7 => self.rcp_assert(a == b),
            8 => {
                match crm {
                    0 => {
                        // rcp_salt_core0
                        self.atomics.rcp_salt_set(0, self.regs.r[rt]);
                    }
                    1 => {
                        // rcp_salt_core1
                        self.atomics.rcp_salt_set(1, self.regs.r[rt]);
                    }
                    _ => {} // unrecognized salt CRm: silent NOP
                }
            }
            _ => {
                // No such RCP instruction.
            }
        }
        1
    }
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::Ordering;

    use crate::bus::Bus;
    use crate::core::CortexM33;
    use crate::core::Fault;

    /// Encode MCR: ARM Rt -> CPn  (hw0[4]=0 means MCR)
    /// hw0 = `1110 1110 opc1[3] L CRn[4]`
    /// hw1 = `Rt[4] coproc[4] opc2[3] 1 CRm[4]`
    fn encode_mcr(coproc: u8, rt: u8, crm: u8) -> (u16, u16) {
        encode_mcr_full(coproc, 0, 0, rt, 0, crm)
    }

    /// Encode MRC: CPn -> ARM Rt  (hw0[4]=1 means MRC)
    fn encode_mrc(coproc: u8, rt: u8, crm: u8) -> (u16, u16) {
        encode_mrc_full(coproc, 0, 0, rt, 0, crm)
    }

    /// Full MCR encoder (opc1, CRn, Rt, op2, CRm).
    fn encode_mcr_full(coproc: u8, opc1: u8, crn: u8, rt: u8, op2: u8, crm: u8) -> (u16, u16) {
        let hw0: u16 = 0xEE00
            | ((opc1 as u16 & 0x7) << 5)
            // L bit = 0 for MCR
            | (crn as u16 & 0xF);
        let hw1: u16 = ((rt as u16) << 12)
            | ((coproc as u16) << 8)
            | ((op2 as u16 & 0x7) << 5)
            | 0x10
            | (crm as u16 & 0xF);
        (hw0, hw1)
    }

    /// Full MRC encoder.
    fn encode_mrc_full(coproc: u8, opc1: u8, crn: u8, rt: u8, op2: u8, crm: u8) -> (u16, u16) {
        let hw0: u16 = 0xEE00
            | ((opc1 as u16 & 0x7) << 5)
            | 0x10 // L bit = 1 for MRC
            | (crn as u16 & 0xF);
        let hw1: u16 = ((rt as u16) << 12)
            | ((coproc as u16) << 8)
            | ((op2 as u16 & 0x7) << 5)
            | 0x10
            | (crm as u16 & 0xF);
        (hw0, hw1)
    }

    /// Set CPACR to enable a given coprocessor (full access = 0b11).
    /// Phase 0b.1 Commit B: per-core PPB (including CPACR) lives on
    /// `CortexM33.ppb`, so the helper targets a CPU rather than the Bus.
    fn enable_cp(cpu: &mut CortexM33, coproc: u8) {
        cpu.ppb.cpacr |= 0x3 << (coproc as u32 * 2);
    }

    #[test]
    fn test_cp7_rcp_salt_roundtrip() {
        // Phase 3 Stage 2: share atomics so rcp_canary_get reads the
        // bus-side salt.
        let atomics = std::sync::Arc::new(crate::threaded::CoreAtomics::default());
        let mut cpu = CortexM33::new(0, std::sync::Arc::clone(&atomics));
        let mut bus = Bus::with_atomics(atomics);
        enable_cp(&mut cpu, 7);

        // Poke salt directly via atomics (Phase 3 Stage 1 migration).
        bus.atomics.rcp_salt_set(0, 42);

        // rcp_canary_get Rt=1, imm=0 — Phase 7 Stage E encoding
        // (MRC2 cp7, opc1=0, opc2=1, CRn=0, CRm=0).
        let (hw0, hw1) = encode_mrc2_full(7, 0, 0, 1, 1, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);

        assert_eq!(cpu.regs.r[1], 42 ^ 0xDEAD_BEEF);
    }

    #[test]
    fn test_cpacr_blocks_disabled_cp() {
        let mut cpu = CortexM33::for_test(0);
        let mut bus = Bus::default();
        // CPACR defaults to 0 — all coprocessors disabled

        let (hw0, hw1) = encode_mrc(7, 0, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);

        assert!(matches!(cpu.pending_fault, Some(Fault::UsageFault)));
    }

    #[test]
    fn test_cpacr_allows_enabled_cp() {
        let mut cpu = CortexM33::for_test(0);
        let mut bus = Bus::default();
        enable_cp(&mut cpu, 7);

        // MCR with CP7 enabled — should not fault (MCR is a silent NOP now)
        cpu.regs.r[0] = 42;
        let (hw0, hw1) = encode_mcr(7, 0, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);

        assert!(cpu.pending_fault.is_none());
    }

    // ---- CP0 GPIOC tests (Phase 7 Stage C) ----

    /// `mcr p0, #op, r1, c0, cR`
    fn gpioc_mcr(op: u16, reg: u16) -> (u16, u16) {
        (0xEE00 | op << 5, 0x1010 | reg)
    }

    /// `mcrr p0, #op, r1, r2, cR`
    fn gpioc_mcrr(op: u16, reg: u16) -> (u16, u16) {
        (0xEC42, 0x1000 | op << 4 | reg)
    }

    struct Gpioc {
        cpu: CortexM33,
        bus: Bus,
    }

    impl Gpioc {
        fn new() -> Self {
            let mut cpu = CortexM33::for_test(0);
            enable_cp(&mut cpu, 0);
            Self {
                cpu,
                bus: Bus::default(),
            }
        }

        fn run(&mut self, (hw0, hw1): (u16, u16), r1: u32, r2: u32) -> (u32, u32) {
            (self.cpu.regs.r[1], self.cpu.regs.r[2]) = (r1, r2);
            assert_eq!(self.cpu.thumb32_coprocessor(hw0, hw1, &mut self.bus), 1);
            (self.cpu.regs.r[1], self.cpu.regs.r[2])
        }

        /// GPIO_OUT, GPIO_HI_OUT, GPIO_OE, GPIO_HI_OE as the SIO has them.
        fn sio(&mut self) -> [u32; 4] {
            [0x10, 0x14, 0x30, 0x34].map(|r| self.bus.read32(0xD000_0000 + r, 0))
        }
    }

    #[test]
    fn gpioc_encodings_are_the_assembler_s() {
        // mcrr p0, #4, r3, r2, c0, as in a firmware's gpio_put
        assert_eq!(gpioc_mcrr(4, 0), (0xEC42, 0x1040));
        // mcr p0, #0, r1, c0, c4
        assert_eq!(gpioc_mcr(0, 4), (0xEE00, 0x1014));
    }

    #[test]
    fn gpioc_whole_registers() {
        for (reg, at) in [(0, 0), (1, 1), (4, 2), (5, 3)] {
            let mut g = Gpioc::new();
            g.run(gpioc_mcr(0, reg), 0xFF00, 0);
            assert_eq!(g.sio()[at], 0xFF00, "put");
            g.run(gpioc_mcr(1, reg), 0x0FF0, 0);
            assert_eq!(g.sio()[at], 0xF0F0, "xor");
            g.run(gpioc_mcr(2, reg), 0x000F, 0);
            assert_eq!(g.sio()[at], 0xF0FF, "set");
            g.run(gpioc_mcr(3, reg), 0xF000, 0);
            assert_eq!(g.sio()[at], 0x00FF, "clear");
            assert_eq!(g.sio().iter().filter(|&&r| r != 0).count(), 1);
            let (hw0, hw1) = gpioc_mcr(0, reg);
            assert_eq!(g.run((hw0 | 0x10, hw1), 0, 0).0, 0x00FF, "get");
        }
    }

    #[test]
    fn gpioc_both_banks() {
        let mut g = Gpioc::new();
        g.run(gpioc_mcrr(0, 0), 0x8000_0001, 0x8001);
        g.run(gpioc_mcrr(2, 4), 3, 5);
        assert_eq!(g.sio(), [0x8000_0001, 0x8001, 3, 5]);
        assert_eq!(g.run((0xEC52, 0x1000), 0, 0), (0x8000_0001, 0x8001));
        assert_eq!(g.run((0xEC52, 0x1004), 0, 0), (3, 5));
        // One bank by its number
        g.run(gpioc_mcrr(9, 0), 0x3, 1);
        assert_eq!(g.sio(), [0x8000_0001, 0x8002, 3, 5]);
    }

    #[test]
    fn gpioc_single_pins() {
        let mut g = Gpioc::new();
        for pin in [0, 5, 31, 32, 47] {
            g.run(gpioc_mcrr(4, 4), pin, 1);
            g.run(gpioc_mcr(6, 0), pin, 0);
        }
        assert_eq!(g.sio(), [0x8000_0021, 0x8001, 0x8000_0021, 0x8001]);
        g.run(gpioc_mcrr(4, 0), 5, 0);
        g.run(gpioc_mcr(7, 0), 47, 0);
        g.run(gpioc_mcr(5, 0), 0, 0);
        assert_eq!(g.sio()[..2], [0x8000_0000, 1]);
        // With a condition
        g.run(gpioc_mcrr(6, 0), 1, 0);
        g.run(gpioc_mcrr(6, 0), 2, 1);
        g.run(gpioc_mcrr(7, 0), 31, 1);
        g.run(gpioc_mcrr(5, 0), 32, 1);
        assert_eq!(g.sio()[..2], [4, 0]);
    }

    #[test]
    fn gpioc_inputs() {
        let mut g = Gpioc::new();
        g.bus.gpio_in.store(0x8000_0040, Ordering::Relaxed);
        g.bus.gpio_in_hi.store(0x20, Ordering::Relaxed);
        assert_eq!(g.run((0xEE10, 0x1018), 0, 0).0, 0x8000_0040);
        assert_eq!(g.run((0xEE10, 0x1019), 0, 0).0 & 0xFFFF, 0x20);
        let (lo, hi) = g.run((0xEC52, 0x1008), 0, 0);
        assert_eq!((lo, hi & 0xFFFF), (0x8000_0040, 0x20));
    }

    #[test]
    fn gpioc_unknown_instructions_fault() {
        // op 4 of MCR, OE with a CRn, a write to IN
        for (hw0, hw1) in [gpioc_mcr(4, 0), (0xEE01, 0x1014), gpioc_mcr(0, 8)] {
            let mut g = Gpioc::new();
            g.run((hw0, hw1), 1, 1);
            assert!(matches!(g.cpu.pending_fault, Some(Fault::UsageFault)));
            assert_eq!(g.sio(), [0; 4]);
        }
    }

    #[test]
    fn test_cp0_cpacr_disabled_faults() {
        let mut g = Gpioc::new();
        g.cpu.ppb.cpacr = 0;
        let (hw0, hw1) = gpioc_mcr(0, 0);
        g.cpu.thumb32_coprocessor(hw0, hw1, &mut g.bus);
        assert!(matches!(g.cpu.pending_fault, Some(Fault::UsageFault)));
    }

    // ============================================================
    // Phase 7 Stage E — CP7 RCP assertions (NMI on mismatch)
    // ============================================================
    //
    // Encoding lookup table — derived from the RP2350 ARM bootrom disassembly
    // (`roms/rp2350/arm-bootrom.dis`) wherever a real instance was observed, and
    // chosen for internal consistency for the few mnemonics the bootrom does
    // not exercise (rcp_ifgte, rcp_iflte, rcp_switch).
    //
    // | Mnemonic           | Form  | opc1 | opc2 | CRn          | CRm          | Notes |
    // |--------------------|-------|------|------|--------------|--------------|-------|
    // | rcp_canary_get     | MRC2  | 0    | 1    | imm[7:4]     | imm[3:0]     | bootrom |
    // | rcp_canary_check   | MCR2  | 0    | 1    | imm[7:4]     | imm[3:0]     | bootrom |
    // | rcp_canary_status  | MRC2  | 1    | 0    | 0            | 0            | bootrom (Rt=15) |
    // | rcp_bvalid         | MCR2  | 1    | 0    | 0            | 0            | bootrom |
    // | rcp_btrue          | MCR2  | 2    | 0    | 0            | 0            | bootrom |
    // | rcp_bfalse         | MCR2  | 3    | 1    | 0            | 0            | bootrom |
    // | rcp_count_init     | MCR2  | 4    | 0    | imm[7:4]     | imm[3:0]     | bootrom (`count_set`) |
    // | rcp_count_check    | MCR2  | 5    | 1    | imm[7:4]     | imm[3:0]     | bootrom |
    // | rcp_ifgte          | MCR2  | 6    | 0    | 0            | 0            | *NOT implemented — silent NOP* |
    // | rcp_iflte          | MCR2  | 6    | 1    | 0            | 0            | *NOT implemented — silent NOP* |
    // | rcp_panic          | CDP   | 0    | 1    | 0            | 0            | bootrom |
    // | rcp_switch         | CDP   | 0    | 2    | 0            | 0            | *NOT implemented — silent NOP* |
    // | rcp_iequal         | MCRR2 | 7    | —    | (Rt2 in hw0) | 0            | bootrom |
    // | rcp_salt_core0/1   | MCRR2 | 8    | —    | (Rt2 in hw0) | 0/1          | bootrom (existing) |

    /// MCR2 encoder (L=0). hw0 prefix 0xFE.. distinguishes from MCR (0xEE..).
    /// hw0 = `1111_1110_opc1[3]_L_CRn[4]`; hw1 = `Rt[4]_coproc[4]_opc2[3]_1_CRm[4]`.
    fn encode_mcr2_full(coproc: u8, opc1: u8, crn: u8, rt: u8, op2: u8, crm: u8) -> (u16, u16) {
        let hw0: u16 = 0xFE00 | ((opc1 as u16 & 0x7) << 5) | (crn as u16 & 0xF);
        let hw1: u16 = ((rt as u16) << 12)
            | ((coproc as u16) << 8)
            | ((op2 as u16 & 0x7) << 5)
            | 0x10
            | (crm as u16 & 0xF);
        (hw0, hw1)
    }

    /// MRC2 encoder (L=1).
    fn encode_mrc2_full(coproc: u8, opc1: u8, crn: u8, rt: u8, op2: u8, crm: u8) -> (u16, u16) {
        let hw0: u16 = 0xFE00 | ((opc1 as u16 & 0x7) << 5) | 0x10 | (crn as u16 & 0xF);
        let hw1: u16 = ((rt as u16) << 12)
            | ((coproc as u16) << 8)
            | ((op2 as u16 & 0x7) << 5)
            | 0x10
            | (crm as u16 & 0xF);
        (hw0, hw1)
    }

    /// MCRR2 encoder. hw0 = `1111_1100_0100_Rt2[4]`;
    /// hw1 = `Rt[4]_coproc[4]_opc1[4]_CRm[4]`.
    fn encode_mcrr2(coproc: u8, opc1: u8, rt2: u8, rt: u8, crm: u8) -> (u16, u16) {
        let hw0: u16 = 0xFC40 | (rt2 as u16 & 0xF);
        let hw1: u16 = ((rt as u16) << 12)
            | ((coproc as u16) << 8)
            | ((opc1 as u16 & 0xF) << 4)
            | (crm as u16 & 0xF);
        (hw0, hw1)
    }

    /// CDP2 encoder. hw0 = `1111_1110_opc1[4]_CRn[4]`;
    /// hw1 = `CRd[4]_coproc[4]_opc2[3]_0_CRm[4]`.
    fn encode_cdp2(coproc: u8, opc1: u8, crn: u8, crd: u8, op2: u8, crm: u8) -> (u16, u16) {
        let hw0: u16 = 0xFE00 | ((opc1 as u16 & 0xF) << 4) | (crn as u16 & 0xF);
        let hw1: u16 = ((crd as u16) << 12)
            | ((coproc as u16) << 8)
            | ((op2 as u16 & 0x7) << 5)
            | (crm as u16 & 0xF); // bit 4 = 0 → CDP
        (hw0, hw1)
    }

    /// CDP (non-2 variant). hw0 prefix 0xEE..
    fn encode_cdp(coproc: u8, opc1: u8, crn: u8, crd: u8, op2: u8, crm: u8) -> (u16, u16) {
        let hw0: u16 = 0xEE00 | ((opc1 as u16 & 0xF) << 4) | (crn as u16 & 0xF);
        let hw1: u16 = ((crd as u16) << 12)
            | ((coproc as u16) << 8)
            | ((op2 as u16 & 0x7) << 5)
            | (crm as u16 & 0xF);
        (hw0, hw1)
    }

    fn split_imm8(imm: u8) -> (u8, u8) {
        ((imm >> 4) & 0xF, imm & 0xF)
    }

    /// Convenience: prepare a CPU + Bus with CP7 enabled, salt set, salt valid.
    fn rcp_setup() -> (CortexM33, Bus) {
        // Phase 3 Stage 2: share atomics so coprocessor reads via
        // `self.atomics` see the test's bus-side salt/counter setup.
        let atomics = std::sync::Arc::new(crate::threaded::CoreAtomics::default());
        let mut cpu = CortexM33::new(0, std::sync::Arc::clone(&atomics));
        let bus = Bus::with_atomics(atomics);
        enable_cp(&mut cpu, 7);
        bus.atomics.rcp_salt_set(0, 0x1234_5678);
        (cpu, bus)
    }

    // ---------- rcp_canary_check (MCR2 form) ----------

    #[test]
    fn test_rcp_canary_check_pass() {
        let (mut cpu, mut bus) = rcp_setup();
        cpu.regs.r[2] = 0x1234_5678 ^ 0xDEAD_BEEF;
        let (crn, crm) = split_imm8(0x6c);
        let (hw0, hw1) = encode_mcr2_full(7, 0, crn, 2, 1, crm);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(
            cpu.pending_fault.is_none(),
            "matching canary must not raise fault"
        );
    }

    #[test]
    fn test_rcp_canary_check_fail_raises_nmi() {
        let (mut cpu, mut bus) = rcp_setup();
        cpu.regs.r[2] = 0xBADD_CAFE; // not equal to salt^0xDEADBEEF
        let (crn, crm) = split_imm8(0x6c);
        let (hw0, hw1) = encode_mcr2_full(7, 0, crn, 2, 1, crm);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(matches!(cpu.pending_fault, Some(Fault::Nmi)));
    }

    // ---------- rcp_btrue / rcp_bfalse ----------

    #[test]
    fn test_rcp_btrue_pass() {
        let (mut cpu, mut bus) = rcp_setup();
        cpu.regs.r[0] = 0xA500_A500;
        let (hw0, hw1) = encode_mcr2_full(7, 2, 0, 0, 0, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(cpu.pending_fault.is_none());
    }

    #[test]
    fn test_rcp_btrue_fail_raises_nmi() {
        let (mut cpu, mut bus) = rcp_setup();
        cpu.regs.r[0] = 0x00C3_00C3;
        let (hw0, hw1) = encode_mcr2_full(7, 2, 0, 0, 0, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(matches!(cpu.pending_fault, Some(Fault::Nmi)));
    }

    #[test]
    fn test_rcp_bfalse_pass() {
        let (mut cpu, mut bus) = rcp_setup();
        cpu.regs.r[3] = 0x00C3_00C3;
        let (hw0, hw1) = encode_mcr2_full(7, 3, 0, 3, 1, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(cpu.pending_fault.is_none());
    }

    #[test]
    fn test_rcp_bfalse_fail_raises_nmi() {
        let (mut cpu, mut bus) = rcp_setup();
        cpu.regs.r[3] = 0xA500_A500;
        let (hw0, hw1) = encode_mcr2_full(7, 3, 0, 3, 1, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(matches!(cpu.pending_fault, Some(Fault::Nmi)));
    }

    // ---------- rcp_bvalid ----------

    #[test]
    fn test_rcp_bvalid_pass_false() {
        let (mut cpu, mut bus) = rcp_setup();
        cpu.regs.r[5] = 0x00C3_00C3;
        let (hw0, hw1) = encode_mcr2_full(7, 1, 0, 5, 0, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(cpu.pending_fault.is_none());
    }

    #[test]
    fn test_rcp_bvalid_pass_true() {
        let (mut cpu, mut bus) = rcp_setup();
        cpu.regs.r[5] = 0xA500_A500;
        let (hw0, hw1) = encode_mcr2_full(7, 1, 0, 5, 0, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(cpu.pending_fault.is_none());
    }

    #[test]
    fn test_rcp_bvalid_fail_raises_nmi() {
        let (mut cpu, mut bus) = rcp_setup();
        cpu.regs.r[5] = 1;
        let (hw0, hw1) = encode_mcr2_full(7, 1, 0, 5, 0, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(matches!(cpu.pending_fault, Some(Fault::Nmi)));
    }

    // ---------- rcp_count_init / rcp_count_check ----------

    #[test]
    fn test_rcp_count_init_then_check_pass() {
        let (mut cpu, mut bus) = rcp_setup();
        // count_init 0xc0
        let (crn, crm) = split_imm8(0xc0);
        let (hw0, hw1) = encode_mcr2_full(7, 4, crn, 0, 0, crm);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert_eq!(bus.atomics.rcp_count_load(0), 0xc0);
        assert!(cpu.pending_fault.is_none());

        // count_check 0xc0 -> pass, increments to 0xc1
        let (hw0, hw1) = encode_mcr2_full(7, 5, crn, 0, 1, crm);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(cpu.pending_fault.is_none());
        assert_eq!(bus.atomics.rcp_count_load(0), 0xc1);

        // count_check 0xc1 -> pass, increments to 0xc2
        let (crn, crm) = split_imm8(0xc1);
        let (hw0, hw1) = encode_mcr2_full(7, 5, crn, 0, 1, crm);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(cpu.pending_fault.is_none());
        assert_eq!(bus.atomics.rcp_count_load(0), 0xc2);
    }

    #[test]
    fn test_rcp_count_check_fail_raises_nmi() {
        let (mut cpu, mut bus) = rcp_setup();
        let (crn, crm) = split_imm8(0x40);
        let (hw0, hw1) = encode_mcr2_full(7, 4, crn, 0, 0, crm);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(cpu.pending_fault.is_none());

        // count_check 0x99 — wrong, must NMI
        let (crn, crm) = split_imm8(0x99);
        let (hw0, hw1) = encode_mcr2_full(7, 5, crn, 0, 1, crm);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(matches!(cpu.pending_fault, Some(Fault::Nmi)));
    }

    // ---------- rcp_panic (CDP form) ----------

    #[test]
    fn test_rcp_panic_raises_nmi() {
        let (mut cpu, mut bus) = rcp_setup();
        // CDP cp7, opc1=0, opc2=1, all others zero — the bootrom encoding
        // (verified: 0xEE00_0720).
        let (hw0, hw1) = encode_cdp(7, 0, 0, 0, 1, 0);
        assert_eq!(
            (hw0, hw1),
            (0xEE00, 0x0720),
            "encoding must match bootrom rcp_panic"
        );
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(matches!(cpu.pending_fault, Some(Fault::Nmi)));
    }

    // ---------- rcp_iequal (MCRR2 form) ----------

    #[test]
    fn test_rcp_iequal_pass() {
        let (mut cpu, mut bus) = rcp_setup();
        cpu.regs.r[2] = 0xCAFE_BABE;
        cpu.regs.r[3] = 0xCAFE_BABE;
        let (hw0, hw1) = encode_mcrr2(7, 7, 3, 2, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(cpu.pending_fault.is_none());
    }

    #[test]
    fn test_rcp_iequal_fail_raises_nmi() {
        let (mut cpu, mut bus) = rcp_setup();
        cpu.regs.r[2] = 0xCAFE_BABE;
        cpu.regs.r[3] = 0xDEAD_BEEF;
        let (hw0, hw1) = encode_mcrr2(7, 7, 3, 2, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(matches!(cpu.pending_fault, Some(Fault::Nmi)));
    }

    // ---------- The other MCRR2 assertions, as pico-sdk's hardware/rcp.h has them ----------

    #[test]
    fn test_rcp_assertions_on_two_values() {
        const T: u32 = 0xA500_A500;
        const F: u32 = 0x00C3_00C3;
        const M: u32 = 0x1234_5678;
        // (name, opc1, CRm, holds, does not)
        type Pairs = &'static [(u32, u32)];
        let cases: [(&str, u8, u8, Pairs, Pairs); 7] = [
            ("b2valid", 0, 8, &[(T, F), (F, F)], &[(T, 1), (0, F)]),
            ("b2and", 1, 0, &[(T, T)], &[(T, F), (F, F)]),
            ("b2or", 2, 0, &[(T, F), (F, T), (T, T)], &[(F, F), (T, 0)]),
            ("bxorvalid", 3, 8, &[(T ^ M, M), (F ^ M, M)], &[(M, M)]),
            ("bxortrue", 4, 0, &[(T ^ M, M)], &[(F ^ M, M)]),
            ("bxorfalse", 5, 8, &[(F ^ M, M)], &[(T ^ M, M)]),
            ("ivalid", 6, 8, &[(M, M ^ 0x9600_9600)], &[(M, M)]),
        ];
        for (name, opc1, crm, holds, not) in cases {
            for (pairs, fault) in [(holds, false), (not, true)] {
                for (a, b) in pairs {
                    let (mut cpu, mut bus) = rcp_setup();
                    cpu.regs.r[2] = *a;
                    cpu.regs.r[3] = *b;
                    let (hw0, hw1) = encode_mcrr2(7, opc1, 3, 2, crm);
                    cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
                    assert_eq!(cpu.pending_fault.is_some(), fault, "{name} {a:08x} {b:08x}");
                }
            }
        }
    }

    // ---------- Unimplemented encodings: silent NOP (HLD §8.4) ----------

    /// Lock in the "no speculative encodings" policy (HLD §2, CLAUDE.md
    /// "don't predict the future"): `rcp_ifgte`, `rcp_iflte`, and
    /// `rcp_switch` do NOT appear in the bootrom disassembly and have no
    /// real callers. They must silent-NOP — no fault raised, no state
    /// change — so that if a real caller ever materializes the failure is
    /// loud and points at this test rather than at mysteriously-passing
    /// speculative semantics.
    #[test]
    fn test_rcp_unimplemented_ops_silent_nop() {
        // Canonical set of encodings we explicitly chose NOT to implement.
        // If a real caller ever shows up, delete the relevant entry here
        // and implement the op against a verified encoding.
        let cases: &[(&str, (u16, u16))] = &[
            // rcp_ifgte — previously opc1=6, opc2=0 MCR2.
            (
                "rcp_ifgte (MCR2 opc1=6 opc2=0)",
                encode_mcr2_full(7, 6, 0, 1, 0, 2),
            ),
            // rcp_iflte — previously opc1=6, opc2=1 MCR2.
            (
                "rcp_iflte (MCR2 opc1=6 opc2=1)",
                encode_mcr2_full(7, 6, 0, 1, 1, 2),
            ),
            // rcp_switch — previously opc1=0, opc2=2 CDP (and CDP2).
            (
                "rcp_switch (CDP  opc1=0 opc2=2)",
                encode_cdp(7, 0, 0, 0, 2, 0),
            ),
            (
                "rcp_switch (CDP2 opc1=0 opc2=2)",
                encode_cdp2(7, 0, 0, 0, 2, 0),
            ),
        ];

        for (label, (hw0, hw1)) in cases {
            let (mut cpu, mut bus) = rcp_setup();
            // Pre-load registers with values that the *old* speculative
            // semantics would treat as a FAIL (NMI) — so that if the code
            // ever regresses to the old behavior, this test flips loudly.
            //   ifgte: R1 < R2 would have been a FAIL.
            //   iflte: R1 > R2 would have been a FAIL.
            //   switch: R0 != R1 would have been a FAIL.
            cpu.regs.r[0] = 0x42;
            cpu.regs.r[1] = 10;
            cpu.regs.r[2] = 50;
            let r_before = cpu.regs.r;
            cpu.thumb32_coprocessor(*hw0, *hw1, &mut bus);
            assert!(
                cpu.pending_fault.is_none(),
                "{label}: must not raise any fault (silent NOP expected)"
            );
            assert_eq!(
                cpu.regs.r, r_before,
                "{label}: register file must not change"
            );
        }
    }

    // ---------- Sanity: existing canary_get / status / salt path still works ----------

    #[test]
    fn test_rcp_canary_status_n_flag_when_salt_valid() {
        let (mut cpu, mut bus) = rcp_setup();
        let (hw0, hw1) = encode_mrc2_full(7, 1, 0, 15, 0, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(cpu.regs.flag_n(), "N flag must be set when salt is valid");
    }

    #[test]
    fn test_rcp_canary_status_n_flag_clear_when_salt_invalid() {
        let mut cpu = CortexM33::for_test(0);
        let mut bus = Bus::default();
        enable_cp(&mut cpu, 7);
        // salt_valid defaults false
        let (hw0, hw1) = encode_mrc2_full(7, 1, 0, 15, 0, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(
            !cpu.regs.flag_n(),
            "N flag must be clear when salt is invalid"
        );
    }

    /// Encodings observed in the bootrom must round-trip through our encoder
    /// so future encoder changes can't silently lose dispatch.
    #[test]
    fn test_rcp_bootrom_encoding_lockin() {
        // Pairs derived from `roms/rp2350/arm-bootrom.dis`.
        // (encoded hw0, encoded hw1, expected fault outcome with appropriate setup)
        let cases: &[(u16, u16, &str)] = &[
            (0xFE16, 0x373C, "rcp_canary_get r3, 0x6C"),
            (0xFE06, 0x273C, "rcp_canary_check r2, 0x6C"),
            (0xFE30, 0xF710, "rcp_canary_status pc"),
            (0xFE40, 0x0710, "rcp_btrue r0"),
            (0xFE60, 0x4730, "rcp_bfalse r4"),
            (0xFE20, 0xC710, "rcp_bvalid r12"),
            (0xFE84, 0x0718, "rcp_count_init 0x48"),
            (0xFEA4, 0x0738, "rcp_count_check 0x48"),
            (0xEE00, 0x0720, "rcp_panic"),
            (0xFC43, 0x2770, "rcp_iequal r2, r3"),
        ];
        // Just assert the encoder helpers reproduce them.
        let (h0, h1) = encode_mrc2_full(7, 0, 6, 3, 1, 0xC);
        assert_eq!((h0, h1), (cases[0].0, cases[0].1), "{}", cases[0].2);
        let (h0, h1) = encode_mcr2_full(7, 0, 6, 2, 1, 0xC);
        assert_eq!((h0, h1), (cases[1].0, cases[1].1), "{}", cases[1].2);
        let (h0, h1) = encode_mrc2_full(7, 1, 0, 15, 0, 0);
        assert_eq!((h0, h1), (cases[2].0, cases[2].1), "{}", cases[2].2);
        let (h0, h1) = encode_mcr2_full(7, 2, 0, 0, 0, 0);
        assert_eq!((h0, h1), (cases[3].0, cases[3].1), "{}", cases[3].2);
        let (h0, h1) = encode_mcr2_full(7, 3, 0, 4, 1, 0);
        assert_eq!((h0, h1), (cases[4].0, cases[4].1), "{}", cases[4].2);
        let (h0, h1) = encode_mcr2_full(7, 1, 0, 12, 0, 0);
        assert_eq!((h0, h1), (cases[5].0, cases[5].1), "{}", cases[5].2);
        let (h0, h1) = encode_mcr2_full(7, 4, 4, 0, 0, 8);
        assert_eq!((h0, h1), (cases[6].0, cases[6].1), "{}", cases[6].2);
        let (h0, h1) = encode_mcr2_full(7, 5, 4, 0, 1, 8);
        assert_eq!((h0, h1), (cases[7].0, cases[7].1), "{}", cases[7].2);
        let (h0, h1) = encode_cdp(7, 0, 0, 0, 1, 0);
        assert_eq!((h0, h1), (cases[8].0, cases[8].1), "{}", cases[8].2);
        let (h0, h1) = encode_mcrr2(7, 7, 3, 2, 0);
        assert_eq!((h0, h1), (cases[9].0, cases[9].1), "{}", cases[9].2);
    }

    /// Bootrom-style flow: set salt, canary_get into a register, then later
    /// canary_check with that same register — must always pass. Locks in the
    /// "consistent get/check pair regardless of salt value" property the
    /// bootrom relies on.
    #[test]
    fn test_rcp_canary_get_check_roundtrip_with_zero_salt() {
        let mut cpu = CortexM33::for_test(0);
        let mut bus = Bus::default();
        enable_cp(&mut cpu, 7);
        // salt is 0, salt_valid is false — bootrom early state.

        // canary_get r3, 0x6C
        let (crn, crm) = split_imm8(0x6c);
        let (hw0, hw1) = encode_mrc2_full(7, 0, crn, 3, 1, crm);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        // Stash through r2 (mimic bootrom push/pop).
        cpu.regs.r[2] = cpu.regs.r[3];

        // canary_check r2, 0x6C
        let (hw0, hw1) = encode_mcr2_full(7, 0, crn, 2, 1, crm);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(
            cpu.pending_fault.is_none(),
            "get/check pair must roundtrip even with zero salt"
        );
    }

    /// CDP2 `rcp_panic` via 0xFE00 prefix — same bit pattern but with the
    /// "2" prefix. Treated identically.
    #[test]
    fn test_rcp_panic_cdp2_form_also_nmis() {
        let (mut cpu, mut bus) = rcp_setup();
        let (hw0, hw1) = encode_cdp2(7, 0, 0, 0, 1, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(matches!(cpu.pending_fault, Some(Fault::Nmi)));
    }

    /// Unrecognized CP7 encodings remain silent NOPs (per HLD §8.4 — not all
    /// future encodings need to be enumerated; bootrom doesn't use them).
    #[test]
    fn test_rcp_unrecognized_mcr2_silent_nop() {
        let (mut cpu, mut bus) = rcp_setup();
        // opc1=7, opc2=7 — not assigned by us.
        let (hw0, hw1) = encode_mcr2_full(7, 7, 0, 0, 7, 0);
        cpu.thumb32_coprocessor(hw0, hw1, &mut bus);
        assert!(
            cpu.pending_fault.is_none(),
            "unknown CP7 encoding must be silent NOP"
        );
    }
}
