//! Shared PMU gates and suspend masks. linux: exynos-pmu-if.c, exynos-pm.c.
use crate::regs::{
    CL0_NONCPU_INT_EN, CL0_NONCPU_OUT, CL1_NONCPU_INT_EN, CL1_NONCPU_OUT, CNT_EN_WDT, NWDTRESET,
    RST_STAT,
};
use crate::{
    Call, Error, Fault, Gate, Invalid, Monitor, Result,
    regs::{EINT_WAKEUP_MASK, PMU_CPU_IN, WAKEUP_INT_EN, WAKEUP_STAT},
    wire,
};
use hw::{Mmio, Reg};
use watchdog::{Route, Router};

/// PMU configuration from firmware.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Noncontiguous CPU offsets.
    pub cpus: [u16; 8],
    /// Normal wake interrupt enables.
    pub enables: [u32; 2],
}
/// Three banks of active-low wake requests.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WakeMask(pub [u32; 3]);
impl WakeMask {
    /// All external interrupts masked.
    pub const MASKED: Self = Self([u32::MAX; 3]);
    /// Allow or suppress one EINT. Custom-alive interrupts are outside
    /// these mask words and are rejected.
    pub fn enable(&mut self, line: u8, on: bool) -> Result<()> {
        let (idx, mask) = wire::wake(line).ok_or(Error::Invalid(Invalid::Wake(line)))?;
        if on {
            self.0[idx] &= !mask;
        } else {
            self.0[idx] |= mask;
        }
        Ok(())
    }
}
/// Both status words, for the platform wake dispatcher.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WakeStatus(pub [u32; 2]);
impl WakeStatus {
    /// System interrupt causes, preserving the hardware bit positions.
    /// EINT/FAR are resolved by pinctrl. VGPIO2PMU_EINT is internal to the PMU.
    pub const fn system(self) -> [u32; 2] {
        [self.0[0] & !0x30, self.0[1] & !(1 << 18)]
    }

    /// AoC A3 mailbox wake on Zuma Pro. The service ID is in SHARED_SR0.
    pub const fn aoca3(self) -> bool {
        self.0[1] & (1 << 5) != 0
    }

    /// AoC F1 mailbox wake on Zuma Pro.
    pub const fn aocf1(self) -> bool {
        self.0[1] & (1 << 6) != 0
    }

    /// RTC alarm.
    pub const fn rtc(self) -> bool {
        self.0[0] & 1 != 0
    }
    /// ALIVE or FAR_ALIVE asserted.
    pub const fn external(self) -> bool {
        self.0[0] & 0x30 != 0
    }
}
#[derive(Debug, Clone, Copy)]
struct Vote {
    count: u16,
    inherited: bool,
    pending: bool,
}
/// One PMU owner and its monitor conduit.
pub struct Controller<M, F> {
    regs: M,
    firmware: F,
    cfg: Config,
    gates: [Vote; 8],
}
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

impl<M: Mmio, F: Monitor> Controller<M, F> {
    /// Bind the read window and firmware service.
    pub const fn new(regs: M, firmware: F, cfg: Config) -> Self {
        Self {
            regs,
            firmware,
            cfg,
            gates: [Vote {
                count: 0,
                inherited: false,
                pending: false,
            }; 8],
        }
    }
    /// Return the monitor after quiescing devices and releasing votes.
    pub fn into_monitor(self) -> F {
        self.firmware
    }
    fn apply(&mut self, op: Call) -> Result<()> {
        op.submit(&mut self.firmware)
    }
    /// Read a CPU's local power inputs.
    pub fn cpu_on(&self, cpu: u8) -> Result<bool> {
        let off = self
            .cfg
            .cpus
            .get(usize::from(cpu))
            .copied()
            .filter(|v| *v <= 0x600 && *v % 128 == 0)
            .ok_or(Error::Invalid(Invalid::Cpu(cpu)))?;
        Ok(read(&self.regs, PMU_CPU_IN.at(usize::from(off), 1))? & 0xfffe != 0)
    }
    /// Observe the current gate.
    pub fn enabled(&self, gate: Gate) -> Result<bool> {
        let (reg, bit) = gate.field();
        Ok(read(&self.regs, reg)? & (1 << bit) != 0)
    }
    fn drive(&mut self, gate: Gate, on: bool) -> Result<()> {
        // If the conduit fails it may already have changed the word.
        // Keep the original lease count until the mapping confirms it.
        self.gates[gate as usize].pending = true;
        self.apply(gate.request(on))?;
        if self.enabled(gate)? != on {
            return Err(Fault::Readback(gate.field().0.offset).into());
        }
        self.gates[gate as usize].pending = false;
        Ok(())
    }
    /// Restore the last confirmed state after a failed transition. A
    /// failed first acquisition owns no vote. A failed last release still
    /// owns one. Use this to abandon a failed operation or simply retry it.
    pub fn recover_gate(&mut self, gate: Gate) -> Result<()> {
        let v = self.gates[gate as usize];
        if v.pending {
            if self.enabled(gate)? == (v.count != 0) {
                self.gates[gate as usize].pending = false;
            } else {
                self.drive(gate, v.count != 0)?;
            }
        }
        Ok(())
    }
    /// True when a monitor write is awaiting recovery or retry.
    pub fn gate_pending(&self, gate: Gate) -> bool {
        self.gates[gate as usize].pending
    }
    /// Enable a gate on first use. Remember whether firmware had
    /// already enabled it, so the last release restores that state.
    pub fn acquire(&mut self, gate: Gate) -> Result<()> {
        let mut vote = self.gates[gate as usize];
        if vote.count == 0 {
            // A previous, unconfirmed first enable cannot be inherited.
            let on = self.enabled(gate)?;
            vote.inherited = on && !vote.pending;
            if !on {
                self.drive(gate, true)?;
            }
        } else if vote.pending {
            self.recover_gate(gate)?;
        }
        vote.pending = false;
        vote.count = vote
            .count
            .checked_add(1)
            .ok_or(Error::Invalid(Invalid::Vote))?;
        self.gates[gate as usize] = vote;
        Ok(())
    }
    /// Drop one user. A rejected or unconfirmed write leaves the vote held.
    pub fn release(&mut self, gate: Gate) -> Result<()> {
        let vote = self.gates[gate as usize];
        let remaining = vote
            .count
            .checked_sub(1)
            .ok_or(Error::Invalid(Invalid::Vote))?;
        if remaining == 0 && !vote.inherited {
            self.drive(gate, false)?;
        }
        self.gates[gate as usize].count = remaining;
        Ok(())
    }
    /// Program the external wake mask, clear both status banks and
    /// program the wake enables. Abort suspend on any firmware error.
    pub fn prepare(&mut self, mask: WakeMask) -> Result<()> {
        self.external_wake(mask)?;
        self.interrupt_wake(self.cfg.enables)
    }
    fn external_wake(&mut self, mask: WakeMask) -> Result<()> {
        for (i, bits) in mask.0.into_iter().enumerate() {
            self.apply(Call::write(EINT_WAKEUP_MASK.at(i, 4), bits))?;
        }
        let latched = self.wake_mask()?;
        for (i, bits) in mask.0.into_iter().enumerate() {
            // Verify ALIVE 0..49 and FAR_ALIVE 50..57 as well as any
            // additional requested sources. Unwired bits can read as zero.
            let check = [u32::MAX, 0x03ff_ffff, 0][i] | !bits;
            if (bits ^ latched.0[i]) & check != 0 {
                return Err(Fault::Readback(EINT_WAKEUP_MASK.at(i, 4).offset).into());
            }
        }
        Ok(())
    }
    fn interrupt_wake(&mut self, enables: [u32; 2]) -> Result<()> {
        for (i, v) in enables.into_iter().enumerate() {
            self.apply(Call::write(WAKEUP_STAT.at(i, 32), 0))?;
            self.apply(Call::write(WAKEUP_INT_EN.at(i, 32), v))?;
        }
        // Status may already have relatched, only the enables are stable.
        let observed: [u32; 2] = core::array::from_fn(|i| self.regs.read(WAKEUP_INT_EN.at(i, 32)));
        read(&self.regs, WAKEUP_STAT)?;
        for (i, v) in enables.into_iter().enumerate() {
            if observed[i] != v {
                return Err(Fault::Readback(WAKEUP_INT_EN.at(i, 32).offset).into());
            }
        }
        Ok(())
    }
    /// Read the effective masks before dispatching latched external
    /// interrupts. Firmware may have changed them during sleep.
    pub fn wake_mask(&self) -> Result<WakeMask> {
        let mask = core::array::from_fn(|i| self.regs.read(EINT_WAKEUP_MASK.at(i, 4)));
        // A fully masked word is valid. WAKEUP_STAT has reserved bits.
        read(&self.regs, WAKEUP_STAT)?;
        Ok(WakeMask(mask))
    }

    /// Sample both status banks after wake.
    pub fn wake_status(&self) -> Result<WakeStatus> {
        Ok(WakeStatus([
            read(&self.regs, WAKEUP_STAT)?,
            read(&self.regs, WAKEUP_STAT.at(1, 32))?,
        ]))
    }
}

/// linux: exynos-cpupm.c set_wakeup_mask, exynos-pm.c exynos_set_wakeupmask.
/// System idle arms PMU sources before the external masks. Suspend
/// uses the opposite order and the normal enable words.
impl<M: Mmio, F: Monitor> cpuidle::exynos::Wake for Controller<M, F> {
    type Error = Error;
    type Mask = WakeMask;
    type Event = WakeStatus;
    fn arm(&mut self, mask: WakeMask, route: cpuidle::exynos::Route) -> Result<()> {
        match route {
            cpuidle::exynos::Route::Suspend => self.prepare(mask),
            cpuidle::exynos::Route::Sicd(enables) => {
                self.interrupt_wake(enables)?;
                self.external_wake(mask)
            }
        }
    }
    fn wake_reason(&self) -> Result<WakeStatus> {
        self.wake_status()
    }
}
/// NONCPU_OUT and NONCPU_INT_EN. linux: s3c2410_wdt.c,
/// drv_data_zuma_cl0 and drv_data_zuma_cl1.
fn watchdog_regs(bank: u8) -> Result<(Reg<u32>, Reg<u32>)> {
    match bank {
        0 => Ok((CL0_NONCPU_OUT, CL0_NONCPU_INT_EN)),
        1 => Ok((CL1_NONCPU_OUT, CL1_NONCPU_INT_EN)),
        _ => Err(Invalid::Watchdog(bank).into()),
    }
}
impl<M: Mmio, F: Monitor> Router for Controller<M, F> {
    type Error = Error;
    fn reset_cause(&self, bank: u8) -> Result<bool> {
        watchdog_regs(bank)?;
        Ok(read(&self.regs, RST_STAT)? & (1 << bank) != 0)
    }
    fn route(&self, bank: u8) -> Result<Route> {
        let (out, int) = watchdog_regs(bank)?;
        Ok(Route {
            count: read(&self.regs, out)? & (1 << CNT_EN_WDT) != 0,
            reset: read(&self.regs, int)? & (1 << NWDTRESET) != 0,
        })
    }
    fn set_route(&mut self, bank: u8, route: Route) -> Result<()> {
        let old = self.route(bank)?;
        let (out, int) = watchdog_regs(bank)?;
        if old.reset && !route.reset {
            self.apply(Call::bit(int, NWDTRESET, false))?;
        }
        if old.count != route.count {
            self.apply(Call::bit(out, CNT_EN_WDT, route.count))?;
        }
        if !old.reset && route.reset {
            self.apply(Call::bit(int, NWDTRESET, true))?;
        }
        if self.route(bank)? != route {
            return Err(Fault::Routing(bank).into());
        }
        Ok(())
    }
}

/// The upper windows contain hardware aliases. Only accept addresses
/// in the normal bank and form the alias inside the driver.
fn check_alive(reg: Reg<u32>) -> Result<()> {
    if syscon::contains(0x4000, reg) {
        Ok(())
    } else {
        Err(Invalid::Offset(reg.offset).into())
    }
}
impl<M: Mmio, F: Monitor> syscon::Syscon for Controller<M, F> {
    type Error = Error;
    fn read(&self, reg: Reg<u32>) -> Result<u32> {
        check_alive(reg)?;
        Ok(self.regs.read(reg))
    }
    fn write(&mut self, reg: Reg<u32>, value: u32) -> Result<()> {
        check_alive(reg)?;
        self.apply(Call::write(reg, value))
    }
    fn update(&mut self, reg: Reg<u32>, mut mask: u32, value: u32) -> Result<()> {
        check_alive(reg)?;
        // linux: exynos_pmu_update, one alias operation per masked bit.
        while mask != 0 {
            let bit = mask.trailing_zeros() as u8;
            self.apply(Call::bit(reg, bit, value & (1 << bit) != 0))?;
            mask &= mask - 1;
        }
        Ok(())
    }
}
