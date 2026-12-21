//! QUSB2 v2 power, trim, wake and charger sequences.
use crate::{Error, Fault, Invalid, Line, Result, Trim, Unsupported, Wait, Write, regs as r};
use core::time::Duration;
use hw::{
    Bound, Diag, Fence, Hal, Mmio, Reg, Sleep,
    lifecycle::{Votes, enter},
    time::{ms, us},
    wait,
};

/// QUSB2 external votes, requested in dependency order and released in
/// reverse. `true` means enable or assert. A callback returns `true` once
/// the requested level has taken effect and `false` if it stayed unchanged.
/// Reconcile an interrupted call in the requested direction on the
/// next attempt. Avoid duplicate votes on reference-counted providers.
/// Supply voltage/load votes include the matching enable, and release
/// only this consumer's vote. Absent optional clocks are successful no-ops.
/// linux: `qusb_phy_enable_power`, `qusb_phy_enable_clocks`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resource {
    /// Digital supply, levels supplied by the platform.
    Vdd,
    /// 1.8 V analogue supply, 30 mA load.
    Vdda18,
    /// 3.075–3.200 V analogue supply, 30 mA load.
    Vdda33,
    /// 1.2 V reference generator, 30 mA load.
    Refgen,
    /// Reference source.
    RefClkSrc,
    /// Optional differential reference, 19.2 MHz.
    RefClk,
    /// Optional configuration AHB clock.
    CfgAhb,
    /// Active-high PHY reset.
    PhyReset,
}
const RESOURCES: [Resource; 7] = [
    Resource::Vdd,
    Resource::Vdda18,
    Resource::Vdda33,
    Resource::Refgen,
    Resource::RefClkSrc,
    Resource::RefClk,
    Resource::CfgAhb,
];
const RAILS: usize = 4;
const ON: usize = RESOURCES.len();

/// Reset, PLL and charger timings.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// PHY reset hold.
    pub reset: Duration,
    /// Minimum settling after the last calibration write.
    pub settle: Duration,
    /// Additional time allowed to observe core ready.
    pub ready: Bound,
    /// PLL reset on a missed lock at resume.
    pub pll_reset: Duration,
    /// Lock confirmation after PLL reset.
    pub lock: Bound,
    /// Gap between TEST1 auto-resume writes.
    pub auto_resume: Duration,
    /// D+ drive time.
    pub pulse: Duration,
    /// Recovery after D+ drive.
    pub recovery: Duration,
}

impl Timeouts {
    /// Lower ends of Linux's sleep ranges. Linux only samples ready
    /// once. The resume path also verifies lock after a PLL reset.
    pub const LINUX: Self = Self {
        reset: us(100),
        settle: us(150),
        ready: Bound::new(Duration::ZERO, Duration::ZERO),
        pll_reset: us(10),
        lock: Bound::new(us(150), us(10)),
        auto_resume: us(10),
        pulse: ms(200),
        recovery: ms(20),
    };
}

/// Borrowed per-PHY tuning supplied by the embedder.
#[derive(Debug, Clone, Copy)]
pub struct Config<'a> {
    /// Common program. May be empty for preprogrammed silicon.
    pub init: &'a [Write],
    /// A dedicated host program also enables the host TUNE1 and debug overrides.
    pub host_init: Option<&'a [Write]>,
    /// Last-word overrides for TUNE1 through TUNE5. Zero is a valid override.
    pub tunes: [Option<u8>; 5],
    /// Apply the bandgap bypass correction when the strap is set.
    pub override_bias: bool,
    /// Explicit BIAS_CTRL_2 setting, applied last.
    pub bias: Option<u8>,
    /// Time bounds.
    pub timeouts: Timeouts,
}

impl<'a> Config<'a> {
    /// No overrides and the vendor timings.
    pub const fn new(init: &'a [Write]) -> Self {
        Self {
            init,
            host_init: None,
            tunes: [None; 5],
            override_bias: false,
            bias: None,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Sideband state at the point of handoff. The provider can use an
/// NVMEM service or map the three words independently of this driver.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Inputs {
    /// `efuse_addr` HSTX trim, if fused.
    pub trim: Option<Trim>,
    /// `refgen_north_bg_reg_addr.BANDGAP_BYPASS`, bit 0.
    pub bandgap_bypass: bool,
    /// Nonzero `eud_enable_reg`. Never reset or retune an EUD-owned PHY.
    pub eud_enabled: bool,
}

/// Requested UTMI role.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Role {
    /// Peripheral.
    Device,
    /// Host.
    Host,
}

/// Lifecycle states.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed with no I/O.
    Attached,
    /// Holding regulator votes for firmware's debugger.
    Debugger,
    /// A resource or reset sequence in progress.
    Reset,
    /// Rails kept up for external charger detection.
    Dpdm,
    /// Waiting for the PLL or changing the clock state.
    Configured,
    /// Clocked and ready.
    Running(Role),
    /// D+/D− wake armed and functional clocks gated.
    Suspended(Role),
    /// Votes released.
    Stopped,
    /// A sequence failed. Stop before restarting.
    Failed,
}
hw::staged! { State {
    Attached => Attached, Debugger => Handoff, Reset => Reset, Dpdm => Configured,
    Configured => Configured, Running => Running, Suspended => Stopped, Stopped => Stopped, Failed => Failed,
} }

/// Exclusive owner of the UTMI lifecycle and its resource votes.
pub struct Controller<'a, M> {
    mmio: M,
    cfg: Config<'a>,
    state: State,
    votes: Votes,
    touched: bool,
}

impl<'a, M: Mmio> Controller<'a, M> {
    /// Validate both programs now so a malformed program cannot be
    /// discovered partway through a reset.
    pub fn new(mmio: M, cfg: Config<'a>) -> Result<Self> {
        for write in cfg.init.iter().chain(cfg.host_init.unwrap_or(&[])) {
            if !write.valid() {
                return Err(Invalid::Register(write.reg.offset).into());
            }
        }
        Ok(Self {
            mmio,
            cfg,
            state: State::Attached,
            votes: Votes::new(),
            touched: false,
        })
    }

    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }

    /// Return the caller's window. Stop before taking the window away.
    pub fn into_inner(self) -> M {
        self.mmio
    }

    /// Snapshot of PLL readiness. Only read with functional clocks enabled.
    #[inline]
    pub fn ready(&self) -> Result<bool> {
        if !matches!(self.state, State::Running(_)) {
            return Err(Invalid::State.into());
        }
        let value = self.mmio.read(r::PLL_COMMON_STATUS_ONE);
        if value.raw() == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(value.is_set(r::PllStatus::CORE_READY_STATUS))
    }

    #[inline]
    fn read(&self, reg: Reg<u32>) -> Result<u32> {
        let value = self.mmio.read(reg);
        if value == u32::MAX {
            Err(Error::Gone)
        } else {
            Ok(value)
        }
    }

    // linux: msm_usb_write_readback. Comparing only the changed bits
    // avoids treating unrelated asynchronous changes as a failed write.
    fn update(&self, reg: Reg<u32>, mask: u32, wanted: u32) -> Result<()> {
        let value = (self.read(reg)? & !mask) | wanted;
        self.mmio.write(reg, value);
        self.verify(reg, mask, wanted)
    }

    fn verify(&self, reg: Reg<u32>, mask: u32, wanted: u32) -> Result<()> {
        let got = self.read(reg)? & mask;
        if got != wanted {
            return Err(Fault::Readback {
                offset: reg.offset,
                wanted,
                got,
            }
            .into());
        }
        Ok(())
    }

    async fn vote(
        &mut self,
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        resource: Resource,
        enable: bool,
    ) -> Result<()> {
        if !self
            .votes
            .set(resource as u8, enable, async || set(resource, enable).await)
            .await
        {
            return Err(Fault::Resource { resource, enable }.into());
        }
        Ok(())
    }

    // Confirm the entire required prefix before any register access.
    // An interrupted disable can have already gated the clock.
    async fn power(
        &mut self,
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        target: usize,
    ) -> Result<()> {
        for &resource in &RESOURCES[..target] {
            self.vote(set, resource, true).await?;
        }
        for &resource in RESOURCES[target..].iter().rev() {
            self.vote(set, resource, false).await?;
        }
        Ok(())
    }

    /// linux: `qusb_phy_reset`.
    async fn reset(
        &mut self,
        h: &(impl Sleep + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        self.vote(set, Resource::PhyReset, true).await?;
        wait::delay(h, self.cfg.timeouts.reset).await;
        self.vote(set, Resource::PhyReset, false).await
    }

    async fn release(
        &mut self,
        h: &(impl Sleep + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        let reset = self.votes.status(Resource::PhyReset as u8);
        if self.touched {
            self.power(set, ON).await?;
            if reset == Some(false) {
                self.mmio.write(r::INTR_CTRL, 0);
            }
        }
        if self.touched || reset != Some(false) {
            // An interrupted pulse may have just started. Repeat the
            // minimum hold before deassertion, even in a retry.
            self.reset(h, set).await?;
            self.touched = false;
        }
        self.power(set, 0).await
    }

    async fn finish(
        &mut self,
        h: &(impl Diag + Sleep + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        result: Result<()>,
        success: State,
    ) -> Result<()> {
        if result.is_err() {
            // linux: qusb_phy_enable_power unwinds previous enables while
            // returning the original failure. Preserve failed votes for stop.
            if result == Err(Error::Gone) {
                self.touched = false;
            }
            hw::ignore(h, Wait::Release, self.release(h, set).await);
            enter(h, &mut self.state, State::Failed);
        } else {
            enter(h, &mut self.state, success);
        }
        result
    }

    /// Hold rails across a live debugger handoff without touching the port.
    /// Drop these votes with `stop` once the debugger has released the PHY.
    /// linux: `qusb_phy_probe`.
    pub async fn keep_eud(
        &mut self,
        h: &(impl Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Reset);
        let result = self.power(set, RAILS).await;
        if result.is_err() {
            // linux: qusb_phy_enable_power. Never reset an EUD-owned port.
            hw::ignore(h, Wait::Release, self.power(set, 0).await);
            enter(h, &mut self.state, State::Failed);
        } else {
            enter(h, &mut self.state, State::Debugger);
        }
        result
    }

    /// Acquire the DPDM supply for a charger detector. `start` may take
    /// over this vote without cycling the rails. `stop` releases it.
    /// linux: `qusb_phy_dpdm_regulator_enable`.
    pub async fn enable_dpdm(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        inputs: Inputs,
    ) -> Result<()> {
        if inputs.eud_enabled {
            return Err(Unsupported::Debugger.into());
        }
        if self.state == State::Dpdm {
            return Ok(());
        }
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Reset);
        let result = async {
            self.power(set, RAILS).await?;
            self.reset(h, set).await
        }
        .await;
        self.finish(h, set, result, State::Dpdm).await
    }

    /// Cold start. linux: `qusb_phy_init`, `qusb_phy_host_init`.
    pub async fn start(
        &mut self,
        h: &(impl Hal + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        role: Role,
        inputs: Inputs,
    ) -> Result<()> {
        if inputs.eud_enabled {
            return Err(Unsupported::Debugger.into());
        }
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Dpdm | State::Debugger
        ) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Reset);
        let result = async {
            self.power(set, ON).await?;
            self.reset(h, set).await?;
            self.touched = true;
            self.program(h, role, inputs)?;
            enter(h, &mut self.state, State::Configured);
            wait::delay(h, self.cfg.timeouts.settle).await;
            wait::bit(
                h,
                Wait::Ready,
                &self.mmio,
                r::PLL_COMMON_STATUS_ONE,
                r::PllStatus::CORE_READY_STATUS,
                true,
                self.cfg.timeouts.ready,
            )
            .await?;
            Ok(())
        }
        .await;
        self.finish(h, set, result, State::Running(role)).await
    }

    fn program(&self, h: &(impl hw::Barrier + ?Sized), role: Role, inputs: Inputs) -> Result<()> {
        let host = self.cfg.host_init.filter(|_| role == Role::Host);
        if host.is_none() {
            self.update(r::PWR_CTRL1, r::PWR_CTRL1_POWR_DOWN, r::PWR_CTRL1_POWR_DOWN)?;
        }
        for w in host.unwrap_or(self.cfg.init) {
            self.mmio.write(w.reg, w.value);
        }
        if host.is_some() || inputs.trim.is_some() {
            let old = self.read(r::PORT_TUNE1)? as u8;
            let tune = inputs.trim.map_or(old, |trim| trim.apply(old));
            let extra = if host.is_some() { 0x80 } else { 0 };
            self.mmio.write(r::PORT_TUNE1, u32::from(tune) | extra);
        }
        if host.is_some() {
            self.mmio.write(r::DEBUG_CTRL1, 0x09);
        }
        for (index, tune) in self.cfg.tunes.iter().enumerate() {
            if let Some(tune) = tune {
                self.mmio
                    .write(r::PORT_TUNE1.at(index, 4), u32::from(*tune));
            }
        }
        if self.cfg.override_bias && inputs.bandgap_bypass {
            self.mmio.write(r::BIAS_CTRL_2, 0x28);
        }
        if let Some(bias) = self.cfg.bias {
            self.mmio.write(r::BIAS_CTRL_2, u32::from(bias));
        }
        h.fence(Fence::DmaWrite);
        // A host program normally releases POWR_DOWN itself. Confirm the
        // final level even when the program left it asserted.
        if host.is_none() || self.read(r::PWR_CTRL1)? & r::PWR_CTRL1_POWR_DOWN != 0 {
            self.update(r::PWR_CTRL1, r::PWR_CTRL1_POWR_DOWN, 0)?;
        }
        h.fence(Fence::DmaWrite);
        Ok(())
    }

    /// Bus suspend. The D+/D− levels provided by the controller are
    /// sampled before clocks stop. linux: `qusb_phy_set_suspend`.
    pub async fn suspend(
        &mut self,
        h: &(impl Hal + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        line: Line,
    ) -> Result<()> {
        let State::Running(role) = self.state else {
            return Err(Invalid::State.into());
        };
        enter(h, &mut self.state, State::Configured);
        self.mmio.write(r::INTR_CTRL, 0);
        self.mmio.write(r::INTR_CTRL, line.wake_mask());
        if line != Line::Idle {
            self.mmio.write(r::TEST1, 0x91);
            wait::delay(h, self.cfg.timeouts.auto_resume).await;
            self.mmio.write(r::TEST1, 0x90);
        }
        h.fence(Fence::DmaWrite);
        let result = async {
            self.verify(r::INTR_CTRL, r::WAKE_MASK, line.wake_mask())?;
            self.power(set, RAILS).await
        }
        .await;
        self.finish(h, set, result, State::Suspended(role)).await
    }

    /// Bus resume. Recover an unlocked PLL by pulsing the override.
    /// linux: `qusb_phy_set_suspend`.
    pub async fn resume(
        &mut self,
        h: &(impl Hal + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        let State::Suspended(role) = self.state else {
            return Err(Invalid::State.into());
        };
        enter(h, &mut self.state, State::Configured);
        let result = async {
            self.power(set, ON).await?;
            self.mmio.write(r::INTR_CTRL, 0);
            self.verify(r::INTR_CTRL, r::WAKE_MASK, 0)?;
            self.mmio
                .write(r::DEBUG_CTRL2, r::DEBUG_CTRL2_MUX_PLL_LOCK_STATUS);
            let status = self.mmio.read(r::STAT5);
            if status.raw() == u32::MAX {
                return Err(Error::Gone);
            }
            if !status.is_set(r::PllLock::VSTATUS_PLL_LOCK_STATUS) {
                self.mmio.write(
                    r::PLL_CORE_INPUT_OVERRIDE,
                    r::CORE_PLL_EN_FROM_RESET | r::CORE_RESET | r::CORE_RESET_MUX,
                );
                wait::delay(h, self.cfg.timeouts.pll_reset).await;
                self.mmio
                    .write(r::PLL_CORE_INPUT_OVERRIDE, r::CORE_PLL_EN_FROM_RESET);
                h.fence(Fence::DmaWrite);
                wait::bit(
                    h,
                    Wait::Lock,
                    &self.mmio,
                    r::STAT5,
                    r::PllLock::VSTATUS_PLL_LOCK_STATUS,
                    true,
                    self.cfg.timeouts.lock,
                )
                .await?;
            }
            Ok(())
        }
        .await;
        self.finish(h, set, result, State::Running(role)).await
    }

    /// Drive D+ for external charger detection and restore the previous
    /// power votes. linux: `usb_phy_drive_dp_pulse`.
    pub async fn drive_dp_pulse(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        inputs: Inputs,
    ) -> Result<()> {
        if inputs.eud_enabled {
            return Err(Unsupported::Debugger.into());
        }
        if !matches!(self.state, State::Attached | State::Stopped | State::Dpdm) {
            return Err(Invalid::State.into());
        }
        let target = if self.state == State::Dpdm { RAILS } else { 0 };
        let next = if self.state == State::Dpdm {
            State::Dpdm
        } else {
            State::Stopped
        };
        enter(h, &mut self.state, State::Reset);
        let result = async {
            self.power(set, ON).await?;
            self.touched = true;
            self.update(r::PWR_CTRL1, r::PWR_CTRL1_POWR_DOWN, 0)?;
            self.update(r::DEBUG_CTRL4, r::FORCED_UTMI_DPPULLDOWN, 0)?;
            self.update(
                r::DEBUG_CTRL4,
                r::FORCED_UTMI_DMPULLDOWN,
                r::FORCED_UTMI_DMPULLDOWN,
            )?;
            self.update(r::DEBUG_CTRL3, r::DP_DRIVE, r::DP_DRIVE)?;
            self.update(r::PWR_CTRL1, r::CLAMP_N_EN, r::CLAMP_N_EN)?;
            self.update(r::INTR_CTRL, r::DPSE_INTR_HIGH_SEL, 0)?;
            self.update(r::INTR_CTRL, r::DPSE_INTR_EN, r::DPSE_INTR_EN)?;
            wait::delay(h, self.cfg.timeouts.pulse).await;
            self.update(r::INTR_CTRL, r::DPSE_INTR_HIGH_SEL | r::DPSE_INTR_EN, 0)?;
            self.update(r::DEBUG_CTRL3, r::DP_DRIVE, 0)?;
            self.update(
                r::DEBUG_CTRL4,
                r::FORCED_UTMI_DPPULLDOWN | r::FORCED_UTMI_DMPULLDOWN,
                0,
            )?;
            self.update(r::PWR_CTRL1, r::PWR_CTRL1_POWR_DOWN | r::CLAMP_N_EN, 0)?;
            wait::delay(h, self.cfg.timeouts.recovery).await;
            self.touched = false;
            self.power(set, target).await
        }
        .await;
        self.finish(h, set, result, next).await
    }

    /// Withdraw votes after removal, without any PHY MMIO. First
    /// isolate the port and synchronize all wake IRQs. Use only
    /// removal-safe callbacks and retry here after any interruption.
    pub async fn release_removed(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Failed);
        self.touched = false;
        if self.votes.status(Resource::PhyReset as u8) != Some(false) {
            wait::delay(h, self.cfg.timeouts.reset).await;
            self.vote(set, Resource::PhyReset, false).await?;
        }
        self.power(set, 0).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }

    /// Cable disconnect or final release. Safe to retry after an
    /// interrupted control future. linux: `qusb_phy_set_suspend`,
    /// `qusb_phy_shutdown`, `qusb_phy_dpdm_regulator_disable`.
    pub async fn stop(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Reset);
        let result = self.release(h, set).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        result
    }
}
