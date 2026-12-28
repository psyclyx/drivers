//! Power, reset, suspend and debugger hand-over sequences.
use crate::{
    Error, Fault, Invalid, Reference, Result, Step, Wait, Write,
    wire::{INIT, RELEASE, TUNING},
};
use core::time::Duration;
use hw::{
    Diag, Mmio, Reg, Sleep,
    lifecycle::{Votes, enter},
    time::us,
    wait,
};

/// Everything outside the PHY window, held or released by one callback.
/// Return `true` once the requested level has taken effect and `false` if
/// nothing changed. Make each request idempotent: an interrupted one is
/// repeated. Votes include the matching voltage and load.
/// linux: `msm_m31_eusb2_phy_power`, `msm_m31_eusb2_phy_clocks`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Resource {
    /// Reference generator, `vdd_refgen`.
    Refgen,
    /// Digital supply, `vdd`.
    Vdd,
    /// 1.2 V analogue supply, `vdda12`.
    Vdda12,
    /// Bit 0 of the `eud_detect_reg` word. Set, it takes the debugger out
    /// of reset. Complete the write before answering.
    EudDetect,
    /// The eUSB2 repeater. Held: powered, out of reset and initialized for
    /// the current role. Released: in reset, then unpowered.
    Repeater,
    /// Reference source, `ref_clk_src`.
    RefClkSrc,
    /// Reference gate, `ref_clk`. Without one, answer `true`.
    RefClk,
    /// PHY reset, active while held.
    PhyReset,
    /// Held: the debugger's enable word is cleared through the secure
    /// monitor. Released: it is set to 1 again.
    DebuggerOff,
}

/// linux: `msm_m31_eusb2_phy_init` order.
const ON: [Resource; 7] = [
    Resource::Refgen,
    Resource::Vdd,
    Resource::Vdda12,
    Resource::EudDetect,
    Resource::Repeater,
    Resource::RefClkSrc,
    Resource::RefClk,
];
/// linux: `msm_m31_eusb2_phy_set_suspend` disconnect order.
const OFF: [Resource; 7] = [
    Resource::RefClk,
    Resource::RefClkSrc,
    Resource::EudDetect,
    Resource::Vdda12,
    Resource::Vdd,
    Resource::Refgen,
    Resource::Repeater,
];

/// How much stays powered.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Level {
    Off,
    Suspended,
    Full,
}

impl Level {
    const fn holds(self, resource: Resource) -> bool {
        match self {
            Self::Off => false,
            Self::Full => true,
            Self::Suspended => !matches!(
                resource,
                Resource::Refgen | Resource::RefClkSrc | Resource::RefClk
            ),
        }
    }
}

/// Reset and clock timing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// PHY reset hold.
    pub reset: Duration,
    /// PLL output settling after the reference starts.
    pub clocks: Duration,
}

impl Timeouts {
    /// Lower ends of the vendor's sleep ranges.
    pub const LINUX: Self = Self {
        reset: us(100),
        clocks: us(1500),
    };
}

/// Board settings.
#[derive(Debug, Clone, Copy)]
pub struct Config<'a> {
    /// Rate of `ref_clk_src`.
    pub reference: Reference,
    /// `qcom,param-override-seq`, applied after the vendor's tuning.
    pub overrides: &'a [Write],
    /// Hardware timing.
    pub timeouts: Timeouts,
}

impl Config<'_> {
    /// Vendor tuning and timing with no board writes.
    #[must_use]
    pub const fn new(reference: Reference) -> Self {
        Self {
            reference,
            overrides: &[],
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Requested USB role.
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
    /// Powered for the debugger, which owns the PHY's registers.
    Debugger,
    /// A power or reset sequence in progress.
    Reset,
    /// Registers or clocks changing.
    Configured,
    /// Clocked and programmed.
    Running(Role),
    /// Clocks and reference generator released for bus suspend.
    Suspended(Role),
    /// Votes released.
    Stopped,
    /// A sequence failed. Stop before restarting.
    Failed,
}
hw::staged! { State {
    Attached => Attached, Debugger => Handoff, Reset => Reset, Configured => Configured,
    Running => Running, Suspended => Stopped, Stopped => Stopped, Failed => Failed,
} }

/// Exclusive owner of the PHY and its votes.
pub struct Controller<'a, M> {
    mmio: M,
    cfg: Config<'a>,
    state: State,
    votes: Votes,
}

impl<'a, M: Mmio> Controller<'a, M> {
    /// Check the board writes. No I/O.
    pub fn new(mmio: M, cfg: Config<'a>) -> Result<Self> {
        for write in cfg.overrides {
            if !write.valid() {
                return Err(Invalid::Register(write.offset).into());
            }
        }
        Ok(Self {
            mmio,
            cfg,
            state: State::Attached,
            votes: Votes::new(),
        })
    }

    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }

    /// Return the caller's window. Stop first.
    pub fn into_inner(self) -> M {
        self.mmio
    }

    fn read(&self, reg: Reg<u32>) -> Result<u32> {
        let value = self.mmio.read(reg);
        if value == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(value)
    }

    // linux: msm_m31_eusb2_write_readback, which only logs a mismatch.
    fn steps(&self, steps: &[Step]) -> Result<()> {
        for step in steps {
            self.mmio.write(step.reg, step.apply(self.read(step.reg)?));
            let got = self.read(step.reg)? & step.mask;
            if got != step.value {
                return Err(Fault::Readback {
                    offset: step.reg.offset,
                    wanted: step.value,
                    got,
                }
                .into());
            }
        }
        Ok(())
    }

    async fn vote(
        &mut self,
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        resource: Resource,
        enable: bool,
    ) -> Result<()> {
        if self
            .votes
            .set(resource as u8, enable, async || set(resource, enable).await)
            .await
        {
            Ok(())
        } else {
            Err(Fault::Resource { resource, enable }.into())
        }
    }

    /// Move every vote to `level`, waiting out the PLL if clocks start.
    async fn power(
        &mut self,
        h: &(impl Sleep + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        level: Level,
    ) -> Result<()> {
        let clocked = self.votes.status(Resource::RefClk as u8) == Some(true);
        for resource in OFF {
            if !level.holds(resource) {
                self.vote(set, resource, false).await?;
            }
        }
        for resource in ON {
            if level.holds(resource) {
                self.vote(set, resource, true).await?;
            }
        }
        if level == Level::Full && !clocked {
            wait::delay(h, self.cfg.timeouts.clocks).await;
        }
        Ok(())
    }

    /// linux: `msm_m31_eusb2_phy_reset`.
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
        // An interrupted pulse may have only just started. Hold it in full.
        if self.votes.status(Resource::PhyReset as u8) != Some(false) {
            self.reset(h, set).await?;
        }
        self.vote(set, Resource::DebuggerOff, false).await?;
        self.power(h, set, Level::Off).await
    }

    async fn finish(
        &mut self,
        h: &(impl Diag + Sleep + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        result: Result<()>,
        success: State,
    ) -> Result<()> {
        if result.is_err() {
            // Report the first failure. Votes that would not drop stay
            // recorded for `stop`.
            hw::ignore(h, Wait::Release, self.release(h, set).await);
            enter(h, &mut self.state, State::Failed);
        } else {
            enter(h, &mut self.state, success);
        }
        result
    }

    /// Power and program the PHY. `debugger` is bit 0 of the EUD enable
    /// word, sampled just before the call.
    ///
    /// A live debugger keeps the PHY in the device role: the call powers it,
    /// leaves its registers alone and ends in [`State::Debugger`]. In the
    /// host role the debugger is turned off until the disconnect.
    /// linux: `msm_m31_eusb2_phy_init`, `msm_m31_eusb2_phy_probe`.
    pub async fn start(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        role: Role,
        debugger: bool,
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Debugger
        ) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Reset);
        if debugger && role == Role::Device {
            let result = self.power(h, set, Level::Full).await;
            return self.finish(h, set, result, State::Debugger).await;
        }
        let result = async {
            if debugger {
                self.vote(set, Resource::DebuggerOff, true).await?;
            }
            self.power(h, set, Level::Full).await?;
            self.reset(h, set).await?;
            enter(h, &mut self.state, State::Configured);
            self.program()
        }
        .await;
        self.finish(h, set, result, State::Running(role)).await
    }

    fn program(&self) -> Result<()> {
        self.steps(&INIT)?;
        self.steps(&[self.cfg.reference.step()])?;
        self.steps(&TUNING)?;
        for write in self.cfg.overrides {
            self.mmio.write(Reg::new(write.offset), write.value);
        }
        self.steps(&RELEASE)
    }

    /// Release clocks and the reference generator once the bus has
    /// suspended with the cable attached or in host mode.
    /// linux: `msm_m31_eusb2_phy_set_suspend`.
    pub async fn suspend(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        let State::Running(role) = self.state else {
            return Err(Invalid::State.into());
        };
        enter(h, &mut self.state, State::Configured);
        let result = self.power(h, set, Level::Suspended).await;
        self.finish(h, set, result, State::Suspended(role)).await
    }

    /// Restore the reference generator and clocks. The registers kept their
    /// contents. linux: `msm_m31_eusb2_phy_set_suspend`.
    pub async fn resume(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        let State::Suspended(role) = self.state else {
            return Err(Invalid::State.into());
        };
        enter(h, &mut self.state, State::Configured);
        let result = self.power(h, set, Level::Full).await;
        self.finish(h, set, result, State::Running(role)).await
    }

    /// The cable is gone. Give the debugger back its enable if a host
    /// session took it. With the debugger live, by that or by `debugger`,
    /// the PHY stays powered in [`State::Debugger`]. Otherwise it stops.
    /// linux: `msm_m31_eusb2_phy_set_suspend`.
    pub async fn disconnect(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
        debugger: bool,
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Running(_) | State::Suspended(_) | State::Debugger
        ) {
            return Err(Invalid::State.into());
        }
        let returned = self.votes.status(Resource::DebuggerOff as u8) != Some(false);
        if !debugger && !returned {
            return self.stop(h, set).await;
        }
        enter(h, &mut self.state, State::Reset);
        let result = async {
            self.power(h, set, Level::Full).await?;
            self.vote(set, Resource::DebuggerOff, false).await
        }
        .await;
        self.finish(h, set, result, State::Debugger).await
    }

    /// Release every vote, whatever the state. Repeat after a failure or a
    /// dropped future. Touches no PHY register, so it also serves a PHY
    /// that has gone away. linux: `msm_m31_eusb2_phy_remove`.
    pub async fn stop(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        set: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Reset);
        let result = self.release(h, set).await;
        let state = if result.is_ok() {
            State::Stopped
        } else {
            State::Failed
        };
        enter(h, &mut self.state, state);
        result
    }
}
