//! External SMB_EN line, branch permissions and primary current budgets.
//!
//! The primary and all secondary chargers share a single worker. Bind the
//! same physical devices and transport providers again after cancellation.
//! Charge pumps use the CP output. A parallel buck uses STAT and may also
//! have an independent enable pin owned by its device provider.
//!
//! linux: smblib_select_sec_charger_locked, smblib_select_sec_charger,
//! smblib_smb_disable_override_vote_callback.
use crate::{
    Controller, Error, Fault, Invalid, Result,
    error::bus,
    io::checked,
    policy::Setting,
    regs::{
        EN_CP_CMD, EN_STAT_CMD, SMB_CFG, SMB_EN_CMD, SMB_EN_OVERRIDE, SMB_EN_OVERRIDE_VALUE,
        SMB_EN_SEL,
    },
};
use charger::{
    Load,
    pd::Contract,
    secondary::{Bus, Device, Grant, Role, Sense},
};
use hw::{Diag, Kind, Sleep, error::BusError, lifecycle::enter, wait::delay};
use spmi::Spmi;
pub(crate) mod qualify;
const COMMANDS: u8 = EN_STAT_CMD | EN_CP_CMD;
const OVERRIDE: u8 = SMB_EN_OVERRIDE | SMB_EN_OVERRIDE_VALUE;
const MASK: u8 = COMMANDS | OVERRIDE;
const fn command(role: Role) -> u8 {
    match role {
        Role::Parallel => EN_STAT_CMD,
        Role::Battery | Role::System => EN_CP_CMD,
    }
}
/// SMB_EN gate parameters. Other fields on both registers are retained.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gate {
    /// MISC_SMB_CFG.
    pub config: u8,
    /// MISC_SMB_EN_CMD.
    pub command: u8,
}
impl Gate {
    /// Software holds the line inactive.
    pub const fn inhibited(self) -> bool {
        self.command & OVERRIDE == SMB_EN_OVERRIDE
    }
    /// Hardware controls the line for only the selected output.
    /// Physical permission is read at the downstream device.
    pub const fn permits(self, role: Role) -> bool {
        let cp = self.config & SMB_EN_SEL != 0;
        cp == matches!(role, Role::Battery | Role::System) && self.command & MASK == command(role)
    }
}
/// Separate lifecycle for the branch controlled by this PMIC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No borrowed current. Read the initial gate before firmware handoff.
    Idle,
    /// Preparing switches, current limits and shunt.
    Preparing,
    /// Both controllers have confirmed the grant.
    Active,
    /// Returning the grant.
    Stopping,
    /// Bus, agreement or monitor failed. Stop before reconfiguration.
    Interrupted,
}
hw::staged! {
    State{Idle=>Stopped,Preparing=>Configured,Active=>Running,Stopping=>Configured,Interrupted=>Failed,}
}
pub(crate) struct Lease {
    state: State,
    grant: Option<Grant>,
    device: bool,
    sense: bool,
}
impl Lease {
    pub(crate) const EMPTY: Self = Self {
        state: State::Idle,
        grant: None,
        device: false,
        sense: false,
    };
}
/// Short-lived worker over the primary bus and an auxiliary transport.
/// The controller retains a cleanup obligation across worker borrows.
pub struct Link<'a, P: ?Sized, D: ?Sized, S: ?Sized, G: ?Sized> {
    controller: &'a mut Controller,
    bus: Bus<'a, P, D>,
    device: &'a mut S,
    sense: &'a mut G,
    pd: Option<(Contract, Setting)>,
    port: Option<&'a charger::pd::Port>,
}
impl Controller {
    /// Current secondary state, including interrupted updates.
    pub const fn secondary_state(&self) -> State {
        self.lease.state
    }
    /// Outstanding grant, including while stopping or after interruption.
    pub const fn grant(&self) -> Option<Grant> {
        self.lease.grant
    }
    /// Read the gate without assuming a particular firmware policy.
    pub async fn gate<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Gate> {
        let p = self.active()?.misc;
        Ok(Gate {
            config: p.byte(b, h, SMB_CFG).await.map_err(bus)?,
            command: p.byte(b, h, SMB_EN_CMD).await.map_err(bus)?,
        })
    }
    pub(crate) async fn inhibit<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        checked(b, h, self.cfg.pages.misc, SMB_EN_CMD, MASK, SMB_EN_OVERRIDE).await
    }
    /// Immediately lower the external gate on an asynchronous fault or
    /// detach. Complete device and shunt cleanup with [`Link::stop`].
    /// An independent CE line is lowered by that device's stop operation.
    pub async fn isolate<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.active()?;
        self.interrupt(h);
        self.inhibit(b, h).await
    }
    pub(crate) fn interrupt(&mut self, h: &(impl Diag + ?Sized)) {
        if self.grant().is_some() {
            enter(h, &mut self.lease.state, State::Interrupted);
        }
    }
    /// Borrow the branch for Type-C, BC1.2, QC or a DC receiver. For a
    /// PD source use [`crate::policy::Port::secondary`] while it retains
    /// the confirmed agreement. Shutdown works through either constructor.
    pub fn secondary<'a, P: ?Sized, D: ?Sized, S: ?Sized, G: ?Sized>(
        &'a mut self,
        bus: Bus<'a, P, D>,
        device: &'a mut S,
        sense: &'a mut G,
    ) -> Link<'a, P, D, S, G> {
        Link {
            controller: self,
            bus,
            device,
            sense,
            pd: None,
            port: None,
        }
    }
}
impl<'a, P: ?Sized, D: ?Sized, S: ?Sized, G: ?Sized> Link<'a, P, D, S, G> {
    pub(crate) fn policy(
        mut self,
        port: &'a charger::pd::Port,
        pd: Option<(Contract, Setting)>,
    ) -> Self {
        self.port = Some(port);
        self.pd = pd;
        self
    }
}
fn device(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Secondary(k).into(),
    }
}
fn gauge(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Sense(k).into(),
    }
}
/// If any participating transport disappeared preserve that fact.
pub(crate) fn combine(first: Result<()>, second: Result<()>) -> Result<()> {
    if second == Err(Error::Gone) {
        second
    } else {
        first.and(second)
    }
}
impl<P: Spmi + ?Sized, D: ?Sized, S: Device<P, D> + ?Sized, G: Sense<P> + ?Sized>
    Link<'_, P, D, S, G>
{
    /// Check topology, source and total budgets before changing the
    /// external gate. Return the quantized secondary load after readback.
    /// Keep the primary at its reserved setting until `stop` completes.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H, grant: Grant) -> Result<Load> {
        self.controller.exclusive()?;
        if grant.role() != self.device.role() {
            return Err(Invalid::Grant.into());
        }
        self.controller.budget(grant, self.pd)?;
        let load = self.device.plan(grant).map_err(device)?;
        if !grant.allows(load) {
            return Err(Invalid::Grant.into());
        }
        self.primary(h, grant).await?;
        self.controller.lease.grant = Some(grant);
        enter(h, &mut self.controller.lease.state, State::Preparing);
        let outcome = self.connect(h, grant).await;
        if let Err(error) = outcome {
            return Err(self.shutdown(h, error).await);
        }
        enter(h, &mut self.controller.lease.state, State::Active);
        Ok(load)
    }
    async fn connect<H: Sleep + Diag + ?Sized>(&mut self, h: &H, grant: Grant) -> Result<()> {
        let role = grant.role();
        let p = self.controller.cfg.pages.misc;
        self.controller.inhibit(self.bus.control, h).await?;
        let select = if role == Role::Parallel {
            0
        } else {
            SMB_EN_SEL
        };
        if select != 0 {
            delay(
                h,
                self.controller
                    .cfg
                    .timeouts
                    .smb_enable
                    .max(hw::time::us(20)),
            )
            .await;
        }
        checked(self.bus.control, h, p, SMB_CFG, SMB_EN_SEL, select).await?;
        checked(
            self.bus.control,
            h,
            p,
            SMB_EN_CMD,
            MASK,
            SMB_EN_OVERRIDE | command(role),
        )
        .await?;
        self.controller.lease.device = true;
        self.device
            .prepare(&mut self.bus, h, grant)
            .await
            .map_err(device)?;
        self.controller.lease.sense = true;
        self.sense
            .select(self.bus.control, h, Some(role))
            .await
            .map_err(gauge)?;
        self.primary(h, grant).await?;
        let gate = self.controller.gate(self.bus.control, h).await?;
        if !gate.inhibited()
            || gate.config & SMB_EN_SEL != select
            || gate.command & COMMANDS != command(role)
        {
            return Err(Fault::Readback(SMB_EN_CMD).into());
        }
        self.live(h)?;
        checked(self.bus.control, h, p, SMB_EN_CMD, MASK, command(role)).await?;
        self.gate(h, role).await?;
        self.live(h)?;
        self.device
            .enable(&mut self.bus, h, grant)
            .await
            .map_err(device)?;
        self.primary(h, grant).await?;
        self.gate(h, role).await?;
        self.live(h)
    }
    fn live<H: Sleep + ?Sized>(&self, h: &H) -> Result<()> {
        if let Some(port) = self.port {
            let expected = self.pd.ok_or(Invalid::Grant)?.0;
            if port.contract(h.now()) != Some(expected) {
                return Err(Invalid::Grant.into());
            }
        }
        Ok(())
    }
    async fn primary<H: Sleep + Diag + ?Sized>(&mut self, h: &H, grant: Grant) -> Result<()> {
        self.live(h)?;
        self.controller
            .qualified(self.bus.control, h, grant, self.pd)
            .await?;
        self.live(h)
    }
    async fn gate<H: Sleep + Diag + ?Sized>(&mut self, h: &H, role: Role) -> Result<()> {
        if !self
            .controller
            .gate(self.bus.control, h)
            .await?
            .permits(role)
        {
            return Err(Fault::Readback(SMB_EN_CMD).into());
        }
        Ok(())
    }
    /// Service on each relevant IRQ and at the secondary watchdog cadence.
    /// A failure revokes permission and attempts both local shutdowns.
    pub async fn check<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let grant = self.controller.grant().ok_or(Invalid::State)?;
        if self.controller.secondary_state() != State::Active {
            return Err(Invalid::Conflict.into());
        }
        let result = async {
            if self.device.role() != grant.role() {
                return Err(Invalid::Conflict.into());
            }
            self.controller.budget(grant, self.pd)?;
            self.primary(h, grant).await?;
            self.gate(h, grant.role()).await?;
            self.device
                .check(&mut self.bus, h, grant)
                .await
                .map_err(device)?;
            self.live(h)
        }
        .await;
        if let Err(error) = result {
            return Err(self.shutdown(h, error).await);
        }
        Ok(())
    }
    async fn shutdown<H: Sleep + Diag + ?Sized>(&mut self, h: &H, error: Error) -> Error {
        enter(h, &mut self.controller.lease.state, State::Interrupted);
        let dc = self
            .controller
            .grant()
            .is_some_and(|g| g.feed().supply == charger::secondary::Supply::Wireless);
        let primary = self.controller.halt_input(self.bus.control, h, dc).await;
        let off = self.stop(h).await;
        if error == Error::Gone {
            error
        } else {
            combine(primary, off).err().unwrap_or(error)
        }
    }
    /// Hold SMB_EN low, stop the device even if asserting the override
    /// failed and restore primary-only current accounting after confirmed
    /// device shutdown. Retry any unconfirmed operation after recovery.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let Some(grant) = self.controller.grant() else {
            return Ok(());
        };
        if self.device.role() != grant.role() {
            return Err(Invalid::Conflict.into());
        }
        enter(h, &mut self.controller.lease.state, State::Stopping);
        let mut result = self.controller.inhibit(self.bus.control, h).await;
        if self.controller.lease.device {
            let stopped = self.device.stop(&mut self.bus, h).await.map_err(device);
            if stopped.is_ok() {
                self.controller.lease.device = false;
            }
            result = combine(result, stopped);
        }
        if !self.controller.lease.device && self.controller.lease.sense {
            let restored = self
                .sense
                .select(self.bus.control, h, None)
                .await
                .map_err(gauge);
            if restored.is_ok() {
                self.controller.lease.sense = false;
            }
            result = combine(result, restored);
        }
        if result.is_ok() {
            self.controller.lease.grant = None;
            enter(h, &mut self.controller.lease.state, State::Idle);
        } else {
            enter(h, &mut self.controller.lease.state, State::Interrupted);
        }
        result
    }
}
