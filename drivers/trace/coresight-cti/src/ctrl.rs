//! Serialized CTI lifecycle and checked single-register changes.
use crate::{
    Caps, Direction, Drive, Fault, Invalid, Result, Routes, Status, Wiring,
    error::access,
    regs::{
        CTIAPPCLEAR, CTIAPPPULSE, CTIAPPSET, CTICHINSTATUS, CTICHOUTSTATUS, CTICONTROL, CTIGATE,
        CTIINEN, CTIINTACK, CTIOUTEN, CTITRIGINSTATUS, CTITRIGOUTSTATUS,
    },
    wire,
};
use coresight::{
    Component, checked, read,
    regs::{DEVARCH, DEVID, DEVTYPE},
};
use hw::{AmbaId, Barrier, Diag, Mmio, Reg, lifecycle::enter};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Register mapping and wiring supplied.
    Attached,
    /// Acquiring and programming the trigger interface.
    Starting,
    /// Triggers and matrix connections enabled.
    Running,
    /// Routes saved, powered off by the host.
    Suspended,
    /// Quiesce sources and retry stop.
    Failed,
    /// Disabled and released.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Suspended => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// A single CTI and its saved route image.
pub struct Controller<M> {
    block: Component<M>,
    identity: Option<AmbaId>,
    routes: Routes,
    caps: Option<Caps>,
    state: State,
    owned: bool,
}
impl<M: Mmio> Controller<M> {
    /// Attach, identifying from the component ID registers on first use.
    pub fn new(m: M, wiring: Wiring) -> Self {
        Self::with_identity(m, wiring, None)
    }
    /// Attach with an optional firmware AMBA identity.
    pub fn with_identity(m: M, wiring: Wiring, identity: Option<AmbaId>) -> Self {
        Self {
            block: Component::new(m),
            identity,
            routes: Routes::new(wiring),
            caps: None,
            state: State::Attached,
            owned: false,
        }
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Persistent routing and application levels.
    pub const fn routes(&self) -> &Routes {
        &self.routes
    }
    /// Identify the component and decode its matrix width.
    pub fn identify(&self) -> Result<Caps> {
        let m = self.block.regs();
        let id = match self.identity {
            Some(id) => id,
            None => AmbaId::identify(m)?,
        };
        Caps::decode(
            id,
            read(m, DEVARCH).map_err(access)?,
            read(m, DEVTYPE).map_err(access)?,
            read(m, DEVID).map_err(access)?,
        )
    }
    /// Claim and activate an idle interface with empty associations.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<Caps> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.activate(h)
    }
    /// Restore persistent routes after an orderly suspend.
    pub fn resume(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<Caps> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.activate(h)
    }
    fn activate(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<Caps> {
        enter(h, &mut self.state, State::Starting);
        let result = self.configure(h);
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    fn configure(&mut self, h: &(impl Barrier + ?Sized)) -> Result<Caps> {
        let caps = self.identify()?;
        let wiring = self.routes.wiring();
        wiring.validate(caps)?;
        if self.caps.is_some_and(|old| old != caps) {
            return Err(Fault::Context.into());
        }
        self.block.claim(h).map_err(access)?;
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        if read(m, CTICONTROL).map_err(access)? & 1 != 0 {
            return Err(Fault::Busy.into());
        }
        self.owned = true;
        self.caps = Some(caps);
        let mask = u32::from(caps.channel_mask());
        // linux: cti_write_all_hw_regs. Route with the global control
        // disabled. Avoid inheriting an application level on warm reset.
        checked(m, CTICONTROL, 0, 1).map_err(access)?;
        m.write(CTIAPPCLEAR, mask);
        for t in 0..caps.triggers {
            for d in [Direction::Input, Direction::Output] {
                checked(m, reg(d, t), u32::from(self.routes.raw(d, t)), mask).map_err(access)?;
            }
        }
        checked(m, CTIGATE, u32::from(self.routes.gates()), mask).map_err(access)?;
        checked(m, CTIAPPSET, u32::from(self.routes.asserted()), mask).map_err(access)?;
        checked(m, CTICONTROL, 1, 1).map_err(access)?;
        g.verify().map_err(access)?;
        Ok(caps)
    }
    fn active(&self) -> Result<Caps> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.caps.ok_or_else(|| Invalid::State.into())
    }
    fn change(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        f: impl FnOnce(&M) -> Result<()>,
    ) -> Result<()> {
        self.active()?;
        let result = (|| {
            let g = self.block.access(h).map_err(access)?;
            let m = g.regs();
            if read(m, CTICONTROL).map_err(access)? & 1 == 0 {
                return Err(Fault::Context.into());
            }
            f(m)?;
            g.verify().map_err(access)
        })();
        if result.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    /// Connect one trigger to a channel. True for a new association.
    pub fn connect(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        direction: Direction,
        trigger: u8,
        channel: u8,
    ) -> Result<bool> {
        self.route(h, direction, trigger, channel, true)
    }
    /// Remove an association, returning whether it existed.
    pub fn disconnect(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        direction: Direction,
        trigger: u8,
        channel: u8,
    ) -> Result<bool> {
        self.route(h, direction, trigger, channel, false)
    }
    fn route(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        d: Direction,
        t: u8,
        ch: u8,
        on: bool,
    ) -> Result<bool> {
        let mask = self.active()?.channel_mask();
        let next = self.routes.assignment(d, t, ch, on)?;
        let old = self.routes.raw(d, t);
        if old == next {
            return Ok(false);
        }
        self.change(h, |m| replace(m, reg(d, t), mask, old, next))?;
        self.routes.set(d, t, next);
        Ok(true)
    }
    /// Set or clear propagation to the CTM. Local delivery is retained.
    pub fn gate(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        channel: u8,
        on: bool,
    ) -> Result<()> {
        let mask = self.active()?.channel_mask();
        let bit = self.routes.wiring().channel(channel)?;
        let old = self.routes.gates();
        let next = wire::update(old, bit, on);
        self.change(h, |m| replace(m, CTIGATE, mask, old, next))?;
        self.routes.set_gates(next);
        Ok(())
    }
    /// Issue a software channel event. Release a held level before
    /// pulsing the same channel. Only levels survive suspend.
    pub fn drive(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        channel: u8,
        action: Drive,
    ) -> Result<()> {
        let mask = self.active()?.channel_mask();
        let bit = self.routes.wiring().channel(channel)?;
        let old = self.routes.asserted();
        if action == Drive::Pulse && old & bit != 0 {
            return Err(Invalid::Held.into());
        }
        let next = wire::update(old, bit, action == Drive::Set);
        let cmd = match action {
            Drive::Set => CTIAPPSET,
            Drive::Clear => CTIAPPCLEAR,
            Drive::Pulse => CTIAPPPULSE,
        };
        self.change(h, |m| {
            verify(m, CTIAPPSET, mask, old)?;
            m.write(cmd, u32::from(bit));
            verify(m, CTIAPPSET, mask, next)
        })?;
        self.routes.levels(next);
        Ok(())
    }
    /// Acknowledge a permitted output wired as an interrupt.
    pub fn acknowledge(&mut self, h: &(impl Barrier + Diag + ?Sized), output: u8) -> Result<()> {
        let bit = self.routes.wiring().trigger(Direction::Output, output)?;
        self.change(h, |m| {
            m.write(CTIINTACK, bit);
            Ok(())
        })
    }
    /// Read the trigger and channel levels visible through this wiring.
    pub fn status(&self) -> Result<Status> {
        self.active()?;
        self.block.verify().map_err(access)?;
        let m = self.block.regs();
        let wiring = self.routes.wiring();
        // All 32 trigger signals can be asserted at once.
        let status = Status {
            inputs: m.read(CTITRIGINSTATUS) & wiring.inputs,
            outputs: m.read(CTITRIGOUTSTATUS) & wiring.allowed(Direction::Output),
            incoming: m.read(CTICHINSTATUS) as u16 & wiring.channels,
            outgoing: m.read(CTICHOUTSTATUS) as u16 & wiring.channels,
        };
        self.block.verify().map_err(access)?;
        Ok(status)
    }
    /// Save the active associations and levels for a later resume.
    pub fn suspend(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.active()?;
        self.close(h, true)
    }
    /// Disable and drop all saved associations. Retry after a failed update.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.close(h, false)
    }
    fn close(&mut self, h: &(impl Barrier + Diag + ?Sized), save: bool) -> Result<()> {
        let result = self.disable(h);
        if result.is_ok() {
            if !save {
                self.routes = Routes::new(self.routes.wiring());
                self.caps = None;
            }
            enter(
                h,
                &mut self.state,
                if save {
                    State::Suspended
                } else {
                    State::Stopped
                },
            );
        } else {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    fn disable(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        if self.owned {
            let caps = self.caps.ok_or(Invalid::State)?;
            let g = self.block.access(h).map_err(access)?;
            let m = g.regs();
            checked(m, CTICONTROL, 0, 1).map_err(access)?;
            let mask = caps.channel_mask();
            m.write(CTIAPPCLEAR, u32::from(mask));
            verify(m, CTIAPPSET, mask, 0)?;
            checked(m, CTIGATE, u32::from(mask), u32::from(mask)).map_err(access)?;
            g.verify().map_err(access)?;
            self.owned = false;
        }
        self.block.release(h).map_err(access)
    }
}

fn reg(d: Direction, t: u8) -> Reg<u32> {
    match d {
        Direction::Input => CTIINEN,
        Direction::Output => CTIOUTEN,
    }
    .at(usize::from(t), 4)
}
fn verify(m: &impl Mmio, r: Reg<u32>, mask: u16, expected: u16) -> Result<()> {
    if read(m, r).map_err(access)? as u16 & mask != expected {
        return Err(Fault::Context.into());
    }
    Ok(())
}
fn replace(m: &impl Mmio, r: Reg<u32>, mask: u16, old: u16, next: u16) -> Result<()> {
    verify(m, r, mask, old)?;
    checked(m, r, u32::from(next), u32::from(mask)).map_err(access)
}
