//! BDU and TREX enable order.
use crate::{
    Config, Error, Fault, Image, Invalid, Result,
    error::bus,
    regs::{
        BDU_AMASK0, BDU_AMASK1, BDU_AMATCH_CTRL, BDU_AMATCH0, BDU_AMATCH1, BDU_ATID, BDU_ENABLE,
        BDU_MUX_CTRL, MATCH_CONTROL, STOP,
    },
};
use hw::{Barrier, Diag, Fence, Mmio, Reg, lifecycle::enter};
use syscon::Syscon;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Validated image ready.
    Attached,
    /// Activating trace point.
    Starting,
    /// Monitoring matching transfers.
    Running,
    /// Controls retained in software.
    Suspended,
    /// Retry stop before reuse.
    Failed,
    /// Source and selector released.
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
/// Live BDU readback.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Trace enabled.
    pub enabled: bool,
    /// Input bus selector.
    pub mux: u32,
    /// Trace ID.
    pub id: u32,
    /// Match words.
    pub matches: [u32; 2],
    /// Ignore masks.
    pub masks: [u32; 2],
    /// Match control.
    pub mode: u32,
}

/// A BDU attached to one TREX trace point.
pub struct Controller<M> {
    m: M,
    cfg: Config,
    image: Image,
    state: State,
    selected: bool,
    active: bool,
}
impl<M: Mmio> Controller<M> {
    /// Validate the selector and all comparison fields before bus access.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        let image = cfg.image()?;
        Ok(Self {
            m,
            cfg,
            image,
            state: State::Attached,
            selected: false,
            active: false,
        })
    }
    /// Current stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Replace the input while stopped.
    pub fn configure(&mut self, cfg: Config) -> Result<()> {
        if !matches!(self.state, State::Stopped | State::Attached) {
            return Err(Invalid::State.into());
        }
        self.image = cfg.image()?;
        self.cfg = cfg;
        Ok(())
    }
    /// Read the control image. An ignore mask of all ones is valid.
    pub fn status(&self) -> Result<Status> {
        let m = &self.m;
        let value = Status {
            mux: m.read(BDU_MUX_CTRL),
            id: m.read(BDU_ATID),
            matches: [m.read(BDU_AMATCH0), m.read(BDU_AMATCH1)],
            masks: [m.read(BDU_AMASK0), m.read(BDU_AMASK1)],
            mode: m.read(BDU_AMATCH_CTRL),
            enabled: control(m)? & 1 != 0,
        };
        Ok(value)
    }
    /// Install the configuration on idle hardware.
    pub fn start(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        trex: &mut (impl Syscon + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.activate(h, trex)
    }
    /// Re-enable after the downstream route has been restored.
    pub fn resume(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        trex: &mut (impl Syscon + ?Sized),
    ) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.activate(h, trex)
    }
    fn activate(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        trex: &mut (impl Syscon + ?Sized),
    ) -> Result<()> {
        enter(h, &mut self.state, State::Starting);
        let reg = Reg::new(self.cfg.selector.offset);
        let image = self.image;
        let result = (|| {
            if control(&self.m)? != 0 || trex.status(reg).map_err(bus)? != 0 {
                return Err(Fault::Busy.into());
            }
            self.selected = true;
            select(trex, reg, image.control)?;
            h.fence(Fence::Full);
            let m = &self.m;
            for (word, v) in [
                (BDU_ATID, u32::from(self.cfg.id.get())),
                (BDU_MUX_CTRL, self.cfg.selector.mux),
                (BDU_AMATCH0, image.matches[0]),
                (BDU_AMASK0, image.masks[0]),
                (BDU_AMATCH1, image.matches[1]),
                (BDU_AMASK1, image.masks[1]),
                (BDU_AMATCH_CTRL, MATCH_CONTROL),
            ] {
                write(m, word, v)?;
            }
            h.fence(Fence::Full);
            self.active = true;
            write(m, BDU_ENABLE, 1)
        })();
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
    /// Quiesce the upstream source while retaining the filter.
    pub fn suspend(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        trex: &mut (impl Syscon + ?Sized),
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.close(h, trex, State::Suspended)
    }
    /// Disable packet generation then deselect TREX. Retry failed cleanup.
    pub fn stop(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        trex: &mut (impl Syscon + ?Sized),
    ) -> Result<()> {
        self.close(h, trex, State::Stopped)
    }
    fn close(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        trex: &mut (impl Syscon + ?Sized),
        next: State,
    ) -> Result<()> {
        let until = (|| {
            if self.active {
                // linux: bdu_disable, issue the stop command before zero.
                self.m.write(BDU_ENABLE, STOP);
                h.fence(Fence::Full);
                write(&self.m, BDU_ENABLE, 0)?;
                self.active = false;
            }
            if self.selected {
                h.fence(Fence::Full);
                let reg = Reg::new(self.cfg.selector.offset);
                let old = trex.status(reg).map_err(bus)?;
                if old != 0 && old != self.image.control {
                    return Err(Fault::Conflict.into());
                }
                if old != 0 {
                    select(trex, reg, 0)?;
                }
                self.selected = false;
            }
            Ok(())
        })();
        enter(
            h,
            &mut self.state,
            if until.is_ok() { next } else { State::Failed },
        );
        until
    }
}
fn select(bus_regs: &mut (impl Syscon + ?Sized), reg: Reg<u32>, v: u32) -> Result<()> {
    bus_regs.write(reg, v).map_err(bus)?;
    if bus_regs.status(reg).map_err(bus)? != v {
        return Err(Fault::Write(reg.offset).into());
    }
    Ok(())
}
fn control(m: &impl Mmio) -> Result<u32> {
    match m.read(BDU_ENABLE) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
fn write(m: &impl Mmio, r: Reg<u32>, value: u32) -> Result<()> {
    m.write(r, value);
    if m.read(r) != value {
        control(m)?;
        return Err(Fault::Write(r.offset).into());
    }
    Ok(())
}
