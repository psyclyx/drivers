//! Reference-counted activation of a TPDA and its input formats.
use crate::{
    Config, Fault, Flush, Invalid, Mode, Part, Result, Status, Unsupported,
    error::access,
    regs::{
        EN, FREQ_REQ, GLOBAL_FLUSH, PORT_FIELDS, SHARED, TPDA_CR, TPDA_FLUSH_CR, TPDA_FLUSH_ERR,
        TPDA_FLUSH_SR, TPDA_FPID_CR, TPDA_FREQREQ_VAL, TPDA_PN_CR, TPDA_SYNCR,
    },
    wire,
};
use coresight::{Component, Ports, checked, read, regs::AUTHSTATUS};
use hw::{AmbaId, Barrier, Diag, Mmio, Reg, lifecycle::enter};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Mapping and port formats supplied.
    Attached,
    /// Checking and claiming the aggregator.
    Starting,
    /// Port references may change.
    Running,
    /// Active references saved, hardware closed.
    Suspended,
    /// Quiesce sources and retry stop.
    Failed,
    /// Released and disconnected.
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
/// One CoreSight TPDA with up to 32 inputs.
pub struct Controller<M> {
    block: Component<M>,
    cfg: Config,
    routes: Ports<32>,
    active: u32,
    part: Part,
    state: State,
}
impl<M: Mmio> Controller<M> {
    /// Validate the connected mask and shared options without touching hardware.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        cfg.control(0)?;
        let routes = Ports::new(cfg.mask()).map_err(Invalid::from)?;
        Ok(Self {
            block: Component::new(m),
            cfg,
            routes,
            active: 0,
            part: Part::First,
            state: State::Attached,
        })
    }
    /// Software lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Active path counts, retained while suspended.
    pub const fn routes(&self) -> &Ports<32> {
        &self.routes
    }
    /// Check AMBA identity and hardware authorization.
    pub fn identify(&self) -> Result<AmbaId> {
        let m = self.block.regs();
        let id = match self.cfg.identity {
            Some(id) => id,
            None => AmbaId::identify(m)?,
        };
        // linux: only the driver of the first part reads AUTHSTATUS.
        if Part::decode(id)? == Part::First
            && !wire::authorized(read(m, AUTHSTATUS).map_err(access)?)
        {
            return Err(Unsupported::Access.into());
        }
        Ok(id)
    }
    /// Claim an idle aggregator.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.activate(h)
    }
    /// Restore all previously open inputs.
    pub fn resume(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.activate(h)
    }
    fn activate(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        enter(h, &mut self.state, State::Starting);
        let result = (|| {
            self.part = Part::decode(self.identify()?)?;
            self.cfg.check(self.part)?;
            if self.part == Part::Second {
                self.block.exclusive().map_err(access)?;
            }
            self.block.claim(h).map_err(access)?;
            let m = self.block.regs();
            for port in 0..32 {
                if self.routes.allowed() & (1 << port) != 0
                    && read(m, reg(port)).map_err(access)? & EN != 0
                {
                    return Err(Fault::Busy(port).into());
                }
            }
            self.block.verify().map_err(access)?;
            let mut mask = self.routes.enabled();
            while mask != 0 {
                let port = mask.trailing_zeros() as u8;
                self.open(h, port)?;
                mask &= mask - 1;
            }
            Ok(())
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
    /// Add a path. Shared port fields are programmed on the first request only.
    pub fn acquire(&mut self, h: &(impl Barrier + Diag + ?Sized), port: u8) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let mut next = self.routes;
        if next.acquire(port).map_err(Invalid::from)?
            && let Err(e) = self.open(h, port)
        {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.routes = next;
        Ok(())
    }
    fn open(&mut self, h: &(impl Barrier + ?Sized), port: u8) -> Result<()> {
        let first = self.active == 0;
        let format = self.cfg.inputs[usize::from(port)].ok_or(Invalid::State)?;
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        let r = reg(port);
        let old = read(m, r).map_err(access)?;
        if old & EN != 0 {
            return Err(Fault::Busy(port).into());
        }
        let current = read(m, TPDA_CR).map_err(access)?;
        let shared = self.cfg.control(current)?;
        if first {
            // linux: __tpda_enable_pre_port.
            checked(m, TPDA_CR, shared, SHARED).map_err(access)?;
            if self.cfg.mode.contains(Mode::TRIG_FLAG_TS) {
                checked(m, TPDA_FPID_CR, 0, u32::MAX).map_err(access)?;
            }
        } else if shared != current {
            return Err(Fault::Context.into());
        }
        let value = match self.part {
            Part::First => format.control(old, false),
            Part::Second => format.sizes(old, false),
        };
        checked(m, r, value, PORT_FIELDS).map_err(access)?;
        // A dropped readback after the enable write still requires a close.
        self.active |= 1 << port;
        checked(m, r, value | EN, PORT_FIELDS).map_err(access)?;
        if first {
            // linux: __tpda_enable_post_port.
            let sync = read(m, TPDA_SYNCR).map_err(access)?;
            checked(m, TPDA_SYNCR, (sync & !0x1000) | 0xfff, 0x1fff).map_err(access)?;
            if self.part == Part::Second {
                return g.verify().map_err(access);
            }
            m.write(TPDA_FREQREQ_VAL, self.cfg.frequency.unwrap_or(0));
            let request = if self.cfg.frequency.is_some() {
                FREQ_REQ
            } else {
                0
            };
            let ctrl = read(m, TPDA_CR).map_err(access)?;
            checked(m, TPDA_CR, (ctrl & !FREQ_REQ) | request, SHARED).map_err(access)?;
        }
        g.verify().map_err(access)
    }
    /// Drop one reference after the corresponding trace producer has stopped.
    pub fn release(&mut self, h: &(impl Barrier + Diag + ?Sized), port: u8) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let mut next = self.routes;
        if next.release(port).map_err(Invalid::from)?
            && let Err(e) = self.disable(h, port)
        {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.routes = next;
        Ok(())
    }
    fn disable(&mut self, h: &(impl Barrier + ?Sized), port: u8) -> Result<()> {
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        let r = reg(port);
        let value = read(m, r).map_err(access)?;
        checked(m, r, value & !EN, EN).map_err(access)?;
        g.verify().map_err(access)?;
        self.active &= !(1 << port);
        Ok(())
    }
    /// Submit a hardware flush request. Inspect [`Self::flush_status`] separately.
    pub fn flush(&mut self, h: &(impl Barrier + ?Sized), request: Flush) -> Result<()> {
        if self.state != State::Running || self.active == 0 {
            return Err(Invalid::State.into());
        }
        if let Flush::Ports(mask) = request
            && (mask == 0 || mask & !self.active != 0)
        {
            return Err(Invalid::Flush.into());
        }
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        match request {
            Flush::All => m.write(TPDA_CR, read(m, TPDA_CR).map_err(access)? | GLOBAL_FLUSH),
            Flush::Ports(mask) => m.write(TPDA_FLUSH_CR, mask),
        }
        g.verify().map_err(access)
    }
    /// Read hardware-specific progress and error masks. All 32 bits of
    /// a per-port register may legitimately be set.
    pub fn flush_status(&self) -> Result<Status> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.block.verify().map_err(access)?;
        let m = self.block.regs();
        let sample = Status {
            global: read(m, TPDA_CR).map_err(access)? & GLOBAL_FLUSH != 0,
            ports: m.read(TPDA_FLUSH_CR),
            status: m.read(TPDA_FLUSH_SR),
            errors: m.read(TPDA_FLUSH_ERR),
        };
        self.block.verify().map_err(access)?;
        Ok(sample)
    }
    /// Disable the inputs and save the port counts for resume.
    pub fn suspend(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.close(h, true)
    }
    /// Shut down all programmed inputs and discard references on success.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.close(h, false)
    }
    fn close(&mut self, h: &(impl Barrier + Diag + ?Sized), save: bool) -> Result<()> {
        let result = (|| {
            while self.active != 0 {
                self.disable(h, self.active.trailing_zeros() as u8)?;
            }
            self.block.release(h).map_err(access)?;
            if !save {
                self.routes = Ports::new(self.routes.allowed()).map_err(Invalid::from)?;
            }
            Ok(())
        })();
        enter(
            h,
            &mut self.state,
            if result.is_err() {
                State::Failed
            } else if save {
                State::Suspended
            } else {
                State::Stopped
            },
        );
        result
    }
}

fn reg(port: u8) -> Reg<u32> {
    TPDA_PN_CR.at(usize::from(port), 4)
}
