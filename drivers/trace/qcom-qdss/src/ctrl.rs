//! Host-exclusive QDSS programming sessions.
use crate::{
    Fault, Features, Invalid, Result, Unsupported, Usb,
    error::access,
    regs::{
        AO_QDSSTIMEVAL0, AO_QDSSTIMEVAL1, AO_TIMESTAMPCTRL, BAM, CSR_ATID, CSR_BYTECNTVAL,
        CSR_QDSSTIMEVAL0, CSR_QDSSTIMEVAL1, CSR_STMEXTHWCTRL, CSR_TIMESTAMPCTRL, CSR_USBBAMCTRL,
        CSR_USBFLSHCTRL, FLUSH, PERIOD,
    },
    stream, wire,
};
use coresight::{Access, checked, read};
use hw::{Barrier, Diag, Mmio, Reg, lifecycle::enter};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// CSR mapping supplied.
    Attached,
    /// Checking for idle hardware.
    Starting,
    /// Accepting changes.
    Running,
    /// Controls quiesced, requested values retained.
    Suspended,
    /// Retry stop with clocks on.
    Failed,
    /// Controls relinquished.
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

#[derive(Default, Copy, Clone)]
struct Routes {
    event: [Option<u32>; 4],
    counter: Option<u32>,
    usb: Option<Usb>,
    ids: [u32; 8],
}

/// One platform CSR aperture.
pub struct Controller<M> {
    m: M,
    features: Features,
    state: State,
    routes: Routes,
    previous: [Option<u32>; 4],
    touched_usb: bool,
    reader: Option<stream::Reader>,
}
impl<M: Mmio> Controller<M> {
    /// Describe the mapping. No hardware access.
    pub fn new(m: M, features: Features) -> Result<Self> {
        if !features.valid() {
            return Err(Invalid::Features.into());
        }
        Ok(Self {
            m,
            features,
            state: State::Attached,
            routes: Routes::default(),
            previous: [None; 4],
            touched_usb: false,
            reader: None,
        })
    }
    /// Current software stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Functions in this mapping.
    pub const fn features(&self) -> Features {
        self.features
    }
    fn require(&self, feature: Features) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if !self.features.contains(feature) {
            return Err(Unsupported::Function.into());
        }
        Ok(())
    }
    /// Check exclusive access and reject a live USB path or byte counter.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.activate(h, Routes::default())
    }
    fn activate(&mut self, h: &(impl Barrier + Diag + ?Sized), routes: Routes) -> Result<()> {
        enter(h, &mut self.state, State::Starting);
        let r = (|| {
            let g = Access::platform(&mut self.m, h).map_err(access)?;
            let m = g.regs();
            let busy = self.features.contains(Features::USB)
                && (read(m, CSR_USBBAMCTRL).map_err(access)? & BAM != 0
                    || read(m, CSR_USBFLSHCTRL).map_err(access)? & FLUSH != 0)
                || self.features.contains(Features::COUNT) && m.read(CSR_BYTECNTVAL) != 0;
            g.verify().map_err(access)?;
            if busy {
                return Err(Fault::Busy.into());
            }
            drop(g);
            enter(h, &mut self.state, State::Running);
            for (bank, value) in routes.event.into_iter().enumerate() {
                if let Some(v) = value {
                    self.events(h, bank as u8, v)?;
                }
            }
            for (i, bits) in routes.ids.into_iter().enumerate() {
                if bits != 0 {
                    self.admit_bits(h, i, bits, true)?;
                }
            }
            if let Some(n) = routes.counter {
                self.counter(h, u64::from(n) * 8)?;
            }
            if let Some(usb) = routes.usb {
                self.usb(h, Some(usb))?;
            }
            Ok(())
        })();
        if r.is_err() && self.state != State::Failed {
            enter(h, &mut self.state, State::Failed);
        }
        r
    }
    fn program<T>(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        apply: impl FnOnce(&M, &mut Routes, &mut [Option<u32>; 4], &mut bool) -> Result<T>,
    ) -> Result<T> {
        let r = (|| {
            let g = Access::platform(&mut self.m, h).map_err(access)?;
            let result = apply(
                g.regs(),
                &mut self.routes,
                &mut self.previous,
                &mut self.touched_usb,
            );
            g.verify().map_err(access)?;
            result
        })();
        if r.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        r
    }
    /// Set one of the four external event control words. The host supplies
    /// the encoding for its hardware event source. Stop restores the old word.
    /// linux: coresight_csr_hwctrl_set.
    pub fn events(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        bank: u8,
        value: u32,
    ) -> Result<()> {
        self.require(Features::EVENTS)?;
        if bank >= 4 {
            return Err(Invalid::Bank(bank).into());
        }
        let i = usize::from(bank);
        self.program(h, |m, r, old, _| {
            let reg = CSR_STMEXTHWCTRL.at(i, 4);
            old[i].get_or_insert_with(|| m.read(reg));
            data(m, reg, value)?;
            r.event[i] = Some(value);
            Ok(())
        })
    }
    /// Let a router accept a trace ID, or stop accepting it. Admit an ID
    /// before its source starts and withdraw it once that has stopped and
    /// drained. Stop withdraws the rest. Only for a main CSR whose routers
    /// name an offset for this. linux: coresight_csr_set_etr_atid.
    pub fn admit(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        router: wire::Router,
        id: coresight::TraceId,
        on: bool,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if self.features.contains(Features::AO) {
            return Err(Unsupported::Function.into());
        }
        let (word, bit) = router.bit(id);
        self.admit_bits(h, word, bit, on)
    }
    fn admit_bits(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        word: usize,
        bits: u32,
        on: bool,
    ) -> Result<()> {
        self.program(h, |m, r, _, _| {
            let reg = CSR_ATID.at(word, 4);
            let old = m.read(reg);
            if on {
                r.ids[word] |= bits;
                data(m, reg, old | bits)
            } else {
                data(m, reg, old & !bits)?;
                r.ids[word] &= !bits;
                Ok(())
            }
        })
    }
    /// Arm software USB delivery with sources idle and the ETR running.
    /// The host starts counting edges from zero as this call arms the
    /// counter. Keep the same capture active through disconnect.
    /// linux: coresight-byte-cntr.c, usb_bypass_start.
    pub fn connect(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        start: coresight::Position,
        cfg: stream::Config,
    ) -> Result<()> {
        self.require(Features::COUNT)?;
        if self.routes.counter.is_some() || self.routes.usb.is_some() {
            return Err(Fault::Busy.into());
        }
        let reader = stream::Reader::new(start, cfg)?;
        self.counter(h, u64::from(cfg.period))?;
        self.reader = Some(reader);
        Ok(())
    }

    /// Serialize delivery and edge accounting on this reader.
    #[inline]
    pub fn reader(&mut self) -> Result<&mut stream::Reader> {
        self.require(Features::COUNT)?;
        self.reader.as_mut().ok_or(Invalid::State.into())
    }

    /// Stop producing requests. Quiesce the sources and synchronize
    /// interrupt delivery first. USB requests already queued still
    /// belong to the endpoint until they complete or are cancelled.
    /// linux: coresight-byte-cntr.c, usb_bypass_stop.
    pub fn disconnect(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.require(Features::COUNT)?;
        self.reader.take().ok_or(Invalid::State)?;
        self.counter(h, 0)
    }

    /// Arm the byte counter or write zero to stop it. Any write resets
    /// the hardware interval. Drain old interrupts before rearming.
    pub fn counter(&mut self, h: &(impl Barrier + Diag + ?Sized), bytes: u64) -> Result<()> {
        self.require(Features::COUNT)?;
        if self.reader.is_some() {
            return Err(Fault::Busy.into());
        }
        let n = wire::count(bytes)?;
        self.program(h, |m, r, _, _| {
            r.counter = Some(n);
            data(m, CSR_BYTECNTVAL, n)?;
            if n == 0 {
                r.counter = None;
            }
            Ok(())
        })
    }
    /// Enable BAM output, update its automatic flush period, or shut it
    /// down in reverse order. Change the block size only after disabling.
    pub fn usb(&mut self, h: &(impl Barrier + Diag + ?Sized), request: Option<Usb>) -> Result<()> {
        self.require(Features::USB)?;
        if self.reader.is_some() {
            return Err(Fault::Busy.into());
        }
        if let (Some(old), Some(new)) = (self.routes.usb, request)
            && old.block != new.block
        {
            return Err(Invalid::Block.into());
        }
        if self.routes.usb == request {
            return Ok(());
        }
        self.program(h, |m, r, _, touched| {
            *touched = true;
            if let Some(cmd) = request {
                enable(m, cmd, r.usb.is_some())?;
            } else {
                disable(m)?;
            }
            r.usb = request;
            *touched = request.is_some();
            Ok(())
        })
    }
    /// Generate one capture edge and return both halves of the latched
    /// QDSS clock. linux: timestamp_show.
    pub fn timestamp(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<u64> {
        self.require(Features::TIMESTAMP)?;
        let (ctrl, lo, hi) = if self.features.contains(Features::AO) {
            (AO_TIMESTAMPCTRL, AO_QDSSTIMEVAL0, AO_QDSSTIMEVAL1)
        } else {
            (CSR_TIMESTAMPCTRL, CSR_QDSSTIMEVAL0, CSR_QDSSTIMEVAL1)
        };
        self.program(h, |m, _, _, _| {
            let v = read(m, ctrl).map_err(access)? & !1;
            checked(m, ctrl, v, 1).map_err(access)?;
            checked(m, ctrl, v | 1, 1).map_err(access)?;
            let low = m.read(lo);
            let high = m.read(hi);
            Ok(u64::from(low) | (u64::from(high) << 32))
        })
    }
    /// Shut down outputs and restore the event banks before power loss.
    pub fn suspend(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if self.reader.is_some() {
            return Err(Fault::Busy.into());
        }
        let routes = self.routes;
        self.quiesce(h)?;
        self.routes = routes;
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Recheck idle state and reapply the requested values.
    pub fn resume(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        let routes = core::mem::take(&mut self.routes);
        self.activate(h, routes)
    }
    fn quiesce(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.touched_usb
            || self.routes.counter.is_some()
            || self.routes.ids != [0; 8]
            || self.previous.iter().any(Option::is_some)
        {
            self.program(h, |m, r, old, touched| {
                if *touched {
                    disable(m)?;
                }
                if r.counter.is_some() {
                    data(m, CSR_BYTECNTVAL, 0)?;
                }
                for (i, bits) in r.ids.iter().enumerate() {
                    if *bits != 0 {
                        let reg = CSR_ATID.at(i, 4);
                        data(m, reg, m.read(reg) & !bits)?;
                    }
                }
                for (i, v) in old.iter().enumerate() {
                    if let Some(value) = v {
                        data(m, CSR_STMEXTHWCTRL.at(i, 4), *value)?;
                    }
                }
                Ok(())
            })?;
        }
        self.touched_usb = false;
        self.previous = [None; 4];
        self.routes = Routes::default();
        Ok(())
    }
    /// Release owned settings. Retry on failure. A suspended instance
    /// drops its saved routes without waking the device.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            self.quiesce(h)?;
        }
        self.reader = None;
        self.routes = Routes::default();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
fn data(m: &impl Mmio, reg: Reg<u32>, value: u32) -> Result<()> {
    m.write(reg, value);
    if m.read(reg) != value {
        return Err(Fault::Write(reg.offset).into());
    }
    Ok(())
}
// linux: msm_qdss_csr_enable_bam_to_usb, msm_qdss_csr_enable_flush.
fn enable(m: &impl Mmio, cmd: Usb, active: bool) -> Result<()> {
    if !active {
        let b = cmd.block.control(read(m, CSR_USBBAMCTRL).map_err(access)?);
        checked(m, CSR_USBBAMCTRL, b, 7).map_err(access)?;
        checked(m, CSR_USBBAMCTRL, b | BAM, 7).map_err(access)?;
    }
    let old = read(m, CSR_USBFLSHCTRL).map_err(access)?;
    let next = cmd.flush(old);
    if cmd.period.is_some() && old & FLUSH == 0 {
        checked(m, CSR_USBFLSHCTRL, next & !FLUSH, PERIOD | FLUSH).map_err(access)?;
    }
    checked(m, CSR_USBFLSHCTRL, next, PERIOD | FLUSH).map_err(access)
}
fn disable(m: &impl Mmio) -> Result<()> {
    let old = read(m, CSR_USBFLSHCTRL).map_err(access)?;
    checked(m, CSR_USBFLSHCTRL, old & !FLUSH, FLUSH).map_err(access)?;
    let old = read(m, CSR_USBBAMCTRL).map_err(access)?;
    checked(m, CSR_USBBAMCTRL, old & !BAM, BAM).map_err(access)
}
