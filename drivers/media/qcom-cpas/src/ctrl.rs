//! CPAS power and arbitration. Linux `cam_cpastop_poweron`,
//! `cam_cpastop_reset_irq` and `cam_cpastop_qchannel_handshake`.
use crate::{
    Capabilities, Error, Fault, Invalid, Irq, Port, Qos, Result, Revision, SlaveFault, Tfe2,
    Unsupported, Wait, regs as r,
};
use hw::{
    Bound, Diag, Field, Mmio, Reg, Sleep, Waited,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// Power handshake policy.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Q-channel ready and idle acknowledgement.
    pub channel: Bound,
}
impl Timeouts {
    /// Fifty probes at the Linux minimum interval of 200 microseconds.
    pub const LINUX: Self = Self {
        channel: Bound::new(ms(10), us(200)),
    };
}

/// Power-up and port arbitration policy.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Handshake watchdog.
    pub timeouts: Timeouts,
    /// Wait for QACCEPTN after external power-up. The downstream power-on
    /// path assumes the caller already completed this step.
    pub verify_active: bool,
    /// Per-port alternatives to [`Revision::qos`] in [`Port::ALL`] order.
    pub qos: [Option<Qos>; 5],
}
impl Default for Config {
    fn default() -> Self {
        Self {
            timeouts: Timeouts::LINUX,
            verify_active: false,
            qos: [None; 5],
        }
    }
}

impl Config {
    fn validate(&self, rev: Revision) -> Result<()> {
        for p in Port::ALL {
            if let Some(q) = self.qos[p as usize] {
                let baseline = rev.qos(p).ok_or(Invalid::Port)?;
                if q.thresholds.is_some() && baseline.thresholds.is_none() {
                    return Err(Invalid::Port.into());
                }
            }
        }
        Ok(())
    }
}

/// CPAS lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No hardware access yet.
    Attached,
    /// Identification succeeded, waiting for the external clock domain.
    Starting,
    /// Arbitration and error logger enabled.
    Running,
    /// Quiescence requested, keep external resources enabled.
    Quiescing,
    /// Handshake completed.
    Stopped,
    /// Failed to start.
    Failed,
    /// Removed.
    Gone,
}
hw::staged! {
    State{Attached=>Attached,Starting=>Reset,Running=>Running,Quiescing=>Configured,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,}
}

/// One camera NoC and power controller.
pub struct Controller<T, N> {
    top: T,
    noc: N,
    cfg: Config,
    state: State,
    caps: Option<Capabilities>,
    last: Option<SlaveFault>,
    count: u64,
}

/// Acknowledge only while the shared camera NoC is powered.
#[derive(Debug, Clone)]
pub struct IrqHandle<N>(N);
impl<N: Mmio> IrqHandle<N> {
    /// Snapshot first. Release the stalled transfer after all logger reads.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.0)
    }
}

#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
#[inline]
fn rearm(m: &impl Mmio) {
    m.write(r::SBM_CLEAR, 1);
    m.write(r::ERR_CLEAR, 1);
    m.write(r::SBM_ENABLE, 1);
    m.write(r::ERR_CTL, 1);
}

#[inline]
fn take(m: &impl Mmio) -> Result<Irq> {
    let status = read(m, r::SBM_STATUS)?;
    if status & 1 == 0 {
        return Ok(Irq {
            status,
            slave: None,
        });
    }
    let log = SlaveFault {
        control: read(m, r::ERR_CTL)?,
        valid: read(m, r::ERR_VALID)? & 1 != 0,
        words: core::array::from_fn(|i| m.read(r::ERR_LOG.at(i, 4))),
    };
    // The address and user words allow every bit pattern. Check presence
    // on the valid flag again before making acknowledgment writes.
    read(m, r::ERR_VALID)?;
    rearm(m);
    Ok(Irq {
        status,
        slave: Some(log),
    })
}

fn program(m: &impl Mmio, p: Port, q: Qos) {
    let (base, thresholds) = match p {
        Port::Cdm => (r::CDM_QOS, None),
        Port::Tfe0 => (r::TFE0_QOS, Some(r::TFE0_THRESHOLDS)),
        Port::Tfe1 => (r::TFE1_QOS, Some(r::TFE1_THRESHOLDS)),
        Port::Tfe2 => (r::TFE2_QOS, Some(r::TFE2_THRESHOLDS)),
        Port::Ope => (r::OPE_QOS, Some(r::OPE_THRESHOLDS)),
    };
    m.write(base, q.priority as u32);
    m.write(base.at(1, 4), (q.priority >> 32) as u32);
    m.write(base.at(2, 4), u32::from(q.urgency));
    if let (Some(r), Some((danger, safe))) = (thresholds, q.thresholds) {
        m.write(r, danger);
        m.write(r.at(1, 8), safe);
    }
}

impl<T: Mmio, N: Mmio> Controller<T, N> {
    /// Attach both register windows without probing them.
    pub fn new(top: T, noc: N, cfg: Config) -> Result<Self> {
        let b = cfg.timeouts.channel;
        if b.poll.is_zero() && !b.limit.is_zero() {
            return Err(Invalid::Interval.into());
        }
        Ok(Self {
            top,
            noc,
            cfg,
            state: State::Attached,
            caps: None,
            last: None,
            count: 0,
        })
    }
    /// Current stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Fixed power-up policy.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Last recognized revision.
    #[must_use]
    pub const fn capabilities(&self) -> Option<Capabilities> {
        self.caps
    }
    /// Probe CSID 5.3's third frontend on a powered Titan 545. Supply
    /// the complete TOP window (4 KiB). Read the disable word first and
    /// do not access the pixel fuse on a disabled part.
    ///
    /// Linux `cam_tfe_csid_hw_probe_init` and `cam_tfe_csid530.h`.
    pub fn tfe2(&self) -> Result<Tfe2> {
        match self.state {
            State::Running => {}
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        let revision = self.caps.ok_or(Invalid::State)?.revision;
        if !matches!(revision, Revision::V545_100 | Revision::V545_110) {
            return Err(Unsupported::Fuses.into());
        }
        let disable = read(&self.top, r::TFE2_DISABLE)?;
        let pixel = if disable == 0 {
            read(&self.top, r::TFE2_PIXEL_DISABLE)?
        } else {
            0
        };
        Ok(Tfe2::from_words(disable, pixel))
    }

    /// Cumulative slave errors across starts.
    #[must_use]
    pub const fn errors(&self) -> u64 {
        self.count
    }
    /// Last fault handled on the serialized owner.
    #[must_use]
    pub const fn last_fault(&self) -> Option<&SlaveFault> {
        self.last.as_ref()
    }
    /// Return TOP and CAMNOC mappings.
    pub fn into_inner(self) -> (T, N) {
        (self.top, self.noc)
    }
    /// Dedicated IRQ access. Synchronize this handle before power transitions.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<N>
    where
        N: Clone,
    {
        IrqHandle(self.noc.clone())
    }

    fn mask(&self) {
        self.noc.write(r::SBM_ENABLE, 0);
        self.noc.write(r::ERR_CTL, 0);
    }

    async fn power_on<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.caps = None;
        let camera = read(&self.top, r::CAMERA)?;
        let cpas = read(&self.top, r::CPAS)?;
        let revision = Revision::identify(camera, cpas).ok_or(Unsupported::Version(
            (u64::from(camera) << 32) | u64::from(cpas),
        ))?;
        self.cfg.validate(revision)?;
        let features = self.top.read(r::CAPABILITIES);
        enter(h, &mut self.state, State::Starting);
        if self.cfg.verify_active {
            wait::bit(
                h,
                Wait::Active,
                &self.top,
                r::Q_STATUS,
                Field::bit(0),
                true,
                self.cfg.timeouts.channel,
            )
            .await?;
        }
        self.caps = Some(Capabilities { revision, features });
        rearm(&self.noc);
        for p in Port::ALL {
            if let Some(q) = self.cfg.qos[p as usize].or_else(|| revision.qos(p)) {
                program(&self.noc, p, q);
            }
        }
        let v = read(&self.noc, r::SBM_ENABLE)?;
        if v & 1 == 0 {
            self.mask();
            return Err(Fault::Config(v).into());
        }
        Ok(())
    }

    /// Identify hardware, program all present ports and arm slave faults.
    /// External power and clock votes must be established first.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Running | State::Quiescing => return Err(Invalid::State.into()),
            _ => {}
        }
        if let Err(e) = self.power_on(h).await {
            enter(
                h,
                &mut self.state,
                if e == Error::Gone {
                    State::Gone
                } else {
                    State::Failed
                },
            );
            return Err(e);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }

    /// Mask faults and wait for QACCEPTN and QDENY both low. Retry after
    /// cancellation, timeout or QDENY. Keep supplying clocks until success.
    /// Linux retries once after disabling external IRQ delivery. The caller
    /// controls that boundary here.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.caps.is_none() || self.state == State::Stopped {
            enter(h, &mut self.state, State::Stopped);
            return Ok(());
        }
        enter(h, &mut self.state, State::Quiescing);
        self.mask();
        self.top.write(r::Q_CTRL, 0);
        match wait::field(
            h,
            Wait::Idle,
            &self.top,
            r::Q_STATUS,
            Field::new(0, 2),
            0,
            self.cfg.timeouts.channel,
        )
        .await
        {
            Ok(_) => {
                enter(h, &mut self.state, State::Stopped);
                Ok(())
            }
            Err(Waited::Gone { .. }) => {
                enter(h, &mut self.state, State::Gone);
                Err(Error::Gone)
            }
            Err(Waited::TimedOut { timeout, .. }) if timeout.last.is_some_and(|v| v & 2 != 0) => {
                Err(Fault::Denied.into())
            }
            Err(e) => Err(e.into()),
        }
    }

    /// Record a captured fault and return it for client notification.
    /// Slave errors are recoverable after acknowledgment. The owner
    /// decides which client needs a reset.
    #[inline]
    pub fn on_irq<H: Diag + ?Sized>(&mut self, h: &H, snapshot: Result<Irq>) -> Result<Irq> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        let irq = snapshot.inspect_err(|e| {
            if *e == Error::Gone {
                enter(h, &mut self.state, State::Gone);
            }
        })?;
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if let Some(f) = irq.slave {
            self.last = Some(f);
            self.count = self.count.saturating_add(1);
        }
        Ok(irq)
    }
    /// Handle pending interrupts on the owner.
    #[inline]
    pub fn poll<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Irq> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.on_irq(h, take(&self.noc))
    }
}
