//! Per-power-domain programming and live status.
//! linux: exynos-btsopsgs.c and bts_pd_sync in exynos-bts.c.
use crate::{
    Config, Error, Fault, Invalid, Ip, Latency, Limits, Pair, Result, Sci, Unsupported, Urgent,
    regs::{
        AXQOS_BYPASS, AXQOS_ONOFF, AXQOS_VAL, BLOCKING_EN, CON, CORE_QOS, CORE_QOS_EN,
        EX_QURGENT_EN, QMAX_THRESHOLD_R, QMAX_THRESHOLD_W, QURGENT_EN, RBLK_UPPER, RBLK_UPPER_BUSY,
        RBLK_UPPER_FULL, RBLK_UPPER_MAX, RCON, SCI_CTRL, SCI_MO, SMC_SCHEDCTL_BUNDLE_CTRL4,
        TH_HIGH_R_0, TH_HIGH_W_0, TH_IMM_R_0, TH_IMM_W_0, TIMEOUT_R0, TIMEOUT_W0, VC, WBLK_UPPER,
        WBLK_UPPER_BUSY, WBLK_UPPER_FULL, WBLK_UPPER_MAX, WCON,
    },
};
use hw::{Diag, Mmio, lifecycle::enter, mmio::Reg};
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

// All control writes complete before the next setting takes effect.
fn verify(r: Reg<u32>, value: u32, expected: u32, mask: u32) -> Result<()> {
    if (value ^ expected) & mask == 0 {
        Ok(())
    } else {
        Err(Error::Device(Fault::Latch(r.offset)))
    }
}
fn update(m: &impl Mmio, r: Reg<u32>, mask: u32, value: u32) -> Result<()> {
    let bits = (read(m, r)? & !mask) | (value & mask);
    m.write(r, bits);
    verify(r, read(m, r)?, value, mask)
}
// All ones is a valid payload for TIMEOUT and both maximum fields.
// A read of CON distinguishes it from a lost aperture.
fn payload(m: &impl Mmio, r: Reg<u32>, value: u32) -> Result<()> {
    m.write(r, value);
    let got = m.read(r);
    if got == u32::MAX {
        read(m, CON)?;
    }
    verify(r, got, value, u32::MAX)
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No power assumed.
    Attached,
    /// Updating priorities.
    Configuring,
    /// Current policy applied.
    Running,
    /// No MMIO until start.
    Suspended,
    /// Replay after restoring access.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Configuring => Configured,
        Running => Running,
        Suspended => Stopped,
        Failed => Failed,
    }
}
/// Exclusive controller for one IP, TREX, SCI, SMC, BUSC or internal bank.
pub struct Controller<'a, M> {
    base: M,
    core: Option<M>,
    cfg: Config<'a>,
    scenario: usize,
    latency: Latency,
    vc: Option<u32>,
    state: State,
}
impl<'a, M: Mmio> Controller<'a, M> {
    /// Attach without accessing registers. Use `with_core` for separate SCI QoS.
    pub const fn new(base: M, cfg: Config<'a>) -> Self {
        Self {
            base,
            core: None,
            cfg,
            scenario: 0,
            latency: Latency::NONE,
            vc: None,
            state: State::Attached,
        }
    }
    /// Optional 8-byte SCI priority window.
    pub fn with_core(mut self, core: M) -> Result<Self> {
        if !matches!(self.cfg, Config::Sci(_)) || self.state != State::Attached {
            return Err(Error::Invalid(Invalid::Configuration));
        }
        self.core = Some(core);
        Ok(self)
    }
    /// Live or suspended.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Selected index, including a deferred request.
    pub const fn scenario(&self) -> usize {
        self.scenario
    }
    fn check(&self) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }
    fn validate(&self, n: usize) -> Result<()> {
        match self.cfg {
            Config::Ip(rows) if n >= rows.len() => Err(Error::Invalid(Invalid::Scenario)),
            Config::Sci(rows) if n >= rows.len() => Err(Error::Invalid(Invalid::Scenario)),
            Config::Sci(rows)
                if self.core.is_none() && rows.iter().flatten().any(|v| v.qos.is_some()) =>
            {
                Err(Error::Invalid(Invalid::Configuration))
            }
            _ => Ok(()),
        }
    }
    /// Program initial values after power-up or replay after reset.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.validate(self.scenario)?;
        self.apply(h, true)
    }
    /// Mark a pending power loss. No final access to the bank.
    pub fn suspend(&mut self, h: &(impl Diag + ?Sized)) {
        enter(h, &mut self.state, State::Suspended);
    }
    /// Change the scenario and latency bound in a single update.
    /// Suspended and attached devices only record the desired state.
    pub fn select(
        &mut self,
        h: &(impl Diag + ?Sized),
        scenario: usize,
        latency: Latency,
    ) -> Result<()> {
        self.validate(scenario)?;
        if self.state == State::Failed {
            return Err(Error::Invalid(Invalid::State));
        }
        if self.scenario == scenario && self.latency == latency {
            return Ok(());
        }
        self.scenario = scenario;
        self.latency = latency;
        if self.state == State::Running {
            self.apply(h, false)
        } else {
            Ok(())
        }
    }
    fn apply(&mut self, h: &(impl Diag + ?Sized), init: bool) -> Result<()> {
        enter(h, &mut self.state, State::Configuring);
        let r = self.program(init);
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }
    fn program(&self, init: bool) -> Result<()> {
        let m = &self.base;
        match self.cfg {
            Config::Ip(rows) => {
                if let Some(ip) = rows[self.scenario].or(rows[0]) {
                    set_ip(m, ip.effective(self.latency))?;
                }
            }
            Config::Sci(rows) => {
                if let Some(sci) = rows[self.scenario].or(rows[0]) {
                    if let (Some(q), Some(level)) = (&self.core, sci.core()) {
                        update(q, CORE_QOS_EN, 1, u32::from(level != 0))?;
                        update(q, CORE_QOS, 15, level)?;
                    }
                    update(m, SCI_MO, u32::MAX, sci.ports())?;
                }
            }
            Config::Trex if init => {
                // linux: init_trexbts ORs in the class thresholds.
                update(m, SCI_CTRL, 0x0b07_0000, 0x0b07_0000)?;
                for r in [TH_IMM_R_0, TH_IMM_W_0] {
                    update(m, r, u32::MAX, 0x1010_1010)?;
                }
                for r in [TH_HIGH_R_0, TH_HIGH_W_0] {
                    update(m, r, u32::MAX, 0x0808_0808)?;
                }
            }
            Config::Smc(q) if init => {
                let value = u32::from(q.read.min(63)) << 24 | u32::from(q.write.min(63)) << 16;
                update(m, SMC_SCHEDCTL_BUNDLE_CTRL4, 0x3f3f_0000, value)?;
            }
            Config::Busc(q) if init => {
                update(m, QMAX_THRESHOLD_R, 0xffff, u32::from(q.read))?;
                update(m, QMAX_THRESHOLD_W, 0xffff, u32::from(q.write))?;
            }
            Config::Internal if init => {
                if let Some(value) = self.vc {
                    update(m, VC, u32::MAX, value)?;
                } else {
                    read(m, VC)?;
                }
            }
            _ => (),
        }
        Ok(())
    }
    /// Assign internal virtual channels. All ones is reserved for removal.
    pub fn set_vc(&mut self, h: &(impl Diag + ?Sized), value: u32) -> Result<()> {
        if !matches!(self.cfg, Config::Internal) {
            return Err(Error::Unsupported(Unsupported::Bank));
        }
        if value == u32::MAX {
            return Err(Error::Invalid(Invalid::Configuration));
        }
        self.check()?;
        self.vc = Some(value);
        self.apply(h, true)
    }
    /// Current internal channel map.
    pub fn vc(&self) -> Result<u32> {
        if !matches!(self.cfg, Config::Internal) {
            return Err(Error::Unsupported(Unsupported::Bank));
        }
        self.check()?;
        read(&self.base, VC)
    }
    /// Read live IP controls. The driver programs identical values to all
    /// four channels, and reports channel zero as in get_ipbts_urgent.
    pub fn ip(&self) -> Result<Ip> {
        if !matches!(self.cfg, Config::Ip(_)) {
            return Err(Error::Unsupported(Unsupported::Bank));
        }
        self.check()?;
        let m = &self.base;
        let r = read(m, RCON)?;
        let w = read(m, WCON)?;
        let qos = (r & w & AXQOS_BYPASS != 0)
            .then_some(Pair { read: r, write: w }.map(|v| ((v >> AXQOS_VAL) & 15) as u8));
        let outstanding = Pair {
            read: read(m, RBLK_UPPER)? as u16,
            write: read(m, WBLK_UPPER)? as u16,
        };
        let blocking = if r & w & BLOCKING_EN != 0 {
            let get = |full, busy, max| {
                let x = m.read::<u32>(max);
                Ok::<_, Error>(Limits {
                    full: read(m, full)? as u16,
                    busy: read(m, busy)? as u16,
                    max: [x as u16, (x >> 16) as u16],
                })
            };
            Some(Pair {
                read: get(RBLK_UPPER_FULL, RBLK_UPPER_BUSY, RBLK_UPPER_MAX)?,
                write: get(WBLK_UPPER_FULL, WBLK_UPPER_BUSY, WBLK_UPPER_MAX)?,
            })
        } else {
            None
        };
        let threshold = Pair {
            read: m.read(TIMEOUT_R0) as u8,
            write: m.read(TIMEOUT_W0) as u8,
        };
        let ctrl = read(m, CON)?;
        let urgent = Urgent {
            enabled: ctrl & QURGENT_EN != 0,
            external: ctrl & EX_QURGENT_EN != 0,
            threshold,
        };
        Ok(Ip {
            qos,
            outstanding,
            urgent,
            blocking,
        })
    }
    /// Port one and core priority readback.
    pub fn sci(&self) -> Result<Sci> {
        if !matches!(self.cfg, Config::Sci(_)) {
            return Err(Error::Unsupported(Unsupported::Bank));
        }
        self.check()?;
        let v = read(&self.base, SCI_MO)?;
        let qos = if let Some(m) = &self.core {
            let q = if read(m, CORE_QOS_EN)? & 1 != 0 {
                read(m, CORE_QOS)? as u8
            } else {
                0
            };
            Some(Pair {
                read: (q >> 2) & 3,
                write: q & 3,
            })
        } else {
            None
        };
        Ok(Sci {
            outstanding: Pair {
                read: (v >> 16) as u8,
                write: (v >> 24) as u8,
            },
            qos,
        })
    }
}
// linux: set_ipbts_qos, set_ipbts_mo, set_ipbts_urgent, set_ipbts_blocking.
fn set_ip(m: &impl Mmio, ip: Ip) -> Result<()> {
    if let Some(p) = ip.qos {
        for (r, v) in [(RCON, p.read), (WCON, p.write)] {
            update(
                m,
                r,
                AXQOS_BYPASS | (15 << AXQOS_VAL),
                AXQOS_BYPASS | (u32::from(v) << AXQOS_VAL),
            )?;
        }
        update(m, CON, AXQOS_ONOFF, AXQOS_ONOFF)?;
    } else {
        for r in [RCON, WCON] {
            update(m, r, AXQOS_BYPASS, 0)?;
        }
    }
    update(m, RBLK_UPPER, 0xffff, u32::from(ip.outstanding.read))?;
    update(m, WBLK_UPPER, 0xffff, u32::from(ip.outstanding.write))?;
    let p = ip.urgent;
    payload(m, TIMEOUT_R0, u32::from_le_bytes([p.threshold.read; 4]))?;
    payload(m, TIMEOUT_W0, u32::from_le_bytes([p.threshold.write; 4]))?;
    let value =
        (if p.enabled { QURGENT_EN } else { 0 }) | (if p.external { EX_QURGENT_EN } else { 0 });
    update(m, CON, QURGENT_EN | EX_QURGENT_EN, value)?;
    if let Some(Pair { read: r, write: w }) = ip.blocking {
        for (a, b, x, y) in [
            (RBLK_UPPER_FULL, WBLK_UPPER_FULL, r.full, w.full),
            (RBLK_UPPER_BUSY, WBLK_UPPER_BUSY, r.busy, w.busy),
        ] {
            update(m, a, 0xffff, u32::from(x))?;
            update(m, b, 0xffff, u32::from(y))?;
        }
        payload(m, RBLK_UPPER_MAX, r.maxima())?;
        payload(m, WBLK_UPPER_MAX, w.maxima())?;
    }
    for r in [RCON, WCON] {
        update(m, r, BLOCKING_EN, u32::from(ip.blocking.is_some()))?;
    }
    Ok(())
}
