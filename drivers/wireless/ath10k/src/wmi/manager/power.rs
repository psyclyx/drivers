//! Target suspend and wake. All CE and HTT mappings remain live.
//! linux: ath10k_wait_for_suspend, ath10k_wow_enable,
//! ath10k_wow_wakeup, ath10k_snoc_hif_suspend and the WMI-TLV generators.
use super::{
    Controller, DmaBuffer, Engine, Feature, Hal, Management, Mmio, Result, Rx, Service, State,
    Wait, Workspace, htt,
};
use crate::{
    error::{BUSY, STATE},
    wmi::{
        event::Wake,
        ids::{cmd, id, tag},
        single,
    },
};
use hw::lifecycle::enter;

/// CE2 interrupt, routed as a wake source by the host.
pub const WAKE_ENGINE: Engine = Engine::Event;

impl Rx<'_> {
    // HTC can announce the wake before WMI. Peek only at the event
    // number here. The management owner still validates the payload.
    pub(crate) fn requests_wake(self) -> bool {
        match self {
            Self::InitialWake => true,
            Self::Wmi(bytes) => matches!(
                qca_fw::wmi::split(bytes),
                Ok((id::WOW_INITIAL_WAKEUP | id::WOW_WAKEUP_HOST, _))
            ),
            _ => false,
        }
    }
}

hw::flags! {
    /// SNOC WOW_ENABLE policy flags from Qualcomm wmi_unified.h.
    pub struct WowFlags(u32){
        /// Report initial wake via HTC.
        HTC_WAKE=3,"DO_HTC_WAKEUP";
        /// Entering system suspend.
        SYSTEM=5,"SYSTEM_SUSPEND_WOW";
        /// Modify DTIM while suspended.
        MOD_DTIM=6,"MOD_DTIM_ON_SYS_SUSPEND";
        /// Force DTIM while suspended.
        FORCED_DTIM=7,"FORCED_DTIM_ON_SYS_SUSPEND";
        /// Retain a digital pre-distortion lock.
        DPD_LOCK=8,"FORCED_DPD_LOCK";
        /// Extend the beacon interval progressively.
        TELESCOPIC_DTIM=9,"TELES_DTIM_ON_SYS_SUSPEND";
    }
}

/// Host-supplied WOW_ENABLE settings. Use the version supported by
/// the negotiated firmware. SNOC normally keeps the interface active.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WakePolicy {
    /// Allow firmware to pause the host bus.
    pub pause_interface: bool,
    /// Features requested during sleep.
    pub flags: WowFlags,
    /// Indicate queued TX work at resume.
    pub tx_pending: bool,
}

/// Target sleep policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sleep {
    /// PDEV_SUSPEND. The boolean requests interrupt disable, for
    /// example before a full remote shutdown.
    Target(bool),
    /// WOW_ENABLE after programming filters and triggers. SNOC
    /// leaves the host interface available for target wake.
    Wireless,
    /// WOW_ENABLE with explicit sleep and resume flags.
    Policy(WakePolicy),
    /// D0 wake-on-wireless for firmware advertising this alternative
    /// to the usual WOW_ENABLE path.
    D0,
}
impl Sleep {
    const fn command(self) -> u32 {
        match self {
            Self::Target(_) => cmd::PDEV_SUSPEND,
            Self::Wireless | Self::Policy(_) => cmd::WOW_ENABLE,
            Self::D0 => cmd::D0_WOW_ENABLE_DISABLE,
        }
    }
    fn suspend(self, out: &mut [u8]) -> Result<usize> {
        match self {
            Self::Target(disable) => single(
                out,
                cmd::PDEV_SUSPEND,
                tag::PDEV_SUSPEND_CMD,
                &[0, disable.into()],
            ),
            Self::Wireless => single(out, cmd::WOW_ENABLE, tag::WOW_ENABLE_CMD, &[1, 1, 0]),
            Self::Policy(policy) => {
                if policy.flags.0 & !0x3e8 != 0 {
                    return Err(crate::Invalid::Parameter.into());
                }
                single(
                    out,
                    cmd::WOW_ENABLE,
                    tag::WOW_ENABLE_CMD,
                    &[1, u32::from(!policy.pause_interface), policy.flags.0],
                )
            }
            Self::D0 => single(
                out,
                cmd::D0_WOW_ENABLE_DISABLE,
                tag::D0_WOW_ENABLE_DISABLE_CMD,
                &[1],
            ),
        }
    }
    fn resume(self, out: &mut [u8]) -> Result<usize> {
        match self {
            Self::Target(_) => single(out, cmd::PDEV_RESUME, tag::PDEV_RESUME_CMD, &[0]),
            Self::D0 => single(
                out,
                cmd::D0_WOW_ENABLE_DISABLE,
                tag::D0_WOW_ENABLE_DISABLE_CMD,
                &[0],
            ),
            Self::Wireless | Self::Policy(_) => single(
                out,
                cmd::WOW_HOSTWAKEUP_FROM_SLEEP,
                tag::WOW_HOSTWAKEUP_FROM_SLEEP_CMD,
                &[u32::from(matches!(
                    self,
                    Self::Policy(WakePolicy {
                        tx_pending: true,
                        ..
                    })
                ))],
            ),
        }
    }
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    // A missing target cannot be resumed or quiesced. Retain the DMA
    // bindings for isolation, just as after a lost wake_pending probe.
    fn sleep_result<T>(&mut self, h: &(impl Hal + ?Sized), result: Result<T>) -> Result<T> {
        if matches!(result, Err(crate::Error::Gone)) {
            self.removed(h);
        }
        result
    }
}

impl Management {
    /// Requested sleep mode, from command publication to completed resume.
    pub const fn sleeping(&self) -> Option<Sleep> {
        self.sleep
    }
    /// Most recent host wake notification.
    pub const fn wake(&self) -> Option<Wake> {
        self.wake
    }

    /// Drain the CE source rings and put the target to sleep. First
    /// deliver all outstanding HTT and management TX completions and
    /// stop any active scan. A busy owner remains running. For wireless
    /// wake, check [`Controller::wake_pending`] after the handshake
    /// before arming [`WAKE_ENGINE`] in the host interrupt controller.
    /// Re-enter to continue a cancelled wait.
    /// Any queued CE2 indications, including an earlier untagged
    /// suspend result, are delivered before a new request is posted.
    /// A continuously refilling CE2 returns `Invalid::Busy`. A `Gone`
    /// error from hardware or the observer retires this session.
    pub async fn suspend<M: Mmio, D: DmaBuffer, const N: usize>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Hal + ?Sized),
        mode: Sleep,
        data: &htt::Data<D, N>,
        io: &mut Workspace<'_>,
        mut deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<()> {
        c.check_owner(self.session)?;
        c.check_data(data)?;
        io.check(20)?;
        if c.state == State::Running && self.sleep.is_none() {
            match mode {
                Sleep::Wireless | Sleep::Policy(_) => self.services.require(Feature::Wake)?,
                Sleep::D0 => self.services.require(Feature::D0)?,
                Sleep::Target(_) => {}
            }
            if !data.active()
                || data.pending() != 0
                || c.wdi.is_some_and(crate::wdi::Lease::busy)
                || self.outstanding() != 0
                || self.pending.is_some()
                || self.scan.is_some()
                || self.spectral.is_some()
            {
                return Err(BUSY);
            }
            let drained = c.drain(h).await;
            c.sleep_result(h, drained)?;
            let flushed = self.flush_notifications(c, h, io.rx, &mut deliver);
            c.sleep_result(h, flushed)?;
            let n = mode.suspend(io.tx)?;
            let sent = c
                .send_wait(h, Service::Wmi, &io.tx[..n], io.rx, |msg| {
                    self.observe(msg)?;
                    deliver(msg)
                })
                .await;
            c.sleep_result(h, sent)?;
            self.sleep = Some(mode);
            self.resume_sent = false;
            self.d0_ack = false;
            self.wake = None;
            c.wake_seen = false;
            enter(h, &mut c.state, State::Suspending);
        } else if c.state != State::Suspending || self.sleep != Some(mode) {
            return Err(STATE);
        }
        let bound = if matches!(mode, Sleep::Target(_)) {
            c.cfg.timeouts.suspend
        } else {
            c.cfg.timeouts.barrier
        };
        let rejected = c
            .wait_control(h, io.rx, Wait::Suspend, bound, |msg| match msg {
                Rx::Suspended => Ok(Some(None)),
                Rx::SuspendRejected(reason) => Ok(Some(Some(reason))),
                _ => {
                    self.observe(msg)?;
                    deliver(msg)?;
                    Ok(None)
                }
            })
            .await;
        if let Some(code) = c.sleep_result(h, rejected)? {
            // linux: htc_recv.c, HTC_MSG_NACK_SUSPEND. The target
            // stayed awake and the host can retry after recovery.
            self.sleep = None;
            enter(h, &mut c.state, State::Running);
            return Err(crate::Fault::Rejected(mode.command(), u32::from(code)).into());
        }
        enter(h, &mut c.state, State::Suspended);
        Ok(())
    }

    // HTC suspend completion and refusal have no transaction ID.
    // Empty CE2 before posting. Return busy if the target refills it
    // faster than one ring can be serviced.
    fn flush_notifications<M: Mmio, D: DmaBuffer>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Hal + ?Sized),
        scratch: &mut [u8],
        deliver: &mut impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<()> {
        for _ in 0..c.cfg.depths.entries(WAKE_ENGINE) {
            let Some(msg) = c.poll_engine(h, WAKE_ENGINE, scratch)? else {
                return Ok(());
            };
            self.observe(msg)?;
            deliver(msg)?;
        }
        Err(BUSY)
    }

    /// With the bus restored and the host wake route disarmed, resume
    /// the target. For wireless wake, wait for WOW_WAKEUP_HOST including
    /// a notification received while reclaiming credits. A `Gone`
    /// error from hardware or the observer retires this session.
    pub async fn resume<M: Mmio, D: DmaBuffer>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Hal + ?Sized),
        io: &mut Workspace<'_>,
        mut deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<Option<Wake>> {
        c.check_owner(self.session)?;
        io.check(12)?;
        let mode = self.sleep.ok_or(STATE)?;
        if !matches!(c.state, State::Suspended | State::Resuming) {
            return Err(STATE);
        }
        if !self.resume_sent {
            let n = mode.resume(io.tx)?;
            // The transport is active while acquiring credit for resume.
            if c.state == State::Suspended {
                enter(h, &mut c.state, State::Resuming);
            }
            let r = c
                .send_control(h, Service::Wmi, &io.tx[..n], io.rx, |msg| {
                    self.observe(msg)?;
                    deliver(msg)
                })
                .await;
            if let Err(e) = c.sleep_result(h, r) {
                if c.state == State::Resuming {
                    enter(h, &mut c.state, State::Suspended);
                }
                return Err(e);
            }
            self.resume_sent = true;
        }
        let acknowledged = |owner: &Self| match mode {
            Sleep::Wireless | Sleep::Policy(_) => owner.wake.is_some(),
            Sleep::D0 => owner.d0_ack,
            Sleep::Target(_) => true,
        };
        if !acknowledged(self) {
            let wake = c
                .wait_control(h, io.rx, Wait::Resume, c.cfg.timeouts.barrier, |msg| {
                    self.observe(msg)?;
                    deliver(msg)?;
                    Ok(acknowledged(self).then_some(()))
                })
                .await;
            c.sleep_result(h, wake)?;
        }
        let drained = c.drain_control(h).await;
        c.sleep_result(h, drained)?;
        self.sleep = None;
        enter(h, &mut c.state, State::Running);
        Ok(self.wake)
    }
}
