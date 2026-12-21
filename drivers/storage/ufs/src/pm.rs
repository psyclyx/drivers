//! Explicit suspend and resume of an embedded host on a legacy list.
//!
//! Linux `drivers/scsi/ufs/ufshcd.c`, `ufshcd_suspend`, `ufshcd_resume`,
//! `ufshcd_set_dev_pwr_mode` and `ufshcd_link_state_transition`.
//!
//! Exclude new submissions, interrupt processing and external key updates
//! throughout a [`Session`]. Drain every tag first. The session holds all the
//! queues, including both command slots, through each await. Keep power,
//! mappings and descriptors live if the task is cancelled. Consult
//! [`Phase`] before continuing. The session reconciles cancelled resource
//! requests via [crate::platform::Resources::recover] before continuing.
//!
//! The caller owns policy, device rails, HCI clocks, interconnect paths
//! outside the host provider and scheduling a wake to recheck maintenance.
//! Runtime sleep keeps the host, PHY register context and key state
//! powered. [crate::qcom::RuntimePhy] selects analogue retention. System suspend
//! permits power removal **only** at [`Phase::Suspended`]. Supply clocks,
//! resources and the secure provider again before resume or recovery.

use crate::{
    Controller, DevCmdSlot, DeviceInfo, Error, Fault, Invalid, LinkState, Result, State, TaskList,
    TransferList, Transport,
    maintenance::{Background, BoosterAction, Events, FLUSH_THRESHOLD, WriteBooster},
    platform::Platform,
    service::{Power, Slot},
};
use core::future::{Future, ready};
use hw::{DmaBuffer, Hal, Mmio};

/// Additional effects of runtime sleep and complete power removal.
/// Sealed through [`Platform`]. Ordinary Hibern8 clock changes do not park
/// lane clocks. Applications use [`Session`] to sequence these operations.
pub trait Embedded<H: Hal + ?Sized>: Platform<H> {
    /// Restore access to the HCI registers before a cold start or reset.
    fn access<M: Mmio>(_c: &mut Controller<M, Self>) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
    /// Release or restore runtime resources with the link in Hibern8.
    fn park<M: Mmio>(
        _c: &mut Controller<M, Self>,
        _h: &H,
        _parked: bool,
    ) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
    /// Stop a drained host, assert device reset and release its resources.
    fn shutdown<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> impl Future<Output = Result<()>>;
}

/// Requested power policy for one suspend/resume cycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Target {
    /// Request Sleep with the link in Hibern8 (PM level 3).
    /// Pending background work can keep the device active (level 1).
    Sleep {
        /// Permit automatic BKOPS during sleep using this threshold.
        /// Pass `None` to temporarily disable it.
        background: Option<Background>,
        /// Check this managed buffer for flush pressure. Configure
        /// Hibern8 flushing before the session. A worn buffer is disabled.
        booster: Option<WriteBooster>,
    },
    /// Request PowerDown and stop the host (PM level 5).
    PowerDown,
}

impl Target {
    /// Sleep without automatic work. Use only when the device does
    /// not require power for a WriteBooster flush.
    pub const SLEEP: Self = Self::Sleep {
        background: None,
        booster: None,
    };
}

/// Device condition and the reasons for retaining VCC during Hibern8.
/// The other device supplies remain subject to the platform's limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Suspended {
    /// Accepted START STOP condition, or Active when avoiding sleep.
    pub device: Power,
    /// Automatic background operations need power.
    pub background: bool,
    /// Result of the optional WriteBooster check.
    pub booster: Option<BoosterAction>,
}

impl Suspended {
    fn decide(target: Target, background: bool, booster: Option<BoosterAction>) -> Self {
        let device = match target {
            Target::PowerDown => Power::PowerDown,
            Target::Sleep { .. } if background || booster == Some(BoosterAction::Flush) => {
                Power::Active
            }
            Target::Sleep { .. } => Power::Sleep,
        };
        Self {
            device,
            background,
            booster,
        }
    }

    /// Keep the device fully powered and recheck later.
    #[must_use]
    pub const fn keep_vcc(self) -> bool {
        matches!(self.device, Power::Active)
    }
}

/// Progress survives a timeout or a dropped future.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Flush and maintenance. Retry suspend, or resume to abandon the
    /// request. A pending DMA command requires [`Session::recover`].
    Prepare,
    /// Link in Hibern8. Retry the provider or resume to unwind.
    Park,
    /// The caller can now apply the selected power policy.
    Suspended,
    /// Restoring retained resources. Retry resume or recover with
    /// a full reset if the PHY can no longer lock.
    Unpark,
    /// Restoring the original background policy. Retry resume unless
    /// there is a pending command.
    Restore,
    /// A device, link or host transition may have taken effect. Only
    /// [`Session::recover`] can proceed. Never repeat an ambiguous command.
    Reset,
    /// Active, with no borrowed DMA commands left pending.
    Complete,
}

/// Resources from a single initialized host. Task management may use a
/// different MMIO view for its nexus register.
pub struct Ports<'a, M: Mmio, P, D, TM = M> {
    /// Controller and its resource provider.
    pub host: &'a mut Controller<M, P>,
    /// Legacy transfer list.
    pub list: &'a mut TransferList<M, D>,
    /// Reserved query command slot.
    pub dev: &'a mut DevCmdSlot<D>,
    /// Task management list.
    pub tasks: &'a mut TaskList<TM, D>,
    /// Service commands on a regular tag.
    pub service: &'a mut Slot<D>,
    /// Device snapshot. Refreshed on a cold start.
    pub info: &'a mut DeviceInfo,
}

#[derive(Clone, Copy)]
struct Policy {
    automatic: bool,
    urgent: bool,
}

/// One exclusive suspend/resume cycle. Finish the cycle before returning
/// the queues to I/O. The caller owns recovery if abandoning the session.
#[must_use]
pub struct Session<'a, M: Mmio, P, D, TM = M> {
    ports: Ports<'a, M, P, D, TM>,
    dirty: &'a [u8],
    target: Target,
    phase: Phase,
    original: Option<Policy>,
    condition: Option<Suspended>,
    reset: bool,
}

fn validate(luns: &[u8], limit: u8) -> Result<()> {
    let mut seen = 0u32;
    for &lun in luns {
        if lun >= limit || lun >= 32 || seen & (1 << lun) != 0 {
            return Err(Invalid::Unit(lun).into());
        }
        seen |= 1 << lun;
    }
    Ok(())
}

impl<M: Mmio, P, D: DmaBuffer, TM: Mmio> Ports<'_, M, P, D, TM> {
    fn drained(&self) -> Result<()> {
        let c = &self.host;
        if c.state() != State::Operational
            || c.link() != LinkState::Active
            || c.errors().pending()
            || !self.list.is_running()
            || !self.tasks.is_running()
        {
            return Err(Invalid::LinkState.into());
        }
        if !self.list.is_idle()
            || self.list.in_flight() != 0
            || self.tasks.outstanding() != 0
            || self.dev.pending().is_some()
            || self.service.pending().is_some()
            || self.list.kdn_pending().is_some()
            || self.list.ice_pending().is_some()
        {
            return Err(Fault::Busy.into());
        }
        c.idle_lists()
    }

    // A stopped controller can no longer own a DMA descriptor.
    fn retire(&mut self) -> Result<()> {
        self.list.on_stop();
        self.tasks.abort_all();
        self.tasks.set_running(false);
        self.dev.forget();
        self.service.retire(self.list)
    }
}

impl<'a, M: Mmio, P, D: DmaBuffer, TM: Mmio> Session<'a, M, P, D, TM> {
    /// Start with the device active. Include every dirty normal LU once.
    /// The caller chooses the set of enabled units, including any boot LU.
    /// The empty slice means all caches have already been synchronized.
    pub fn new(ports: Ports<'a, M, P, D, TM>, target: Target, dirty: &'a [u8]) -> Result<Self> {
        validate(dirty, ports.info.geometry.max_lu_supported().unwrap_or(0))?;
        ports.drained()?;
        Ok(Self {
            ports,
            dirty,
            target,
            phase: Phase::Prepare,
            original: None,
            condition: None,
            reset: false,
        })
    }

    /// Current transition.
    #[must_use]
    pub const fn phase(&self) -> Phase {
        self.phase
    }

    /// A service or query descriptor cannot yet be reused.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.ports.service.pending().is_some() || self.ports.dev.pending().is_some()
    }

    /// The host was stopped or reinitialized. Re-establish volatile
    /// feature settings and managed ICE keys before dispatching requests.
    #[must_use]
    pub const fn restarted(&self) -> bool {
        self.reset
    }

    async fn prepare<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Suspended> {
        let p = &mut self.ports;
        p.drained()?;
        for &lun in self.dirty {
            p.service.flush(p.host, h, p.list, lun).await?;
        }
        let mut m = p.host.maintenance(h, p.dev, p.list, p.info)?;
        let (mut policy, buffer) = match self.target {
            Target::Sleep {
                background,
                booster,
            } => (background, booster),
            Target::PowerDown => (None, None),
        };
        let booster = if let Some(buffer) = buffer {
            Some(m.service_booster(buffer, FLUSH_THRESHOLD).await?)
        } else {
            None
        };
        let automatic = m.auto_bkops().await?;
        let mut background = false;
        if automatic || policy.is_some() || self.original.is_some() {
            let events = m.exceptions().await?;
            // Save the pre-suspend policy only once, even if interrupted
            // between updating the flag and changing its exception mask.
            self.original.get_or_insert(Policy {
                automatic,
                urgent: events.enabled.contains(Events::URGENT_BKOPS),
            });
            if let Some(state) = &mut policy {
                background = m.service_bkops(state, events.active()).await?;
            } else {
                m.set_auto_bkops(false).await?;
            }
        }
        Ok(Suspended::decide(self.target, background, booster))
    }

    /// Flush dirty caches and close the link. On failure keep all resources
    /// powered. Inspect [`Self::phase`] and [`Self::pending`] before retry.
    pub async fn suspend<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Suspended>
    where
        P: Embedded<H>,
    {
        self.ports.host.recover_resources(h).await?;
        if self.phase == Phase::Prepare {
            let decision = self.prepare(h).await?;
            self.ports.drained()?;
            self.condition = Some(decision);
            self.phase = Phase::Reset;
            let p = &mut self.ports;
            if !decision.keep_vcc() {
                // START STOP UNIT can take effect before a lost reply
                // or cancellation. Treat the device as possibly asleep
                // for ufshcd_link_startup's second handshake on reset.
                p.host.set_device_active(false);
                p.service
                    .set_power(p.host, h, p.list, decision.device)
                    .await?;
            }
            p.host.hibern8_enter(h).await?;
            if self.target == Target::PowerDown {
                P::shutdown(p.host, h).await?;
                p.retire()?;
                self.reset = true;
                self.phase = Phase::Suspended;
            } else {
                self.phase = Phase::Park;
            }
        }
        if self.phase == Phase::Park {
            P::park(self.ports.host, h, true).await?;
            self.phase = Phase::Suspended;
        }
        if self.phase != Phase::Suspended {
            return Err(Invalid::LinkState.into());
        }
        self.condition.ok_or_else(|| Invalid::LinkState.into())
    }

    async fn restore<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        let p = &mut self.ports;
        p.drained()?;
        if let Some(policy) = self.original {
            let mut m = p.host.maintenance(h, p.dev, p.list, p.info)?;
            m.set_auto_bkops(policy.automatic).await?;
            // set_auto_bkops enforces the usual complementary mask.
            // Some clients deliberately override this one bit.
            if policy.urgent == policy.automatic {
                let urgent = Events::URGENT_BKOPS;
                let none = Events::NONE;
                let (set, clear) = if policy.urgent {
                    (urgent, none)
                } else {
                    (none, urgent)
                };
                m.set_events(set, clear).await?;
            }
        }
        self.phase = Phase::Complete;
        Ok(())
    }

    async fn restart<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()>
    where
        P: Embedded<H>,
    {
        self.phase = Phase::Reset;
        self.reset = true;
        let p = &mut self.ports;
        *p.info = p.host.bring_up(h, p.list, p.dev, p.tasks).await?;
        self.phase = Phase::Restore;
        self.restore(h).await
    }

    /// Resume from sleep or power-down. In Prepare or Park this
    /// abandons the suspend request and restores the prior policy.
    pub async fn resume<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()>
    where
        P: Embedded<H>,
    {
        self.ports.host.recover_resources(h).await?;
        match self.phase {
            Phase::Suspended if self.target == Target::PowerDown => {
                P::access(self.ports.host).await?;
                return self.restart(h).await;
            }
            Phase::Prepare | Phase::Restore => self.phase = Phase::Restore,
            Phase::Park | Phase::Suspended | Phase::Unpark => {
                self.phase = Phase::Unpark;
                let p = &mut self.ports;
                P::park(p.host, h, false).await?;
                self.phase = Phase::Reset;
                p.host.hibern8_exit(h).await?;
                if self.condition.is_some_and(|s| !s.keep_vcc()) {
                    p.service
                        .set_power(p.host, h, p.list, Power::Active)
                        .await?;
                    p.host.set_device_active(true);
                }
                self.phase = Phase::Restore;
            }
            Phase::Complete | Phase::Reset => return Err(Invalid::LinkState.into()),
        }
        self.restore(h).await
    }

    /// Resolve an interrupted DMA or ambiguous transition with a full
    /// host reset. No command is assumed complete or replayed. Retire
    /// descriptors only after confirming HCE stopped. On removal the
    /// caller must externally isolate the DMA master before reclamation.
    /// From [Phase::Unpark] this allows a cold restart when retained
    /// PHY context failed. Supply full power and clocks first.
    /// A failed suspend must start a fresh cycle with all original dirty
    /// LUs after this operation succeeds.
    pub async fn recover<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()>
    where
        P: Embedded<H>,
    {
        if !matches!(
            self.phase,
            Phase::Reset | Phase::Prepare | Phase::Restore | Phase::Unpark
        ) {
            return Err(Invalid::LinkState.into());
        }
        self.phase = Phase::Reset;
        let p = &mut self.ports;
        p.host.recover_resources(h).await?;
        P::access(p.host).await?;
        if p.host.hcs_gone() {
            return Err(Error::Gone);
        }
        p.host.stop(h).await?;
        p.retire()?;
        p.host.errors = crate::eh::ErrorState::default();
        self.restart(h).await
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(5)]
fn each_flush_selects_a_distinct_regular_lu() {
    let units: [u8; 3] = kani::any();
    let limit = if kani::any() { 8 } else { 32 };
    let [a, b, c] = units;
    assert_eq!(
        validate(&units, limit).is_ok(),
        a < limit && b < limit && c < limit && a != b && a != c && b != c
    );
}

#[cfg(kani)]
#[kani::proof]
fn pending_work_blocks_runtime_sleep() {
    let cold: bool = kani::any();
    let background: bool = kani::any();
    let booster = match kani::any::<u8>() {
        0 => Some(BoosterAction::Idle),
        1 => Some(BoosterAction::Flush),
        2 => Some(BoosterAction::Worn),
        _ => None,
    };
    let target = if cold {
        Target::PowerDown
    } else {
        Target::SLEEP
    };
    let result = Suspended::decide(target, background, booster);
    assert_eq!(
        result.keep_vcc(),
        !cold && (background || matches!(booster, Some(BoosterAction::Flush)))
    );
    assert_eq!(result.device == Power::PowerDown, cold);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        DevQuirks,
        platform::{Limits, Series},
        qcom::{Config, Rates},
        wire::desc::{DeviceDesc, GeometryDesc},
    };
    use hw::{
        BusAddr, NopHal,
        dma::HostDma,
        testing::{PresetMmio, ZeroMmio},
    };
    use proptest::prelude::*;
    use std::vec;

    proptest! {
        #![proptest_config(ProptestConfig{failure_persistence:None,..ProptestConfig::default()})]
        #[test]
        fn reject_duplicates_or_invalid_luns(luns in prop::collection::vec(0u8..40,0..40),large:bool){
            let limit=if large{32}else{8};
            let mut sorted=luns.clone();
            sorted.sort_unstable();
            sorted.dedup();
            prop_assert_eq!(validate(&luns,limit).is_ok(),luns.len()==sorted.len()&&sorted.iter().all(|&x|x<limit));
        }
    }

    #[test]
    fn suspend_resume_and_reset_futures_are_send_and_bounded() {
        fn check<F: Send>(f: &F) {
            assert!(size_of_val(f) < 16384, "{}", size_of_val(f));
        }
        let regs = PresetMmio(&[(0, 0x0007_001f), (0xe4, 0x3000_0000)]);
        let cfg = Config::qmp_v3(
            Rates {
                core: 180_000_000,
                unipro: 150_000_000,
            },
            Limits {
                lanes: 1,
                hs_gear: 3,
                series: Series::B,
            },
        );
        let mut host = Controller::new_qcom(regs, ZeroMmio, |_| Ok(()), cfg).unwrap();
        let buf = |n| HostDma::new(vec![0; n], BusAddr(0x10_0000));
        let lc = host.list_config(4).unwrap();
        let mut list =
            TransferList::new(lc, regs, buf(lc.utrl_bytes()), buf(lc.ucd_bytes())).unwrap();
        let mut tasks = TaskList::new(
            host.nutmrs(),
            host.quirks(),
            regs,
            buf(crate::utmrl_bytes(host.nutmrs())),
        )
        .unwrap();
        let mut dev = host.dev_cmd_slot(buf(2048)).unwrap();
        let mut service = Slot::new(buf(512));
        let mut info = DeviceInfo {
            device: DeviceDesc::default(),
            geometry: GeometryDesc::default(),
            model: [0; 32],
            model_len: 0,
            quirks: DevQuirks::NONE,
            power_on_wp: false,
        };
        host.state = State::Operational;
        host.link = LinkState::Active;
        list.set_running(true);
        tasks.set_running(true);
        let ports = Ports {
            host: &mut host,
            list: &mut list,
            tasks: &mut tasks,
            dev: &mut dev,
            service: &mut service,
            info: &mut info,
        };
        let mut pm = Session::new(ports, Target::SLEEP, &[0]).unwrap();
        let h = NopHal::new();
        check(&pm.suspend(&h));
        check(&pm.resume(&h));
        check(&pm.recover(&h));
    }
}
