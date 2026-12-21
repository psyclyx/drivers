//! UFS device regulator ordering and low-power policy.
//!
//! Linux drivers/scsi/ufs/ufshcd.c and drivers/ufs/core/ufshcd.c,
//! `ufshcd_setup_vreg`, `ufshcd_vreg_set_lpm` and `ufshcd_vreg_set_hpm`.
//!
//! Bring up the host supplies and clocks externally, then [Supplies::activate]
//! before device initialization. While active, obtain a [Policy] using
//! [crate::maintenance::Maintenance::supply_policy]. After a successful
//! [crate::pm::Session::suspend], pass its [Suspended] result to
//! [Supplies::suspend]. Reapply active votes before any resume or reset.
//! No method here changes a UFS flag, an LU descriptor or a device key.

use crate::{
    DevQuirks, DeviceInfo, Error, Fault, Invalid, Quirks, Result, pm::Suspended, service::Power,
    wire::power::Currents,
};
use core::time::Duration;
use hw::{Diag, Instant, Sleep, time::ms, wait};
use regulator::demand::{Consumer, Demand, Failure, Group};

/// Extra device timing after the regulator provider has settled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Device quirk `DELAY_BEFORE_LPM`.
    pub before_lpm: Duration,
    /// Minimum delay following VCC removal.
    pub vcc_off: Duration,
    /// Minimum delay after VCC restoration before reference clocks.
    pub vcc_on: Duration,
}
impl Timeouts {
    /// Linux ufshcd_init, ufshcd_vreg_set_lpm and
    /// ufshcd_vreg_set_hpm without the slow VCC ramp quirk.
    pub const LINUX: Self = Self {
        before_lpm: ms(2),
        vcc_off: ms(2),
        vcc_on: Duration::ZERO,
    };

    /// Include the delay required by `UFSHCD_QUIRK_VCC_ON_DELAY`.
    #[must_use]
    pub const fn for_host(quirks: Quirks) -> Self {
        if quirks.contains(Quirks::VCC_ON_DELAY) {
            Self {
                vcc_on: ms(1),
                ..Self::LINUX
            }
        } else {
            Self::LINUX
        }
    }
}

/// One connected I/O supply. The low-power contribution retains
/// enable and voltage and changes only the requested load in µA.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Io {
    /// High-power contribution.
    pub active: Demand,
    /// Standby load in µA. The provider selects a regulator mode.
    pub idle_ua: u32,
}
impl Io {
    /// Linux `UFS_VREG_LPM_LOAD_UA`.
    #[must_use]
    pub const fn new(active: Demand) -> Self {
        Self {
            active,
            idle_ua: 1_000,
        }
    }

    fn idle(self) -> Demand {
        Demand {
            load_ua: Some(self.idle_ua),
            ..self.active
        }
    }
}

/// Logical consumer slots are always in VCC, VCCQ, VCCQ2 order.
/// Omit an unmanaged rail and its slot together. The caller keeps
/// fixed supplies within their electrical limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Device core supply.
    pub vcc: Option<Demand>,
    /// First I/O supply.
    pub vccq: Option<Io>,
    /// Second I/O supply.
    pub vccq2: Option<Io>,
    /// Device-level delays.
    pub timeouts: Timeouts,
}
impl Config {
    fn active(&self) -> [Option<Demand>; 3] {
        [
            self.vcc,
            self.vccq.map(|s| s.active),
            self.vccq2.map(|s| s.active),
        ]
    }

    fn check<C>(&self, slots: &[Option<C>; 3]) -> Result<()> {
        for (request, slot) in self.active().iter().zip(slots) {
            if request.is_some() != slot.is_some()
                || request.is_some_and(|v| !v.enabled || !v.valid())
            {
                return Err(Invalid::Supplies.into());
            }
        }
        for io in [self.vccq, self.vccq2].into_iter().flatten() {
            if io.active.load_ua.is_some_and(|max| io.idle_ua > max) {
                return Err(Invalid::Supplies.into());
            }
        }
        Ok(())
    }

    fn demands(&self, state: State) -> [Demand; 3] {
        match state {
            State::Off => [Demand::OFF; 3],
            State::Active => self.active().map(|r| r.unwrap_or(Demand::OFF)),
            State::Retained => [
                Demand::OFF,
                self.vccq.map_or(Demand::OFF, Io::idle),
                self.vccq2.map_or(Demand::OFF, Io::idle),
            ],
        }
    }

    /// Per-rail budgets for [crate::maintenance::Maintenance::set_active_icc].
    /// Use the active load when provided. Supply explicit fallback
    /// capacities, including zero where a rail cannot supply current.
    #[must_use]
    pub fn icc_limits(&self, fallback: Currents) -> Currents {
        let [a, b, c] = self.active().map(|r| r.and_then(|v| v.load_ua));
        Currents {
            vcc: a.unwrap_or(fallback.vcc),
            vccq: b.unwrap_or(fallback.vccq),
            vccq2: c.unwrap_or(fallback.vccq2),
        }
    }
}

/// Device information used to choose the low-power sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Policy {
    quirks: DevQuirks,
    protected: Option<u32>,
}

impl Policy {
    pub(crate) const fn checked(info: &DeviceInfo, protected: u32) -> Self {
        Self {
            quirks: info.quirks,
            protected: Some(protected),
        }
    }

    /// Conservative fallback for owners that cannot establish the
    /// current write-protection state. Keep I/O powered on link-off.
    #[must_use]
    pub const fn retain_io(info: &DeviceInfo) -> Self {
        Self {
            quirks: info.quirks,
            protected: None,
        }
    }

    /// Normal LUs requiring power-on write protection, when verified.
    #[must_use]
    pub const fn protected_luns(self) -> Option<u32> {
        self.protected
    }

    /// Retain every vote for ongoing background work. Only a verified
    /// PowerDown with the link off and no affected LUs permits removing
    /// the I/O rails. Sleep always holds their standby loads.
    #[must_use]
    pub const fn target(self, condition: Suspended) -> State {
        if condition.keep_vcc()
            || condition.background
            || matches!(
                condition.booster,
                Some(crate::maintenance::BoosterAction::Flush)
            )
        {
            State::Active
        } else if matches!(condition.device, Power::PowerDown) && matches!(self.protected, Some(0))
        {
            State::Off
        } else {
            State::Retained
        }
    }
}

/// The most recently committed group of votes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// All contributions withdrawn.
    Off,
    /// VCC withdrawn and I/O supplies retained at low load.
    Retained,
    /// All managed rails at active levels.
    Active,
}

const SUPPLY_ORDER: [usize; 3] = [0, 1, 2];
const IO_FIRST: [usize; 3] = [1, 2, 0];

/// One client per device rail. Keep all consumers, the regulator
/// controllers and their transport alive through cancellation.
pub struct Supplies<C> {
    slots: [Option<C>; 3],
    cfg: Config,
    group: Group<3>,
    state: State,
    repair: [usize; 3],
    repair_waited: bool,
    deadline: Option<Instant>,
}

impl<C> Supplies<C> {
    /// Begin with no contribution to any rail.
    pub fn new(cfg: Config, slots: [Option<C>; 3]) -> Result<Self> {
        Self::adopt(cfg, slots, State::Off)
    }

    /// Adopt a verified, settled set of firmware votes.
    pub fn adopt(cfg: Config, slots: [Option<C>; 3], state: State) -> Result<Self> {
        cfg.check(&slots)?;
        Ok(Self {
            slots,
            group: Group::adopt(cfg.demands(state)).map_err(failure)?,
            cfg,
            state,
            repair: SUPPLY_ORDER,
            repair_waited: false,
            deadline: None,
        })
    }

    /// The accepted policy. Check [Self::pending] before allowing I/O.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }

    /// A vote or post-VCC timing interval was interrupted.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.group.pending() || self.deadline.is_some()
    }

    /// Consumer contributions corresponding to [Self::state].
    #[must_use]
    pub const fn committed(&self) -> &[Demand; 3] {
        self.group.committed()
    }

    /// Return the consumer slots after withdrawal or explicit handoff.
    #[must_use]
    pub fn into_slots(self) -> [Option<C>; 3] {
        self.slots
    }

    fn ready(&self) -> Result<()> {
        if self.pending() {
            return Err(Invalid::SupplyPending.into());
        }
        Ok(())
    }

    async fn settle(&mut self, h: &(impl Sleep + ?Sized)) {
        if let Some(deadline) = self.deadline {
            wait::delay(h, deadline.since(h.now())).await;
            self.deadline = None;
        }
    }

    async fn hold(&mut self, h: &(impl Sleep + ?Sized)) {
        if self.cfg.vcc.is_some() {
            let t = if self.state == State::Active {
                self.cfg.timeouts.vcc_on
            } else {
                self.cfg.timeouts.vcc_off
            };
            self.deadline = Some(h.now().saturating_add(t));
            self.settle(h).await;
        }
    }

    /// Apply high-power votes before enabling the device. Cold startup
    /// begins with VCC. Resume from retention restores both I/O loads
    /// before enabling VCC.
    pub async fn activate<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        C: Consumer<B>,
    {
        self.ready()?;
        let order = match self.state {
            State::Active => return Ok(()),
            State::Off => {
                self.repair = [2, 1, 0];
                SUPPLY_ORDER
            }
            State::Retained => {
                self.repair = SUPPLY_ORDER;
                IO_FIRST
            }
        };
        self.group
            .apply(
                b,
                h,
                &mut self.slots,
                self.cfg.demands(State::Active),
                order,
            )
            .await
            .map_err(failure)?;
        self.state = State::Active;
        self.hold(h).await;
        Ok(())
    }

    /// Use only after the device command and link transition in
    /// [crate::pm::Session::suspend] have completed. Repeating the same
    /// target after successful completion has no effect.
    pub async fn suspend<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        policy: Policy,
        condition: Suspended,
    ) -> Result<()>
    where
        C: Consumer<B>,
    {
        self.ready()?;
        let target = policy.target(condition);
        if target == self.state {
            return Ok(());
        }
        if self.state != State::Active {
            return Err(Invalid::SupplyState.into());
        }
        if policy.quirks.contains(DevQuirks::DELAY_BEFORE_LPM) {
            wait::delay(h, self.cfg.timeouts.before_lpm).await;
        }
        self.repair_waited = false;
        self.repair = if target == State::Retained {
            IO_FIRST
        } else {
            SUPPLY_ORDER
        };
        self.group
            .apply(
                b,
                h,
                &mut self.slots,
                self.cfg.demands(target),
                SUPPLY_ORDER,
            )
            .await
            .map_err(failure)?;
        self.state = target;
        self.hold(h).await;
        Ok(())
    }

    /// After the transport has quiesced and before repairing the
    /// regulator controllers, allow for an interrupted VCC withdrawal.
    /// Restoring a controller can itself turn VCC back on.
    pub async fn prepare_recovery(&mut self, h: &(impl Sleep + ?Sized)) {
        if self.group.pending()
            && self.state == State::Active
            && self.cfg.vcc.is_some()
            && !self.repair_waited
        {
            wait::delay(h, self.cfg.timeouts.vcc_off).await;
            self.repair_waited = true;
        }
    }

    /// Recover the transport, call [Self::prepare_recovery] and
    /// restore any interrupted provider before this operation.
    /// Revert unfinished groups in device order. A group committed before
    /// cancellation only needs the rest of its settling interval.
    /// Inspect [Self::state] before choosing the next operation.
    pub async fn recover<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        C: Consumer<B>,
    {
        if self.group.pending() {
            self.prepare_recovery(h).await;
            self.group
                .rollback(b, h, &mut self.slots, self.repair)
                .await
                .map_err(failure)?;
            self.hold(h).await;
        } else {
            self.settle(h).await;
        }
        Ok(())
    }
}

fn failure(e: Failure) -> Error {
    match e {
        Failure::Pending => Invalid::SupplyPending.into(),
        Failure::Order | Failure::Invalid(_) => Invalid::Supplies.into(),
        Failure::Provider { index, kind } => Fault::Supply { index, kind }.into(),
    }
}

#[cfg(kani)]
#[kani::proof]
fn safe_retention() {
    let protected: Option<u32> = kani::any();
    let policy = Policy {
        quirks: DevQuirks::NONE,
        protected,
    };
    let device = match kani::any::<u8>() {
        1 => Power::Sleep,
        2 => Power::PowerDown,
        _ => Power::Active,
    };
    let background = kani::any();
    let flush = kani::any::<bool>();
    let condition = Suspended {
        device,
        background,
        booster: flush.then_some(crate::maintenance::BoosterAction::Flush),
    };
    let target = policy.target(condition);
    let work = background || flush || device == Power::Active;
    assert_eq!(target == State::Active, work);
    assert_eq!(
        target == State::Off,
        !work && device == Power::PowerDown && protected == Some(0)
    );
}
