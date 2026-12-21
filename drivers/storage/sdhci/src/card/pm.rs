//! Card-level power transitions for drained hosts.
//!
//! Linux `drivers/mmc/core/mmc.c` (`_mmc_suspend`, `_mmc_resume`,
//! `mmc_partial_init`), `mmc_ops.c` and `sd.c` (`_mmc_sd_suspend`,
//! `_mmc_sd_resume`). The Qualcomm partial resume path checks live
//! EXT_CSD fields. The terminal power-off path follows mainline's
//! mutually exclusive notification, sleep and deselect branches.
//!
//! After draining writes and command queues call
//! [`Controller::suspend_card`]. Retain VDD and controller registers for
//! [`Mode::Sleep`]. For a full power cycle keep card detect available.
//! Restore controller clocks, pins and interrupt access before
//! [`Controller::resume_card`]. See [`Controller::discard_suspended`]
//! for an interrupted transition or a changed card.

mod commands;

use super::{Card, CardKind, mmc, ops, sd};
use crate::platform::{Host, Platform};
use crate::{Controller, Error, Fault, Invalid, PowerMode, Result, Timing};
use commands::{Action, Settings};
use hw::{DmaBuffer, Hal, Mmio};

/// Caller-selected power policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Fixed eMMC only. Send CMD5 then gate SDCLK while retaining
    /// the card supply and host registers.
    Sleep,
    /// As [`Self::Sleep`], with permission to fully cycle the supply
    /// and re-identify the device if retained wake fails.
    SleepOrCycle,
    /// Short notification when negotiated, then remove power.
    Cycle,
    /// Long notification when negotiated, then remove power.
    Shutdown,
}

impl Mode {
    const fn retained(self) -> bool {
        matches!(self, Self::Sleep | Self::SleepOrCycle)
    }
}

/// State of the command path, independent of host registration.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Power {
    /// Commands and card identification are permitted.
    #[default]
    Active,
    /// eMMC is asleep with its configuration retained.
    Sleeping,
    /// Power removed after a successful suspend or shutdown.
    Off,
    /// A transition failed or was cancelled. Reject further commands.
    Interrupted,
}

/// How the card returned to service.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resume {
    /// CMD5 wake, reselect, timing restoration and EXT_CSD check.
    Retained,
    /// Full identification after a power cycle.
    Identified,
    /// Failed retained wake or mismatching EXT_CSD. The driver cycled
    /// power and verified the card identity during fresh identification.
    Recovered,
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct Identity {
    kind: CardKind,
    cid: [u32; 4],
    rca: u16,
    sectors: u64,
}

impl From<&Card> for Identity {
    fn from(card: &Card) -> Self {
        Self {
            kind: card.kind,
            cid: card.raw_cid,
            rca: card.rca,
            sectors: card.sectors,
        }
    }
}

#[derive(Default)]
pub(crate) struct Record {
    power: Power,
    expected: Option<Identity>,
    allow_cycle: bool,
    settings: Settings,
}
impl Record {
    // During re-identification compare the CID immediately after CMD2,
    // before selecting the card or changing any writable settings.
    pub(super) fn check_cid(&self, cid: [u32; 4]) -> Result<()> {
        if self.expected.is_some_and(|id| id.cid != cid) {
            return Err(Fault::CardChanged.into());
        }
        Ok(())
    }
}

// The internal command helpers may run only during this exclusive
// operation. Dropping the future closes the public submission path.
struct Transition<'a, M: Mmio, D: DmaBuffer, P: Host> {
    c: &'a mut Controller<M, D, P>,
    end: Power,
}
impl<'a, M: Mmio, D: DmaBuffer, P: Host> Transition<'a, M, D, P> {
    fn begin(c: &'a mut Controller<M, D, P>) -> Self {
        c.pm.power = Power::Active;
        Self {
            c,
            end: Power::Interrupted,
        }
    }
}
impl<M: Mmio, D: DmaBuffer, P: Host> Drop for Transition<'_, M, D, P> {
    fn drop(&mut self) {
        if self.end == Power::Active {
            self.c.pm = Record::default();
        } else {
            self.c.pm.power = self.end;
        }
    }
}

fn scratch_size(s: &impl DmaBuffer) -> Result<()> {
    if s.len() < 512 {
        return Err(Invalid::BufferTooSmall {
            need: 512,
            have: s.len(),
        }
        .into());
    }
    Ok(())
}

impl<M: Mmio, D: DmaBuffer, P: Host> Controller<M, D, P> {
    /// Card power state. A separate controller clock gate or external
    /// ejection can still block commands while the card is active.
    #[must_use]
    pub const fn card_power(&self) -> Power {
        self.pm.power
    }

    pub(crate) fn require_active(&self) -> Result<()> {
        self.require_power()?;
        self.platform.check_clock()
    }

    // Only power-up may proceed with the vendor clock still gated.
    pub(super) fn require_power(&self) -> Result<()> {
        self.platform.check_power(false)?;
        self.check_medium()?;
        // retry_power can settle BUS_OFF before the enclosing set_ios
        // publishes its record. Finish power_off before reuse.
        let lost_vdd = self.ios.power_mode != PowerMode::Off && self.pwr == 0;
        if self.pm.power == Power::Active && !lost_vdd {
            Ok(())
        } else {
            Err(Invalid::CardPower.into())
        }
    }

    pub(crate) fn suspend_plan(
        &self,
        card: &Card,
        scratch: &impl DmaBuffer,
        mode: Mode,
    ) -> Result<Action> {
        self.idle_card(card)?;
        let action = commands::plan(card, mode, !self.info.removable())?;
        if mode.retained() {
            scratch_size(scratch)?;
        }
        Ok(action)
    }

    /// Flush the active eMMC cache and put an idle card into `mode`.
    /// Stop CQHCI first. A retained sleep needs the 512-byte identification
    /// buffer. For a power cycle the slot must support removing VDD.
    ///
    /// The owner must keep the DMA mapping and resources until completion,
    /// including after cancellation if the request is still in flight.
    pub async fn suspend_card<H: Hal, S: DmaBuffer>(
        &mut self,
        h: &H,
        card: &mut Card,
        scratch: &mut S,
        mode: Mode,
    ) -> Result<()>
    where
        P: Platform<H>,
    {
        let action = self.suspend_plan(card, scratch, mode)?;
        let mut t = Transition::begin(self);
        let c = &mut *t.c;
        c.pm.expected = Some(Identity::from(&*card));
        c.pm.allow_cycle = mode == Mode::SleepOrCycle;
        if card.is_mmc() {
            mmc::flush_cache(c, h, card).await?;
        }
        if mode.retained() {
            c.pm.settings = commands::settings(c, h, card, scratch).await?;
        }
        if let Action::Notify { value, ms } = action {
            card.poweroff_notify_on = false;
            commands::notify(c, h, value, ms).await?;
        } else {
            commands::deselect(c, h).await?;
            if let Action::Sleep(ms) = action {
                commands::sleep(c, h, card.rca, true, ms).await?;
            }
        }
        if mode.retained() {
            c.set_clock(h, 0).await?;
            t.end = Power::Sleeping;
        } else {
            ops::power_off(c, h).await?;
            t.end = Power::Off;
        }
        Ok(())
    }

    // Wake at identification speed. The host retains its width and pad
    // voltage. Do not send commands while CMD5 has the card asleep.
    async fn awake<H: Hal, S: DmaBuffer>(
        &mut self,
        h: &H,
        card: &mut Card,
        scratch: &mut S,
    ) -> Result<bool>
    where
        P: Platform<H>,
    {
        let ms = commands::sleep_timeout(card).ok_or(Invalid::CardState)?;
        self.set_clock(h, ops::F_INIT.max(self.info.f_min)).await?;
        commands::sleep(self, h, card.rca, false, ms).await?;
        ops::select_card(self, h, card.rca).await?;
        P::restore_clock(self, h).await?;
        self.idle_card(card)?;
        if matches!(card.timing, Timing::MmcHs200 | Timing::MmcHs400) {
            self.request_retune();
            self.retune_if_needed(h, card, scratch).await?;
        }
        Ok(commands::settings(self, h, card, scratch).await? == self.pm.settings)
    }

    /// Wake the retained card or re-identify it after power loss. Keep
    /// the original card record unchanged between suspend and resume.
    /// A missing card may be rechecked without issuing a command.
    /// A changed CID, interrupted wake or resource fault requires
    /// [`Self::discard_suspended`]. Reapply any owner-selected rate limits
    /// after full identification.
    pub async fn resume_card<H: Hal, S: DmaBuffer>(
        &mut self,
        h: &H,
        card: &mut Card,
        scratch: &mut S,
    ) -> Result<Resume>
    where
        P: Platform<H>,
    {
        let old = self.pm.power;
        if self.is_dead() {
            return Err(Error::Gone);
        }
        if self.state() != crate::State::Up || !matches!(old, Power::Sleeping | Power::Off) {
            return Err(Invalid::CardPower.into());
        }
        if self.in_flight() {
            return Err(Invalid::Busy.into());
        }
        if self.pm.expected != Some(Identity::from(&*card)) {
            return Err(Invalid::CardState.into());
        }
        if !self.card_present() {
            return Err(Fault::NoCard.into());
        }
        scratch_size(scratch)?;
        let mut t = Transition::begin(self);
        let c = &mut *t.c;
        let mut result = Resume::Identified;
        if old == Power::Sleeping {
            match c.awake(h, card, scratch).await {
                Ok(true) => {
                    t.end = Power::Active;
                    return Ok(Resume::Retained);
                }
                // A card that lost power during sleep may no longer
                // answer CMD5 or the saved timing. Never replay a write
                // or turn a resource fault or hot-unplug into a retry.
                Ok(false) if !c.pm.allow_cycle => return Err(Fault::Retention.into()),
                Ok(false) => {}
                Err(Error::Device(
                    Fault::Command(_) | Fault::Data(_) | Fault::CardStatus(_) | Fault::TuningFailed,
                )) if c.pm.allow_cycle => {}
                Err(e) => return Err(e),
            }
            ops::power_off(c, h).await?;
            result = Resume::Recovered;
        }
        let new = if card.is_sd() {
            sd::attach(c, h, scratch).await?
        } else {
            mmc::attach(c, h, scratch).await?
        };
        if new.sectors != card.sectors {
            return Err(Fault::CardChanged.into());
        }
        *card = new;
        t.end = Power::Active;
        Ok(result)
    }

    /// Abandon a suspended or interrupted card. This resets the host and
    /// removes power. First resolve any uncertain cache flush or busy
    /// operation and authorize loss of the current card state. Retain
    /// all DMA mappings until reset completes. Discard the old [`Card`]
    /// and identify the medium again before accessing it.
    pub async fn discard_suspended<H: Hal>(&mut self, h: &H) -> Result<()>
    where
        P: Platform<H>,
    {
        if self.is_dead() {
            return Err(Error::Gone);
        }
        if self.state() != crate::State::Up || self.pm.power == Power::Active {
            return Err(Invalid::CardPower.into());
        }
        self.pm.power = Power::Interrupted;
        self.reinit(h).await?;
        self.set_clock(h, 0).await?;
        ops::power_off(self, h).await?;
        self.pm = Record::default();
        Ok(())
    }
}
