//! Paired VDD and VDD_IO votes for [super::Action::Power].
//!
//! linux: drivers/mmc/host/sdhci-msm.c `sdhci_msm_setup_vreg`,
//! `sdhci_msm_set_vdd_io_vol` and `sdhci_msm_handle_pwr_irq`. Both
//! bus directions visit VDD before VDD_IO. CMD11 changes only VDD_IO.
//! A provider combines enable, voltage and load for each physical vote.
//!
//! Bind two distinct [Consumer] slots in card, I/O order. Keep the slots,
//! provider and votes together through cancellation and host removal.
//! Each vote includes the provider's electrical settling. Pin muxing and
//! any extra platform sequencing belong to the resource owner.

use crate::{Fault, Invalid, Result, SignalVoltage, Unsupported, wire::ocr};
use hw::{Diag, Sleep};
use regulator::demand::{Consumer, Demand, Failure, Group};

/// Caller-selected voltage windows in µV and loads in µA.
/// SDCC selects the card supply through OCR. The regulator window for
/// this socket applies to every permitted VDD bit, independently of
/// the signalling voltage. Restrict those bits in [super::Config].
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Profile {
    /// Powered card supply.
    pub card: Demand,
    /// Low I/O signalling, normally 1.8 V.
    pub low: Demand,
    /// High I/O signalling, normally 3 or 3.3 V.
    pub high: Demand,
    /// Bus off contributions, in VDD and VDD_IO order. Use
    /// [Demand::OFF] for switchable supplies or explicit retention
    /// voltage and low-power load for an always-on rail.
    pub idle: [Demand; 2],
}

impl Profile {
    fn valid(self) -> bool {
        let ordered = match (self.low.voltage, self.high.voltage) {
            (Some((_, lo)), Some((hi, _))) => lo <= hi,
            _ => true,
        };
        ordered
            && self.idle.iter().all(|v| v.valid())
            && [self.card, self.low, self.high]
                .iter()
                .all(|v| v.valid() && v.enabled)
    }

    fn requests(self, vdd: Option<u8>, signal: SignalVoltage) -> Result<[Demand; 2]> {
        let io = match signal {
            SignalVoltage::V180 => self.low,
            SignalVoltage::V330 => self.high,
            SignalVoltage::V120 => return Err(Unsupported::SignalVoltage.into()),
        };
        match vdd {
            None => Ok(self.idle),
            Some(bit) if ocr::power_control_voltage(bit).is_none() => Err(Invalid::Vdd(bit).into()),
            Some(_) => Ok([self.card, io]),
        }
    }
}

/// Last accepted pair and a record of every vote that may have changed.
/// Recover the provider and call [Self::rollback] if [Self::pending]
/// after a failure or a cancelled future.
pub struct Supplies {
    profile: Profile,
    votes: Group<2>,
    vdd: Option<u8>,
}

impl Supplies {
    /// Begin with both consumer contributions withdrawn. For fixed
    /// signalling, use the same exact I/O demand at both levels.
    pub fn new(profile: Profile) -> Result<Self> {
        if !profile.valid() {
            return Err(Invalid::Supplies.into());
        }
        Ok(Self {
            profile,
            votes: Group::new(),
            vdd: None,
        })
    }

    /// Take responsibility for verified, settled firmware contributions.
    /// `None` adopts the idle pair, which may include retained votes.
    pub fn adopt(profile: Profile, vdd: Option<u8>, signal: SignalVoltage) -> Result<Self> {
        let mut supplies = Self::new(profile)?;
        supplies.votes = Group::adopt(profile.requests(vdd, signal)?).map_err(failure)?;
        supplies.vdd = vdd;
        Ok(supplies)
    }

    /// The last fully accepted pair, even while repairing hardware.
    #[must_use]
    pub const fn committed(&self) -> [Demand; 2] {
        *self.votes.committed()
    }

    /// At least one controller may disagree with [Self::committed].
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.votes.pending()
    }

    /// Apply one `Power` action. No vote changes on validation errors.
    /// Forward [Fault::Supply] to SDCC and implement
    /// [super::Resources::recover_power] to repair interrupted votes.
    pub async fn apply<B: ?Sized, C: Consumer<B>, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        slots: &mut [C; 2],
        vdd: Option<u8>,
        signal: SignalVoltage,
    ) -> Result<()> {
        if self.pending() {
            return Err(Invalid::PowerPending.into());
        }
        if let (Some(old), Some(next)) = (self.vdd, vdd)
            && old != next
        {
            return Err(Invalid::Vdd(next).into());
        }
        let next = self.profile.requests(vdd, signal)?;
        self.votes
            .apply(bus, h, slots, next, [0, 1])
            .await
            .map_err(failure)?;
        self.vdd = vdd;
        Ok(())
    }

    /// Restore the accepted pair. First drain the failed transport and
    /// restore any interrupted regulator controllers. Reapply VDD before
    /// restoring a live bus. When undoing bus-on, release I/O first.
    /// A further failure leaves only unfinished votes pending.
    pub async fn rollback<B: ?Sized, C: Consumer<B>, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        slots: &mut [C; 2],
    ) -> Result<()> {
        let order = if self.vdd.is_some() { [0, 1] } else { [1, 0] };
        self.votes
            .rollback(bus, h, slots, order)
            .await
            .map_err(failure)
    }
}

fn failure(e: Failure) -> crate::Error {
    match e {
        Failure::Pending => Invalid::PowerPending.into(),
        Failure::Provider { index, kind } => Fault::Supply {
            index: u8::from(index != 0),
            kind,
        }
        .into(),
        Failure::Order | Failure::Invalid(_) => Invalid::Supplies.into(),
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(5)]
fn io_does_not_select_card_voltage() {
    let bit = kani::any();
    let lo: u32 = kani::any();
    let hi: u32 = kani::any();
    let level = |uv| Demand {
        enabled: true,
        voltage: Some((uv, uv)),
        load_ua: None,
    };
    let p = Profile {
        card: Demand::ON,
        low: level(lo),
        high: level(hi),
        idle: [Demand::OFF; 2],
    };
    assert_eq!(p.valid(), 0 < lo && lo <= hi);
    let high = p.requests(Some(bit), SignalVoltage::V330);
    let low = p.requests(Some(bit), SignalVoltage::V180);
    assert_eq!(high.is_ok(), ocr::power_control_voltage(bit).is_some());
    assert_eq!(high.is_ok(), low.is_ok());
    if let (Ok(a), Ok(b)) = (high, low) {
        assert_eq!(a, [Demand::ON, level(hi)]);
        assert_eq!(b, [Demand::ON, level(lo)]);
    }
    assert_eq!(p.requests(None, SignalVoltage::V330), Ok(p.idle));
}
