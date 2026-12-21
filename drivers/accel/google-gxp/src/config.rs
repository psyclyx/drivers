use crate::{Invalid, Result, error::route};
use core::time::Duration;
use gcip_mailbox::{Config as Mailbox, Port};
use gs_ssmt::{Config as Routes, Mode, Policy, Rule, Setting};
use hw::{
    Bound,
    time::{ms, us},
};

/// Independently mapped register windows.
pub struct Registers<M> {
    /// Processor register aperture.
    pub processor: M,
    /// Shareability system registers.
    pub shareability: M,
    /// IDMA and instruction/data SSMT banks, in that order.
    pub routes: [M; 2],
    /// Kernel control mailbox.
    pub control: M,
    /// User submission mailbox.
    pub user: M,
    /// Optional dedicated inter-IP fence unblock mailbox.
    pub fences: Option<M>,
}

/// Platform ports retained by the caller. Keep the same ports through
/// final cleanup. The loader needs its power and wake references held.
pub struct Services<'a, P, L, A> {
    /// Resource provider for this processor and its domains.
    pub resources: &'a mut P,
    /// Serialized security mailbox loader.
    pub loader: &'a mut L,
    /// Manager channel bound to this processor.
    pub manager: &'a mut A,
}

/// Silicon-specific power sequencer selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Silicon {
    /// The sequencer already supports the platform clock profile.
    Native,
    /// Apply the Callisto slow NoC clock delay correction at power-on.
    SlowNoc,
}

/// Bounded power handshakes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// PSM initialization and forced state transitions.
    pub power: Bound,
    /// Power gating and top-level active status.
    pub shutdown: Bound,
    /// MCU reset acceptance or denial.
    pub reset: Bound,
    /// Minimum reset pulse.
    pub pulse: Duration,
    /// Boot delay before observing power gating.
    pub recovery: Duration,
}
impl Timeouts {
    /// linux: gxp-lpm.c and callisto-mcu.c.
    pub const LINUX: Self = Self {
        power: Bound::new(ms(10), us(1)),
        shutdown: Bound::new(ms(200), us(2)),
        reset: Bound::new(ms(10), us(1)),
        pulse: ms(1),
        recovery: us(100),
    };
}
/// Recovery policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Maximum recovery-boot attempts while shutting down.
    pub shutdown: u8,
    /// Complete block power cycles after an initial failed handshake.
    pub reboot: u8,
}
impl Retries {
    /// linux: callisto-mcu.c, gxp-mcu-firmware.c.
    pub const LINUX: Self = Self {
        shutdown: 3,
        reboot: 3,
    };
}

/// Immutable hardware and DMA policy. The caller grants both stream
/// tables, supplies the routing profile and selects the silicon erratum.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Local sequencer revision.
    pub silicon: Silicon,
    /// Initial DVFS floor in kHz, subject to provider policy.
    pub rate: u32,
    /// Allowed nonzero virtual IDs. Bit zero must be clear.
    pub clients: u128,
    /// SSMT fields and values delegated by the caller.
    pub routes: Routes,
    /// Optional common cache attribute policy. It cannot change IDs.
    pub cache: Policy,
    /// Kernel control queue configuration.
    pub control: Mailbox,
    /// User work queue configuration.
    pub user: Mailbox,
    /// Dedicated fence mailbox, or share the UCI queue.
    pub fences: Option<Mailbox>,
    /// Power transition waits.
    pub timeouts: Timeouts,
    /// Reset retry policy.
    pub retries: Retries,
}
impl Config {
    /// Standard Callisto timings, 178 MHz UUD boot rate, dedicated fence
    /// mailbox and Linux queue geometry. `extra` reserves supplementary
    /// bytes per simultaneously outstanding user command.
    pub const fn callisto(silicon: Silicon, clients: u128, extra: u16) -> Self {
        Self {
            silicon,
            rate: 178_000,
            clients,
            routes: Routes::full(clients, clients | 1, 0),
            cache: Policy::KEEP,
            control: Mailbox::dsp_kci(),
            user: Mailbox::uci(extra),
            fences: Some(Mailbox::iif()),
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
    pub(crate) fn initial(&self) -> [Rule; 2] {
        [
            Rule::new(self.clients, Policy::identity(Setting::Fixed(0))),
            Rule::new(self.routes.streams, self.cache),
        ]
    }
    pub(crate) fn count(&self) -> usize {
        if self.cache == Policy::KEEP { 1 } else { 2 }
    }
    pub(crate) fn validate(&self, clients: usize, jobs: usize) -> Result<()> {
        let t = self.timeouts;
        if clients == 0
            || clients > crate::SLICES
            || jobs == 0
            || jobs > clients * crate::CREDITS
            || self.rate == 0
            || self.clients == 0
            || self.clients & 1 != 0
            || self.clients & !(self.routes.vids & self.routes.streams) != 0
            || self.cache.read_vid != Setting::Keep
            || self.cache.write_vid != Setting::Keep
            || self.control.port != Port::DspKci
            || self.user.port != Port::Uci
            || self.fences.is_some_and(|m| m.port != Port::Iif)
            || t.power.poll.is_zero()
            || t.shutdown.poll.is_zero()
            || t.reset.poll.is_zero()
            || t.pulse.is_zero()
            || t.recovery.is_zero()
            || self.retries.shutdown == 0
        {
            return Err(Invalid::Config.into());
        }
        self.routes
            .check(Some(Mode::Client), &self.initial()[..self.count()])
            .map_err(route)?;
        Ok(())
    }
}
