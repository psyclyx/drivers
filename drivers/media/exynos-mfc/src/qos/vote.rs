//! Ordered resource replacement and recovery.
//!
//! Linux `mfc_core_qos.c::__mfc_qos_operate` manages independent
//! codec, internal and memory clocks plus a BTS client and scenario.
//! An update can fail between resources. This host retains both plans
//! until the entire new state, including clock readback, is confirmed.

use crate::{Controller, Error, Fault, Invalid, Result, wire::frame_timeout};
use clock::Demand;
use core::future::Future;
use hw::{Diag, Kind, Mmio, Sleep};
use interconnect::Traffic;
use video::Memory;

/// Absolute platform requests for one codec core.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Vote {
    /// Minimum codec kHz.
    pub mfc: u32,
    /// Internal fabric kHz.
    pub internal: u32,
    /// Memory interface kHz.
    pub memory: u32,
    /// Current scenario, or `None` to release.
    pub scenario: Option<usize>,
    /// Read, write and peak rates in bytes/s.
    pub traffic: Traffic,
}
impl Vote {
    /// No votes held.
    pub const OFF: Self = Self {
        mfc: 0,
        internal: 0,
        memory: 0,
        scenario: None,
        traffic: Traffic::OFF,
    };
}

/// Independent clock roles on the platform.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Clock {
    /// Codec engine.
    Mfc,
    /// Internal fabric.
    Internal,
    /// Memory interface.
    Memory,
}

/// One absolute idempotent demand. Apply changes through the same
/// client identities for the entire life of a governor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// Send this rate to the indicated [`clock::Provider`] output.
    Clock(Clock, Demand),
    /// Set this core's [`interconnect::Path`] reservation.
    Bandwidth(Traffic),
    /// Replace the core's BTS scenario, or release it.
    Scenario(Option<usize>),
}

/// Bound platform services. The clock provider can also be shared by
/// BTS via a separate client port. When resource updates are cancelled,
/// recover the underlying provider before using [`Governor::restore`].
pub trait Resources {
    /// Apply an absolute demand. A repeated value must be safe.
    fn change<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        step: Step,
    ) -> impl Future<Output = core::result::Result<(), Kind>>;
    /// Actual MFC rate after rounding, thermal limits and other votes.
    fn running_khz(&self) -> core::result::Result<u32, Kind>;
}

fn error(e: Kind) -> Error {
    match e {
        Kind::Gone => Error::Gone,
        _ => Fault::Resource(e).into(),
    }
}

/// Raise both memory floors before changing the bus vote. Lower the
/// codec clock first on downscaling. Replay all resources on recovery,
/// including requests whose visible outcome is uncertain.
pub(crate) fn steps(from: Vote, to: Vote, replay: bool) -> [Option<Step>; 8] {
    let set =
        |id, old, new| (replay || old != new).then_some(Step::Clock(id, Demand::from_khz(new)));
    let core = set(Clock::Mfc, from.mfc, to.mfc);
    let memory = set(Clock::Memory, from.memory, to.memory);
    let internal = set(Clock::Internal, from.internal, to.internal);
    [
        core.filter(|_| to.mfc < from.mfc),
        memory.filter(|_| to.memory >= from.memory),
        internal.filter(|_| to.internal >= from.internal),
        (replay || from.traffic != to.traffic).then_some(Step::Bandwidth(to.traffic)),
        (replay || from.scenario != to.scenario).then_some(Step::Scenario(to.scenario)),
        internal.filter(|_| to.internal < from.internal),
        memory.filter(|_| to.memory < from.memory),
        core.filter(|_| to.mfc >= from.mfc),
    ]
}

/// State of a single core's QoS reservations. Keep this alive over
/// power gating and until the final successful release.
#[derive(Default)]
pub struct Governor {
    current: Vote,
    pending: Option<Vote>,
    running: u32,
}

impl Governor {
    /// All clients initially released.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            current: Vote::OFF,
            pending: None,
            running: 0,
        }
    }
    /// Last complete platform demand.
    #[must_use]
    pub const fn vote(&self) -> Vote {
        self.current
    }
    /// Attempted change, if recovery is required.
    #[must_use]
    pub const fn pending(&self) -> Option<Vote> {
        self.pending
    }
    /// Last confirmed running rate in kHz. Zero indicates no vote.
    #[must_use]
    pub const fn running_khz(&self) -> u32 {
        self.running
    }
    /// Apply a planned vote, for example before powering up the
    /// processor. Returns the actual clock rate in kHz.
    pub async fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut impl Resources,
        h: &H,
        to: Vote,
    ) -> Result<u32> {
        if self.pending.is_some() {
            return Err(Invalid::Busy.into());
        }
        if to.mfc == 0 && to != Vote::OFF {
            return Err(Invalid::Qos.into());
        }
        frame_timeout(to.mfc)?;
        self.drive(p, h, to, false).await
    }
    /// Replay the last complete vote after cancellation, failure or
    /// external power loss. First recover any underlying transactions.
    pub async fn restore<H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut impl Resources,
        h: &H,
    ) -> Result<u32> {
        self.drive(p, h, self.current, true).await
    }
    /// Release this client's votes after DMA quiescence.
    pub async fn stop<H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut impl Resources,
        h: &H,
    ) -> Result<()> {
        self.apply(p, h, Vote::OFF).await.map(|_| ())
    }
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut impl Resources,
        h: &H,
        to: Vote,
        replay: bool,
    ) -> Result<u32> {
        let from = self.pending.unwrap_or(self.current);
        // Keep the original unknown target if a replay also fails.
        self.pending.get_or_insert(to);
        for step in steps(from, to, replay).into_iter().flatten() {
            p.change(h, step).await.map_err(error)?;
        }
        let actual = if to.mfc == 0 {
            0
        } else {
            let khz = p.running_khz().map_err(error)?;
            if khz == 0 {
                return Err(Invalid::Frequency.into());
            }
            frame_timeout(khz)?;
            khz
        };
        self.running = actual;
        self.current = to;
        self.pending = None;
        Ok(actual)
    }
}

impl<M: Mmio, D: Memory, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    /// Update an idle, running codec and set the watchdog to the actual
    /// clock. An interrupted vote holds new submissions until the next
    /// successful scale, restore or explicit clock update. Preserve
    /// this governor for recovery even across a device reset.
    pub async fn scale<H: Sleep + Diag + ?Sized>(
        &mut self,
        governor: &mut Governor,
        p: &mut impl Resources,
        h: &H,
        to: Vote,
    ) -> Result<u32> {
        self.clock_idle()?;
        if to.mfc == 0 {
            return Err(Invalid::Frequency.into());
        }
        frame_timeout(to.mfc)?;
        self.scaling = true;
        let khz = governor.apply(p, h, to).await?;
        self.set_frequency(khz)?;
        Ok(khz)
    }
    /// Restore a nonzero vote and the corresponding watchdog period
    /// after recovering any interrupted clock or bus update.
    pub async fn restore_scale<H: Sleep + Diag + ?Sized>(
        &mut self,
        governor: &mut Governor,
        p: &mut impl Resources,
        h: &H,
    ) -> Result<u32> {
        self.clock_idle()?;
        if governor.vote().mfc == 0 {
            return Err(Invalid::Frequency.into());
        }
        self.scaling = true;
        let khz = governor.restore(p, h).await?;
        self.set_frequency(khz)?;
        Ok(khz)
    }
}
