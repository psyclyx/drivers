//! Out-of-band WLFW notifications over inbound SMP2P pins.
//!
//! linux: icnss2/main.c fw_error_fatal_handler,
//! fw_crash_indication_handler, icnss_driver_event_early_crash_ind,
//! icnss_driver_event_pd_service_down.

use crate::{Controller, Error, Fault, Invalid, Result, State};
use hw::{Diag, Hal, error::BusError};
use ipc::Signals;

/// Crash flags reported by the peer.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Crash {
    /// The peer requested fatal-error handling at service departure.
    pub fatal: bool,
    /// Firmware is already going down. Stop submissions immediately.
    pub early_crash: bool,
}

/// A detached capture. Deliver to [`Controller::on_irq`] in the same
/// firmware epoch. Stop and synchronize the dispatcher before reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    epoch: u64,
    status: Crash,
}
impl Irq {
    /// Inspect the capture without updating the controller.
    pub const fn status(self) -> Crash {
        self.status
    }
}

/// Independent view of the inbound state word. The host owns the pin
/// mapping, IPCC interrupt, SMEM sampling and remote restart handshake.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IrqHandle {
    epoch: u64,
    fatal: u32,
    early_crash: u32,
}
impl IrqHandle {
    const fn new(fatal: u32, early_crash: u32, epoch: u64) -> Result<Self> {
        if (fatal | early_crash) == 0
            || (fatal & early_crash) != 0
            || fatal.count_ones() > 1
            || early_crash.count_ones() > 1
        {
            return Err(Error::Invalid(Invalid::Plan));
        }
        Ok(Self {
            epoch,
            fatal,
            early_crash,
        })
    }
    /// Bits to enable on the rising-edge subscription.
    pub const fn mask(self) -> u32 {
        self.fatal | self.early_crash
    }

    /// Decode the pins from an already acknowledged shared input.
    pub const fn decode(self, pins: u32) -> Irq {
        Irq {
            epoch: self.epoch,
            status: Crash {
                fatal: pins & self.fatal != 0,
                early_crash: pins & self.early_crash != 0,
            },
        }
    }
    /// Consume once from an input loan restricted to [`Self::mask`].
    /// Suitable for deferred handling after acknowledging the IPCC route.
    /// The first poll may wait for the SMEM metadata lock.
    pub async fn take_irq(
        self,
        port: &mut (impl Signals + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<Irq> {
        let pins = port.take(h).await.map_err(|e| match e.bus_kind() {
            hw::Kind::Gone => Error::Gone,
            kind => Fault::Signal(kind).into(),
        })?;
        Ok(self.decode(pins))
    }
}
impl<const N: usize> Controller<'_, N> {
    /// Bind an inbound SMP2P subscription to the current firmware epoch.
    /// Supply a distinct rising-edge bit mask for each pin and zero for
    /// an absent input. At least one input must be present.
    /// Obtain a fresh handle after [`Self::after_reset`] and discard any
    /// notifications still pending on the old input port.
    pub const fn irq_handle(&self, fatal: u32, early_crash: u32) -> Result<IrqHandle> {
        IrqHandle::new(fatal, early_crash, self.epoch)
    }
    /// Latch fatal status for the host's recovery policy. An early crash
    /// invalidates the ongoing WLFW session, including pending requests.
    /// Returns true only on the transition to removed. Quiesce CE and IPA
    /// clients, mask their parent interrupts and preserve every mapping
    /// and power vote until isolation. [`Self::after_reset`] ends the epoch.
    pub fn on_irq(&mut self, h: &(impl Diag + ?Sized), irq: Irq) -> bool {
        if matches!(self.state, State::Attached | State::Stopped) || self.epoch != irq.epoch {
            return false;
        }
        let pending = &mut self.link.events.latest.crash;
        let status = irq.status();
        pending.fatal |= status.fatal;
        pending.early_crash |= status.early_crash;
        if status.early_crash && self.state != State::Removed {
            self.removed(h);
            true
        } else {
            false
        }
    }
}

#[cfg(kani)]
#[kani::proof]
fn masks() {
    let fatal: u32 = kani::any();
    let early: u32 = kani::any();
    let pins: u32 = kani::any();
    let result = IrqHandle::new(fatal, early, kani::any());
    let valid = fatal != early
        && (fatal == 0 || fatal.is_power_of_two())
        && (early == 0 || early.is_power_of_two());
    assert_eq!(result.is_ok(), valid);
    if let Ok(h) = result {
        let event = h.decode(pins);
        assert_eq!(event, h.decode(pins & h.mask()));
        assert_eq!(
            event.status().fatal || event.status().early_crash,
            (pins & h.mask()) != 0
        );
    }
}
