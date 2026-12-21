//! Verification of shared data wires.
use crate::{Error, Frame, Result};
/// Transmitter behavior outside its assigned slots.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Idle {
    /// High impedance while idle or disabled, including input-only pins.
    Release,
    /// Actively driven during any idle slot or while disabled.
    Drive,
}

/// Pin-level contract for one participant.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Endpoint {
    /// Physical format on both wires.
    pub frame: Frame,
    /// Supply both serial clocks.
    pub provider: bool,
    /// Slots transmitted, bit zero first.
    pub tx: u64,
    /// Slots sampled, bit zero first.
    pub rx: u64,
    /// Behavior on inactive output slots.
    pub idle: Idle,
}

/// Active slot masks on a pair of data wires.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link {
    /// Slots transmitted by the controller.
    pub playback: u64,
    /// Slots transmitted by peripherals.
    pub capture: u64,
}

impl Link {
    /// Check both directions before enabling the pins. The controller
    /// transmits on a dedicated wire. On the return wire, sources may
    /// share unused slots only if they release the pin when idle. Receivers
    /// may listen to the same slot. An external clock provider is allowed
    /// when every participant consumes both clocks.
    pub fn check(
        controller: Endpoint,
        peripherals: &[Endpoint],
        external_clock: bool,
    ) -> Result<Self> {
        let mut clock = external_clock;
        let frame = controller.frame;
        let mut drivers = 0u64;
        let mut playback = 0;
        let mut capture = 0;
        for ep in core::iter::once(&controller).chain(peripherals) {
            if ep.frame != frame {
                return Err(Error::Timing);
            }
            if (ep.tx | ep.rx) & !frame.mask() != 0 {
                return Err(Error::Slot);
            }
            if ep.provider && clock {
                return Err(Error::Provider);
            }
            clock |= ep.provider;
        }
        if !clock {
            return Err(Error::Provider);
        }
        for ep in peripherals {
            let drive = if ep.idle == Idle::Drive {
                frame.mask()
            } else {
                ep.tx
            };
            if drivers & drive != 0 {
                return Err(Error::Contention);
            }
            drivers |= drive;
            playback |= ep.rx;
            capture |= ep.tx;
        }
        if playback & !controller.tx != 0 || controller.rx & !capture != 0 {
            return Err(Error::Undriven);
        }
        Ok(Self {
            playback: controller.tx,
            capture,
        })
    }
}
