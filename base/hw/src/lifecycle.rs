//! Lifecycle states as data.
//!
//! Every driver's `lib.rs` has a "Lifecycle" table mapping the shared
//! stages (attach, handoff, reset, configure, start/stop, recover) to its
//! methods. [`Stage`] is that vocabulary; [`Staged`] maps a driver's own
//! `State` enum onto it; [`enter`] is the one way a state changes, so a
//! caller observing [`Event::Entered`] sees every transition of every
//! driver.
//!
//! [`staged!`](crate::staged) writes the mapping as a table:
//!
//! ```
//! use hw::lifecycle::{self, Stage, Staged};
//! use hw::{Label, NopHal, ArrayMmio, dma::HostDma};
//!
//! /// The crate's device name (one line in every driver's `lib.rs`).
//! pub const DEVICE: &str = "nvme";
//!
//! #[derive(Debug, Clone, Copy, PartialEq, Eq)]
//! pub enum State { New, Disabled, Ready, ShutDown, Failed }
//!
//! hw::staged! {
//!     State {
//!         New => Attached,
//!         Disabled => Reset,
//!         Ready => Running,
//!         ShutDown => Stopped,
//!         Failed => Failed,
//!     }
//! }
//!
//! fn main() {
//!     assert_eq!(State::Ready.stage(), Stage::Running);
//!     assert_eq!(State::Ready.name(), "Ready");
//!
//!     let hal = NopHal::<ArrayMmio<4>, HostDma<[u8; 0]>>::new();
//!     let mut state = State::Disabled;
//!     lifecycle::enter(&hal, &mut state, State::Ready); // Event::Entered { nvme, Disabled -> Ready }
//!     assert_eq!(state, State::Ready);
//! }
//! ```
//!
//! The prose Lifecycle table stays in `lib.rs`: it is for readers. The
//! `Staged` impl is the same table for machines.

use crate::event::{Event, Label};
use crate::hal::Diag;

/// The shared lifecycle stages every driver's states map onto.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Stage {
    /// Constructed (`Controller::new`); nothing on the device changed yet.
    Attached,
    /// Taking the device over from firmware (BIOS handoff, SMM release).
    Handoff,
    /// In the spec's known reset state.
    Reset,
    /// Caller memory and configuration programmed; not yet running.
    Configured,
    /// The data path runs.
    Running,
    /// Quiesced or shut down in an orderly way.
    Stopped,
    /// A fault left the device unusable until recovered.
    Failed,
}

/// A driver state that belongs to one [`Stage`].
///
/// Implement it with [`staged!`](crate::staged).
pub trait Staged: Label {
    /// The stage this state belongs to.
    fn stage(&self) -> Stage;
}

/// Change `state` to `to`, reporting [`Event::Entered`] to an observing
/// caller.
///
/// The event is built only if [`Diag::events_enabled`]; otherwise this is
/// the assignment.
#[inline]
pub fn enter<H: Diag + ?Sized, S: Staged>(hal: &H, state: &mut S, to: S) {
    if hal.events_enabled() {
        hal.event(&Event::Entered {
            device: S::DEVICE,
            from: state.name(),
            to: to.name(),
            stage: to.stage(),
        });
    }
    *state = to;
}

/// Implement [`Label`] and [`Staged`] for a state enum from a table of
/// `Variant => Stage` rows.
///
/// ```ignore
/// hw::staged! {
///     State {
///         New => Attached,
///         Ready => Running,
///         Failed => Failed,
///     }
/// }
/// ```
///
/// expands to
///
/// ```ignore
/// impl hw::Label for State {
///     const DEVICE: &'static str = crate::DEVICE;
///     fn name(&self) -> &'static str {
///         match self { Self::New { .. } => "New", Self::Ready { .. } => "Ready", Self::Failed { .. } => "Failed" }
///     }
/// }
/// impl hw::lifecycle::Staged for State {
///     fn stage(&self) -> hw::lifecycle::Stage {
///         match self { Self::New { .. } => Stage::Attached, /* … */ }
///     }
/// }
/// ```
///
/// Every variant must have a row (the `match` is exhaustive); variants
/// with payloads are matched as `Variant { .. }`, so a row names only the
/// variant. The label's `DEVICE` is the calling crate's `DEVICE`.
#[macro_export]
#[allow(clippy::crate_in_macro_def)] // `crate::DEVICE` is the caller's, by design
macro_rules! staged {
    ($State:ty { $($Variant:ident => $Stage:ident),+ $(,)? }) => {
        impl $crate::event::Label for $State {
            const DEVICE: &'static str = crate::DEVICE;
            #[inline]
            fn name(&self) -> &'static str {
                match self {
                    $( Self::$Variant { .. } => ::core::stringify!($Variant), )+
                }
            }
        }
        impl $crate::lifecycle::Staged for $State {
            #[inline]
            fn stage(&self) -> $crate::lifecycle::Stage {
                match self {
                    $( Self::$Variant { .. } => $crate::lifecycle::Stage::$Stage, )+
                }
            }
        }
    };
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::event::tests::Events;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum State {
        New,
        Up { queues: u8 },
        Broken(u32),
    }
    crate::staged! {
        State {
            New => Attached,
            Up => Running,
            Broken => Failed,
        }
    }

    #[test]
    fn payload_variants_are_named_by_variant() {
        assert_eq!(State::Up { queues: 3 }.name(), "Up");
        assert_eq!(State::Broken(7).stage(), Stage::Failed);
        assert_eq!(<State as Label>::DEVICE, "test");
    }

    #[test]
    fn enter_reports_the_transition() {
        let ev = Events::default();
        let mut s = State::New;
        enter(&ev, &mut s, State::Up { queues: 1 });
        enter(&ev, &mut s, State::Broken(1));
        assert_eq!(s, State::Broken(1));
        assert_eq!(
            *ev.0.borrow(),
            ["test: New -> Up (Running)", "test: Up -> Broken (Failed)"]
        );
    }
}
