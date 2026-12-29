//! # halos-gpio-keys
//!
//! GPIO keys, switches, absolute controls and interrupt-only buttons.
//!
//! ## Layers
//!
//! [Button] describes each physical control. [Controller] combines the
//! debounce state in [gpio::Key] with wakeup, suppression and release timers.
//! [gpio::Input] allows local and bus-backed pins to share one worker.
//! [combo::Combo] tracks holds and releases across input devices.
//! [mkh100a] describes a magnetic cover sensor as a switch.
//!
//! ## Who owns what
//!
//! Supply the pin identifiers, electrical polarity and input codes. The
//! pin controller configures bias, hardware debounce and interrupt routes.
//! The caller publishes [Event]s, chooses repeat policy and schedules the
//! earliest [Controller::deadline].
//!
//! ## Concurrency contract
//!
//! The pin controller acknowledges raw interrupts. Queue the button index
//! and timestamp, then apply [Controller::on_irq] in order under a single
//! owner. It never samples a bus. Run [Controller::service] in a worker.
//! Only a complete scan commits events. Repeat an interrupted scan.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | gpio_keys_probe |
//! | configure | route | gpio_keys_setup_key |
//! | start | start | gpio_keys_open |
//! | run | on_irq, service | gpio_keys_gpio_isr, gpio_keys_gpio_work_func |
//! | suspend | suspend, resume | gpio_keys_suspend, gpio_keys_resume |
//! | stop | stop | gpio_keys_close |
//!
//! ## Wiring it into a kernel
//!
//! Bind the pin driver and initially mask its IRQ. Sample the initial state
//! with [Controller::start] before unmasking. Reprogram [Route]s when
//! disabling keys or changing wake state. Hold a wake reference while
//! [Controller::stay_awake] is true. A suspended key may emit an immediate
//! press even when it is released before the bus is available.
#![no_std]
#![forbid(unsafe_code)]
pub mod combo;
mod ctrl;
pub mod error;
pub mod mkh100a;
#[cfg(kani)]
mod proofs;
use core::time::Duration;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result};
use gpio::{Line, Trigger};
use hw::time::ms;

/// Input event class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Momentary key.
    Key,
    /// Maintained switch.
    Switch,
    /// Emit this axis value on assertion.
    Absolute(i32),
}

/// Physical source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source<P> {
    /// A readable GPIO.
    Gpio(Line<P>),
    /// Interrupt-only button with software release.
    Irq,
}

/// Wakeup edge selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wake {
    /// No wakeup routing.
    Disabled,
    /// Either edge.
    Any,
    /// Press or assertion.
    Assert,
    /// Release or deassertion.
    Release,
}

impl Wake {
    /// Physical sense for the low-power wake source.
    #[must_use]
    pub const fn trigger(self, active_low: bool) -> Option<Trigger> {
        match self {
            Self::Disabled => None,
            Self::Any => Some(Trigger::Both),
            Self::Assert | Self::Release => Some(if matches!(self, Self::Assert) ^ active_low {
                Trigger::Rising
            } else {
                Trigger::Falling
            }),
        }
    }
}
/// One configured control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Button<P> {
    /// Input type and polarity.
    pub source: Source<P>,
    /// Input code within the event class.
    pub code: u16,
    /// Key, switch or axis.
    pub action: Action,
    /// Quiet interval for a GPIO, or release delay for an IRQ.
    pub debounce: Duration,
    /// Suspend behavior.
    pub wake: Wake,
    /// Caller owns an independently maskable interrupt.
    pub can_disable: bool,
}

impl<P: Copy> Button<P> {
    /// Linux GPIO key defaults. Use zero delay when hardware already
    /// applies the requested debounce.
    #[must_use]
    pub const fn key(line: Line<P>, code: u16) -> Self {
        Self {
            source: Source::Gpio(line),
            code,
            action: Action::Key,
            debounce: ms(5),
            wake: Wake::Disabled,
            can_disable: false,
        }
    }
    /// Emit only active transitions for absolute controls.
    #[must_use]
    pub const fn event(&self, active: bool) -> Option<Event> {
        let value = match self.action {
            Action::Absolute(v) if active => v,
            Action::Absolute(_) => return None,
            Action::Key | Action::Switch => active as i32,
        };
        Some(Event {
            action: self.action,
            code: self.code,
            value,
        })
    }
}
/// Input configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<P, const N: usize> {
    /// Parallel controls, indexed by the caller.
    pub buttons: [Button<P>; N],
}

/// One input change.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// Event class.
    pub action: Action,
    /// Key, switch or axis number.
    pub code: u16,
    /// Logical state or axis value.
    pub value: i32,
}

/// Requested parent interrupt configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Route {
    /// Unmask this source.
    pub enabled: bool,
    /// GPIO trigger, absent for an IRQ-only button or disabled line.
    pub trigger: Option<Trigger>,
    /// Arm this source for wakeup.
    pub wakeup: bool,
}

/// Immediate events in order. An interrupt-only pulse without a delay
/// reports both its press and its release.
pub type Immediate = [Option<Event>; 2];
/// Scan result indexed by button. Publish all changes before synchronizing.
pub type Batch<const N: usize> = [Option<Event>; N];
/// Diagnostic name.
pub const DEVICE: &str = "gpio-keys";
