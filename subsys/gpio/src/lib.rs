//! GPIO line operations shared by pin controllers and board code.
//!
//! Drivers address pins in their own numbering. [`Line`] translates
//! logical to physical state at the boundary. The board configures mux,
//! pull and drive strength before lending exclusive use to a client.
//! No interrupt handler performs a timed delay.
#![no_std]
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, Sleep, error::BusError};

/// Diagnostic name.
pub const DEVICE: &str = "gpio";
/// Input bias.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bias {
    /// Pull disabled.
    None,
    /// Pull down.
    Down,
    /// Pull up.
    Up,
}
pub use hw::irq::Trigger;
pub mod input;
mod level;
pub use level::Level;
pub mod mux;
pub mod output;
pub use input::Input;
pub use output::Output;
/// Synchronous GPIO data path. Configuration stays with the controller.
pub trait Gpio {
    /// Local pin address.
    type Pin: Copy;
    /// Controller fault.
    type Error;
    /// Sample a physical input.
    fn get(&self, pin: Self::Pin) -> Result<bool, Self::Error>;
    /// Update a configured output.
    fn set(&mut self, pin: Self::Pin, high: bool) -> Result<(), Self::Error>;
}

/// Optional bidirectional line control. The host first configures
/// the mux, disables interrupts and selects electrical parameters.
/// Changing direction preserves bias, drive strength and other pads.
pub trait Direction: Gpio {
    /// Switch an owned GPIO to input (`None`) or output with an initial
    /// physical level. Preload the value before enabling output drive.
    fn set_direction(&mut self, pin: Self::Pin, level: Option<bool>) -> Result<(), Self::Error>;
}

/// Optional pin interrupt delivery on a synchronous bank.
///
/// Only the worker changes delivery or muxes. Serialize these operations
/// with the controller's own read/ack handle for the same line. This
/// interface covers the GPIO block. The kernel owns the parent interrupt
/// route, synchronization, priority drop and deactivation.
pub trait Interrupt: Gpio {
    /// Configure an input and unmask it. Clears stale pending state.
    /// Sample the level immediately on return for protocols whose
    /// producer may have asserted the line while masked.
    fn interrupt(&mut self, pin: Self::Pin, trigger: Trigger) -> Result<(), Self::Error>;
    /// Stop forwarding the source. Synchronize any in-flight handler
    /// separately before allowing a pin or bus ownership transition.
    fn mask(&mut self, pin: Self::Pin) -> Result<(), Self::Error>;
    /// Test and acknowledge the GPIO latch. A level source can reassert
    /// until the client has drained the device behind the line.
    fn take_irq(&mut self, pin: Self::Pin) -> Result<bool, Self::Error>;
}

/// Board mapping for one logical signal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Line<P> {
    /// Controller-specific pin.
    pub pin: P,
    /// Logical true means low voltage.
    pub active_low: bool,
}
impl<P: Copy> Line<P> {
    /// Map between logical and physical polarities in either direction.
    pub const fn invert_if_needed(self, state: bool) -> bool {
        state ^ self.active_low
    }
    /// Translate a logical assertion or release to the physical
    /// trigger required by [`Interrupt::interrupt`]. Logical rising
    /// means assertion, logical high means asserted. Both edges remain
    /// both edges. A physical trigger is already translated and should
    /// be passed directly to the GPIO controller.
    #[must_use]
    pub const fn trigger(self, logical: Trigger) -> Trigger {
        match (self.active_low, logical) {
            (false, t) => t,
            (true, Trigger::Rising) => Trigger::Falling,
            (true, Trigger::Falling) => Trigger::Rising,
            (true, Trigger::High) => Trigger::Low,
            (true, Trigger::Low) => Trigger::High,
            (true, Trigger::Both) => Trigger::Both,
        }
    }
    /// Logical input state.
    pub fn read<G: Gpio<Pin = P> + ?Sized>(self, g: &G) -> Result<bool, G::Error> {
        g.get(self.pin).map(|v| self.invert_if_needed(v))
    }
    /// Set a logical output.
    pub fn write<G: Gpio<Pin = P> + ?Sized>(self, g: &mut G, on: bool) -> Result<(), G::Error> {
        g.set(self.pin, self.invert_if_needed(on))
    }
    /// Drive and immediately sample an output with reliable readback.
    /// Use on push-pull pins whose controller provides the output level
    /// on read. Do not use for input-only samples, shared open-drain
    /// signals or pins that need a settling delay before sampling.
    ///
    /// A mismatch reports [`hw::Kind::Device`]. A bus failure or mismatch
    /// leaves the output state uncertain. Keep ownership until the safe
    /// level has been confirmed or the hardware has been quiesced.
    pub fn write_checked<G: Gpio<Pin = P> + ?Sized>(
        self,
        g: &mut G,
        on: bool,
    ) -> Result<(), hw::Kind>
    where
        G::Error: BusError,
    {
        self.write(g, on).map_err(|e| e.bus_kind())?;
        self.verify(g, on)
    }
    fn verify<G: Gpio<Pin = P> + ?Sized>(self, g: &G, on: bool) -> Result<(), hw::Kind>
    where
        G::Error: BusError,
    {
        if self.read(g).map_err(|e| e.bus_kind())? == on {
            Ok(())
        } else {
            Err(hw::Kind::Device)
        }
    }
    /// Switch to input or drive an initial logical level.
    pub fn set_direction<G: Direction<Pin = P> + ?Sized>(
        self,
        g: &mut G,
        level: Option<bool>,
    ) -> Result<(), G::Error> {
        g.set_direction(self.pin, level.map(|v| self.invert_if_needed(v)))
    }
    /// Configure a push-pull output and sample its initial logical level.
    /// The readback and recovery requirements match [`Self::write_checked`].
    /// This checks the observed level only. Pin mux and direction checks
    /// remain the responsibility of the GPIO provider.
    pub fn output_checked<G: Direction<Pin = P> + ?Sized>(
        self,
        g: &mut G,
        on: bool,
    ) -> Result<(), hw::Kind>
    where
        G::Error: BusError,
    {
        self.set_direction(g, Some(on)).map_err(|e| e.bus_kind())?;
        self.verify(g, on)
    }
    /// Assert, hold, release and settle. On cancellation drive the line
    /// to its safe state before allowing a new user.
    pub fn pulse<G: Gpio<Pin = P> + ?Sized, H: Sleep + ?Sized>(
        self,
        g: &mut G,
        h: &H,
        hold: Duration,
        settle: Duration,
    ) -> impl core::future::Future<Output = Result<(), G::Error>> {
        self.pulse_with(g, h, hold, settle, Self::write)
    }
    /// Assert and release a push-pull output with immediate, reliable
    /// readback on both edges. Observe the hold and settle delays only
    /// after the corresponding level is confirmed. The restrictions of
    /// [`Self::write_checked`] apply. On error or cancellation retain the
    /// output until recovery and repeat the full pulse before use.
    pub fn pulse_checked<G: Gpio<Pin = P> + ?Sized, H: Sleep + ?Sized>(
        self,
        g: &mut G,
        h: &H,
        hold: Duration,
        settle: Duration,
    ) -> impl core::future::Future<Output = Result<(), hw::Kind>>
    where
        G::Error: BusError,
    {
        self.pulse_with(g, h, hold, settle, Self::write_checked)
    }
    async fn pulse_with<G: ?Sized, H: Sleep + ?Sized, E>(
        self,
        g: &mut G,
        h: &H,
        hold: Duration,
        settle: Duration,
        drive: impl Fn(Self, &mut G, bool) -> Result<(), E>,
    ) -> Result<(), E> {
        drive(self, g, true)?;
        hw::wait::delay(h, hold).await;
        drive(self, g, false)?;
        hw::wait::delay(h, settle).await;
        Ok(())
    }
}

/// Stable-state debounce for a key. Sample on an edge and again at
/// [`Key::deadline`]. A bounce restarts the interval.
#[derive(Clone, Copy, Debug)]
pub struct Key {
    period: Duration,
    pressed: bool,
    deadline: Option<Instant>,
}
impl Key {
    /// Start released.
    pub const fn new(period: Duration) -> Self {
        Self {
            period,
            pressed: false,
            deadline: None,
        }
    }
    /// Last published state.
    pub const fn pressed(&self) -> bool {
        self.pressed
    }
    /// Next necessary sample if no edge arrives first.
    pub const fn deadline(&self) -> Option<Instant> {
        self.deadline
    }
    /// In IRQ-driven operation every edge defers sampling for a new
    /// debounce interval. No bus access is required in the interrupt.
    pub fn edge(&mut self, now: Instant) {
        self.deadline = Some(now.saturating_add(self.period));
    }
    /// Publish a known stable state after an idle deadline, at initial
    /// handoff or on resume. Discard pending bounce history.
    pub fn commit(&mut self, pressed: bool) -> Option<bool> {
        self.deadline = None;
        let changed = self.pressed != pressed;
        self.pressed = pressed;
        changed.then_some(pressed)
    }
    /// Report only committed transitions.
    pub fn sample(&mut self, now: Instant, pressed: bool) -> Option<bool> {
        if self.pressed == pressed {
            self.deadline = None;
            return None;
        }
        let deadline = self
            .deadline
            .get_or_insert_with(|| now.saturating_add(self.period));
        if *deadline > now {
            return None;
        }
        self.commit(pressed)
    }
}

#[cfg(kani)]
mod proofs;
