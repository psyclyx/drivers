//! # halos-fp-tee
//!
//! Trusted fingerprint sideband control for FPC1020 and Goodix sensors.
//! linux: drivers/input/oplus_fp_drivers, fpc1020_tee.c, gf_spi.c,
//! gf_platform.c and gf_netlink.c, and the OnePlus 15's unified driver
//! biometrics/fingerprints/bsp/uff.
//!
//! ## Layers
//!
//! [`Controller`] manages rails, reset, optional clocks and wake events.
//! [`Event`] encodes the Goodix notification payload, [`Notice`] the
//! unified driver's record. [`straps`] samples
//! caller-selected identification pins before chip selection.
//!
//! ## Who owns what
//!
//! The platform supplies pins, supplies, demand IDs, a clock provider
//! and physical IRQ routing. It owns wake timers and event queues.
//! The trusted environment owns SPI, data and biometric operations.
//!
//! ## Concurrency contract
//!
//! Serialize the controller, including threaded IRQ and touch callbacks.
//! Mask at the interrupt controller before changing power. Quiesce the
//! trusted client before dropping clock or regulator votes. If a control
//! future is cancelled, release pending clock votes then retry shutdown.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | fpc1020_probe, gf_parse_dts |
//! | Start | [`Controller::start`] | vreg_setup, gf_power_on, gf_hw_reset |
//! | Hold reset | [`Controller::power_up`] | gf_power_on |
//! | Release | [`Controller::reset`] | gf_hw_reset |
//! | Arm | [`Controller::arm`] | fpc1020_enable_irq, gf_enable_irq |
//! | Work | [`Controller::interrupt`] | fpc1020_irq_handler, gf_irq |
//! | Recover | [`Controller::cycle`] | gf_power_reset |
//! | Stop | [`Controller::shutdown`] | gf_power_off |
//!
//! ## Wiring it into a kernel
//!
//! Configure the IRQ input and inactive outputs first. Use [`Config::trigger`]
//! for one-shot interrupt delivery. Mirror [`Controller::armed`] at the
//! interrupt and wake controller. Honor [`Wake`] in the host suspend path.
//! Use a distinct regulator vote per supply index and a distinct clock port
//! per client. No firmware, pin numbers or board defaults are embedded.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "fp-tee";
#[cfg(kani)]
mod proofs;

mod control;
pub mod error;
mod event;
mod notice;
pub use control::{Controller, State, Wake};
use core::time::Duration;
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use event::{Event, NOTICE_SIZE, Touch};
use gpio::{Gpio, Line, Trigger};
use hw::{error::BusError, time::ms};
pub use notice::{DETAIL, Notice, RECORD_SIZE};

/// Maximum number of power sequence entries. linux: FP_MAX_PWR_LIST_LEN.
pub const MAX_RAILS: usize = 4;
/// Highest core clock requested by gf_probe, in hertz.
pub const CORE_MAX: u64 = 1_000_000;
/// Physical interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Chip {
    /// Capacitive, IRQ initially masked.
    Fpc1020,
    /// Optical, IRQ initially enabled.
    Goodix,
}

/// One power operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Supply<P> {
    /// Select a voltage or performance level.
    Regulator {
        /// Index in the caller's regulator slice.
        index: u8,
        /// Nonzero enabled minimum.
        level: u16,
    },
    /// Active-high or active-low enable pin.
    Enable(Line<P>),
    /// Supply managed externally.
    Automatic,
}

/// One supply and minimum post-enable delay.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rail<P> {
    /// Operation.
    pub supply: Supply<P>,
    /// Additional settling interval only on enable.
    pub delay: Duration,
}

/// Independently controlled SPI gates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clocks<I> {
    /// Core clock.
    pub core: I,
    /// Interface clock.
    pub interface: I,
    /// Caller-selected supported rate or gate only.
    pub rate: Option<u64>,
}

impl<I: Eq> Clocks<I> {
    /// Choose the highest exact core rate at or below [`CORE_MAX`] from
    /// the provider's rate table. An empty table cannot satisfy a rate vote.
    /// linux: spi_clk_max_rate and spi_clock_set.
    pub fn select(core: I, interface: I, rates: &[u64]) -> Result<Self> {
        if core == interface {
            return Err(error::CONFIG);
        }
        let rate = rates
            .iter()
            .copied()
            .filter(|r| (1..=CORE_MAX).contains(r))
            .max()
            .ok_or(Error::Unsupported(Unsupported::Rate))?;
        Ok(Self {
            core,
            interface,
            rate: Some(rate),
        })
    }
}

/// Power, reset and wake timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Goodix final hold after each power change.
    pub settle: Duration,
    /// Goodix hardware reset hold.
    pub pulse: Duration,
    /// Goodix hardware reset recovery.
    pub release: Duration,
    /// Goodix power-reset off interval.
    pub off: Duration,
    /// Additional reset hold after the supplies return in a power reset.
    pub restore: Duration,
    /// Goodix power-reset recovery.
    pub restart: Duration,
    /// Timed host command wake hold.
    pub command: Duration,
    /// IRQ and optical touch wake hold.
    pub interrupt: Duration,
}

impl Timeouts {
    /// gf_power_on/off, gf_hw_reset, gf_power_reset, and both IRQ handlers.
    pub const LINUX: Self = Self {
        settle: ms(30),
        pulse: ms(5),
        release: ms(10),
        off: ms(50),
        restore: Duration::ZERO,
        restart: ms(3),
        command: ms(1000),
        interrupt: ms(500),
    };
    /// The unified driver holds reset for another 10 ms in a power reset.
    /// linux: uff fp_platform.c fp_power_on, fp_hw_reset and fp_power_reset,
    /// fp_driver.c FP_IOC_RESET.
    pub const UFF: Self = Self {
        restore: ms(10),
        ..Self::LINUX
    };
}
/// Supplied physical resources.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a, P, I = ()> {
    /// Device family.
    pub chip: Chip,
    /// Interrupt input.
    pub irq: Line<P>,
    /// Reset assertion, required only on Goodix.
    pub reset: Option<Line<P>>,
    /// Power sequence in application order.
    pub rails: &'a [Rail<P>],
    /// Goodix SPI clocks if controlled by the host.
    pub clocks: Option<Clocks<I>>,
    /// Power and wake timing.
    pub timeouts: Timeouts,
}

impl<P: Copy + Eq, I: Copy + Eq> Config<'_, P, I> {
    /// Edge for the IRQ line. The reference driver uses active high.
    pub const fn trigger(self) -> Trigger {
        if self.irq.active_low {
            Trigger::Falling
        } else {
            Trigger::Rising
        }
    }
    fn valid(&self) -> bool {
        let optical = self.chip == Chip::Goodix;
        if self.rails.len() > MAX_RAILS
            || self.reset.is_some() != optical
            || self.reset.is_some_and(|x| x.pin == self.irq.pin)
        {
            return false;
        }
        if let Some(c) = self.clocks
            && (!optical
                || c.core == c.interface
                || c.rate.is_some_and(|v| !(1..=CORE_MAX).contains(&v)))
        {
            return false;
        }
        for (k, item) in self.rails.iter().enumerate() {
            match item.supply {
                Supply::Regulator { index, level } => {
                    if level == 0
                        || self.rails[..k]
                            .iter()
                            .any(|r| matches!(r.supply,Supply::Regulator{index:i,..} if i==index))
                    {
                        return false;
                    }
                }
                Supply::Enable(line) => {
                    if line.pin == self.irq.pin
                        || self.reset.is_some_and(|r| r.pin == line.pin)
                        || self.rails[..k]
                            .iter()
                            .any(|r| matches!(r.supply,Supply::Enable(l) if l.pin==line.pin))
                    {
                        return false;
                    }
                }
                Supply::Automatic => {}
            }
        }
        true
    }
}
/// Borrowed power resources. Supply indexes address `regulators`.
pub struct Power<'a, G, R, B: ?Sized = ()> {
    /// Preconfigured GPIOs.
    pub gpio: &'a mut G,
    /// Regulator votes, each dedicated to this controller.
    pub regulators: &'a mut [R],
    /// Provider transport.
    pub bus: &'a mut B,
}
/// Read up to three logical strap values, least significant first.
/// The caller selects the chip according to its own mapping.
pub fn straps<G: Gpio + ?Sized>(gpio: &G, lines: &[Line<G::Pin>]) -> Result<u8>
where
    G::Error: BusError,
{
    if lines.len() > 3 {
        return Err(error::CONFIG);
    }
    let mut id = 0;
    for (i, line) in lines.iter().enumerate() {
        id |= u8::from(line.read(gpio).map_err(error::gpio)?) << i;
    }
    Ok(id)
}
