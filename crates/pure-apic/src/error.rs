//! What can go wrong, as data.

use pure_hw::{Timeout, WaitError};

use crate::regs::{ESR_REASONS, Esr};

/// A failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// A register read as all ones: nothing answers at this address
    /// (`bad_ioapic_register`: "registers return all ones, skipping!").
    ControllerGone,
    /// The caller passed something the APIC cannot take.
    Invalid(Invalid),
    /// The hardware or request is outside what this driver implements.
    Unsupported(Unsupported),
    /// The previous IPI is still being sent (`APIC_ICR_BUSY`); try again.
    /// The data path's `WouldBlock`: Linux spins in
    /// `apic_mem_wait_icr_idle()` here, the caller decides.
    Busy,
    /// `APIC_ESR` reported an error after an IPI was sent
    /// (`wakeup_secondary_cpu_via_init`: "APIC delivery error").
    Delivery(Esr),
    /// A level-triggered I/O APIC pin's remote IRR would not clear
    /// (`clear_IO_APIC_pin`: "Unable to reset IRR").
    RemoteIrrStuck {
        /// The pin.
        pin: u8,
    },
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `APIC_ICR_BUSY` to clear (`apic_mem_wait_icr_idle_timeout`,
    /// `safe_apic_wait_icr_idle`; "APIC never delivered???").
    IcrIdle,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A vector the APIC refuses (0-15 raise "illegal vector" in `ESR`).
    Vector {
        /// The vector.
        vector: u8,
    },
    /// A destination that does not fit the register (an APIC ID above
    /// 255 in xAPIC mode or in an I/O APIC entry without an extended
    /// destination ID).
    Dest {
        /// The destination.
        id: u32,
    },
    /// A redirection-table pin past the I/O APIC's last entry.
    Pin {
        /// The pin.
        pin: u8,
        /// Entries the I/O APIC has.
        entries: u8,
    },
    /// A delivery mode an I/O APIC entry cannot hold (STARTUP, remote read).
    DeliveryMode,
    /// A caller buffer (saved redirection entries) is too small.
    BufferTooSmall {
        /// Entries needed.
        need: usize,
        /// Entries given.
        have: usize,
    },
    /// A zero timer period or initial count where one is required.
    ZeroCount,
}

/// What this driver does not implement or the hardware does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// The local APIC is disabled in `MSR_IA32_APICBASE` (or absent).
    ApicDisabled,
    /// The CPU has no x2APIC (`X86_FEATURE_X2APIC` clear).
    NoX2Apic,
    /// x2APIC is locked on by firmware (`x2apic_hw_locked`: "Cannot
    /// disable locked x2apic").
    X2ApicLocked,
    /// The APIC ID does not fit xAPIC mode ("Cannot disable x2apic, id").
    X2ApicIdTooLarge {
        /// The ID.
        id: u32,
    },
    /// The CPU has no usable TSC-deadline timer (absent, or disabled by
    /// `apic_validate_deadline_timer`'s errata table).
    NoTscDeadline,
    /// The timer calibrated below 1 MHz ("APIC frequency too slow,
    /// disabling apic timer").
    TimerTooSlow {
        /// The measured input clock.
        hz: u64,
    },
    /// The I/O APIC's ID did not change when written ("Unable to change
    /// apic_id!").
    IoApicIdFixed,
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
    }
}

impl From<Unsupported> for Error {
    fn from(e: Unsupported) -> Self {
        Error::Unsupported(e)
    }
}

impl Error {
    /// Map a wait failure: all ones is the APIC gone, a timeout names what
    /// was polled.
    #[must_use]
    pub const fn from_wait(what: Wait, e: WaitError) -> Self {
        match e {
            WaitError::Gone => Error::ControllerGone,
            WaitError::Timeout(t) => Error::Timeout {
                waiting_for: what,
                timeout: t,
            },
        }
    }
}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Wait::IcrIdle => "IPI delivery (APIC_ICR busy bit clear)",
        })
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "timed out waiting for {waiting_for}: {timeout}"),
            Error::ControllerGone => f.write_str("APIC not responding (register reads all ones)"),
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
            Error::Busy => f.write_str("previous IPI still pending (ICR busy)"),
            Error::Delivery(esr) => {
                write!(f, "APIC delivery error (ESR {:#x}", esr.0)?;
                for (i, why) in ESR_REASONS.iter().enumerate() {
                    if esr.0 & (1 << i) != 0 {
                        write!(f, ": {why}")?;
                    }
                }
                f.write_str(")")
            }
            Error::RemoteIrrStuck { pin } => write!(f, "unable to reset IRR for pin {pin}"),
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::Vector { vector } => write!(f, "vector {vector:#x} is reserved"),
            Invalid::Dest { id } => write!(f, "destination {id:#x} does not fit"),
            Invalid::Pin { pin, entries } => {
                write!(f, "pin {pin} past the {entries} redirection entries")
            }
            Invalid::DeliveryMode => f.write_str("delivery mode not valid in a redirection entry"),
            Invalid::BufferTooSmall { need, have } => {
                write!(f, "buffer of {have} entries, need {need}")
            }
            Invalid::ZeroCount => f.write_str("zero count"),
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::ApicDisabled => f.write_str("local APIC disabled in IA32_APIC_BASE"),
            Unsupported::NoX2Apic => f.write_str("no x2APIC"),
            Unsupported::X2ApicLocked => f.write_str("x2APIC locked by firmware"),
            Unsupported::X2ApicIdTooLarge { id } => {
                write!(f, "APIC ID {id:#x} needs x2APIC mode")
            }
            Unsupported::NoTscDeadline => f.write_str("no usable TSC-deadline timer"),
            Unsupported::TimerTooSlow { hz } => write!(f, "APIC timer at {hz} Hz is too slow"),
            Unsupported::IoApicIdFixed => f.write_str("I/O APIC ID cannot be changed"),
        }
    }
}

impl core::error::Error for Error {}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;

#[cfg(test)]
mod tests {
    use super::*;
    use core::time::Duration;
    use std::format;

    #[test]
    fn displays() {
        let t = Error::from_wait(
            Wait::IcrIdle,
            WaitError::Timeout(Timeout {
                after: Duration::from_millis(100),
            }),
        );
        assert!(format!("{t}").contains("ICR"));
        assert_eq!(
            Error::from_wait(Wait::IcrIdle, WaitError::Gone),
            Error::ControllerGone
        );
        assert!(format!("{}", Error::ControllerGone).contains("all ones"));
        assert!(format!("{}", Error::Busy).contains("busy"));
        assert!(format!("{}", Error::Delivery(Esr(0x24))).contains("Send illegal vector"));
        assert!(format!("{}", Error::RemoteIrrStuck { pin: 3 }).contains("pin 3"));
        for i in [
            Invalid::Vector { vector: 1 },
            Invalid::Dest { id: 300 },
            Invalid::Pin {
                pin: 30,
                entries: 24,
            },
            Invalid::DeliveryMode,
            Invalid::BufferTooSmall { need: 24, have: 1 },
            Invalid::ZeroCount,
        ] {
            assert!(format!("{}", Error::from(i)).starts_with("invalid"));
        }
        for u in [
            Unsupported::ApicDisabled,
            Unsupported::NoX2Apic,
            Unsupported::X2ApicLocked,
            Unsupported::X2ApicIdTooLarge { id: 300 },
            Unsupported::NoTscDeadline,
            Unsupported::TimerTooSlow { hz: 5 },
            Unsupported::IoApicIdFixed,
        ] {
            assert!(format!("{}", Error::from(u)).starts_with("unsupported"));
        }
    }
}
