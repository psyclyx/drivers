//! Secure JTAG telemetry shared by the security and application processors.
//! Reports describe the instant sampled by firmware. They grant no authority.

use core::time::Duration;

/// Enforcement and authentication bits of a valid hardware reply.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Access {
    /// Hardware reports that enforcement is disabled.
    Open,
    /// Enforcement is active and authentication has not passed.
    Locked,
    /// Enforcement is active and authentication has passed.
    Authenticated,
}

/// Successful SJTAG status register sample, including vendor fields.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Status(u32);

impl Status {
    /// Retain a failed command's complete status word for diagnostics.
    /// Bits 30:28 carry the command error, independently of IPC success.
    pub const fn decode(raw: u32) -> Result<Self, u32> {
        if (raw >> 28) & 7 != 0 {
            Err(raw)
        } else {
            Ok(Self(raw))
        }
    }

    /// Original firmware word.
    #[must_use]
    pub const fn raw(self) -> u32 {
        self.0
    }

    /// Progress code. Its high bit also reports authentication success.
    #[must_use]
    pub const fn progress(self) -> u8 {
        ((self.0 >> 6) & 7) as u8
    }

    /// Hardware state code.
    #[must_use]
    pub const fn state(self) -> u8 {
        ((self.0 >> 16) & 7) as u8
    }

    /// Hardware message code.
    #[must_use]
    pub const fn message(self) -> u8 {
        ((self.0 >> 20) & 7) as u8
    }

    /// Enforcement at the time of this sample, independent of consent.
    #[must_use]
    pub const fn access(self) -> Access {
        if self.0 & (1 << 4) == 0 {
            Access::Open
        } else if self.0 & (1 << 8) == 0 {
            Access::Locked
        } else {
            Access::Authenticated
        }
    }
}

/// Status and debug timer sampled by one firmware command.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Report {
    /// Hardware status returned with the timer.
    pub status: Status,
    /// User consent reported by GSA. Absent on DBGC or when unknown.
    pub consent: Option<bool>,
    /// Raw firmware count. The timebase belongs to this endpoint.
    pub ticks: u32,
}

impl Report {
    /// Decode GSA's fixed-width reply in mailbox order.
    pub const fn from_gsa([allowed, raw, ticks]: [u32; 3]) -> Result<Self, u32> {
        let status = match Status::decode(raw) {
            Ok(status) => status,
            Err(error) => return Err(error),
        };
        let consent = if allowed == u32::MAX {
            None
        } else {
            Some(allowed != 0)
        };
        Ok(Self {
            status,
            consent,
            ticks,
        })
    }

    /// Duration represented by the counter. Zero means no timebase was supplied.
    #[must_use]
    pub fn duration(self, ms_per_tick: u32) -> Option<Duration> {
        if ms_per_tick == 0 {
            return None;
        }
        Some(Duration::from_millis(
            u64::from(self.ticks) * u64::from(ms_per_tick),
        ))
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;

    #[kani::proof]
    fn sjtag_fields_and_counter() {
        let [policy, raw, ticks]: [u32; 3] = kani::any();
        match Report::from_gsa([policy, raw, ticks]) {
            Err(e) => assert!(e == raw && raw & 0x7000_0000 != 0),
            Ok(r) => {
                assert_eq!(raw & 0x7000_0000, 0);
                assert_eq!(r.consent.is_none(), policy == u32::MAX);
                assert_eq!(r.consent == Some(false), policy == 0);
                assert_eq!(r.status.access() == Access::Open, raw & 16 == 0);
                assert_eq!(
                    r.status.access() == Access::Authenticated,
                    raw & 0x110 == 0x110
                );
                assert_eq!(r.status.progress() & 4 != 0, raw & 256 != 0);
                let period: u32 = kani::any();
                assert_eq!(r.duration(period).is_some(), period != 0);
            }
        }
    }
}
