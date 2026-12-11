//! What can go wrong, as data.

use crate::regs::Esr;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `APIC_ICR_BUSY` to clear (`apic_mem_wait_icr_idle_timeout`,
        /// `safe_apic_wait_icr_idle`; "APIC never delivered???").
        IcrIdle => "IPI delivery (APIC_ICR busy bit clear)",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A vector the APIC refuses (0-15 raise "illegal vector" in `ESR`).
        Vector { vector: u8 } => "vector {vector:#x} is reserved",
        /// A destination that does not fit the register (an APIC ID above
        /// 255 in xAPIC mode or in an I/O APIC entry without an extended
        /// destination ID).
        Dest { id: u32 } => "destination {id:#x} does not fit",
        /// A redirection-table pin past the I/O APIC's last entry.
        Pin { pin: u8, entries: u8 } => "pin {pin} past the {entries} redirection entries",
        /// A delivery mode an I/O APIC entry cannot hold (STARTUP, remote read).
        DeliveryMode => "delivery mode not valid in a redirection entry",
        /// A caller buffer (saved redirection entries) is too small.
        BufferTooSmall { need: usize, have: usize } => "buffer of {have} entries, need {need}",
        /// A zero timer period or initial count where one is required.
        ZeroCount => "zero count",
    }
    /// What this driver does not implement or the hardware does not offer.
    pub enum Unsupported {
        /// The local APIC is disabled in `MSR_IA32_APICBASE` (or absent).
        ApicDisabled => "local APIC disabled in IA32_APIC_BASE",
        /// The CPU has no x2APIC (`X86_FEATURE_X2APIC` clear).
        NoX2Apic => "no x2APIC",
        /// x2APIC is locked on by firmware (`x2apic_hw_locked`: "Cannot
        /// disable locked x2apic").
        X2ApicLocked => "x2APIC locked by firmware",
        /// The APIC ID does not fit xAPIC mode ("Cannot disable x2apic, id").
        X2ApicIdTooLarge { id: u32 } => "APIC ID {id:#x} needs x2APIC mode",
        /// The CPU has no usable TSC-deadline timer (absent, or disabled by
        /// `apic_validate_deadline_timer`'s errata table).
        NoTscDeadline => "no usable TSC-deadline timer",
        /// The timer calibrated below 1 MHz ("APIC frequency too slow,
        /// disabling apic timer").
        TimerTooSlow { hz: u64 } => "APIC timer at {hz} Hz is too slow",
        /// The I/O APIC's ID did not change when written ("Unable to change
        /// apic_id!").
        IoApicIdFixed => "I/O APIC ID cannot be changed",
    }
    /// What the APIC reported.
    pub enum Fault {
        /// The previous IPI is still being sent (`APIC_ICR_BUSY`); try
        /// again. The data path's `WouldBlock`: Linux spins in
        /// `apic_mem_wait_icr_idle()` here, the caller decides.
        Busy => "previous IPI still pending (ICR busy)",
        /// `APIC_ESR` reported an error after an IPI was sent
        /// (`wakeup_secondary_cpu_via_init`: "APIC delivery error").
        Delivery(Esr) => "APIC delivery error ({})",
        /// A level-triggered I/O APIC pin's remote IRR would not clear
        /// (`clear_IO_APIC_pin`: "Unable to reset IRR").
        RemoteIrrStuck { pin: u8 } => "unable to reset IRR for pin {pin}",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::time::ms;
    use hw::{Timeout, Waited};
    use std::format;

    #[test]
    fn displays() {
        let t: Error = Waited::TimedOut {
            what: Wait::IcrIdle,
            timeout: Timeout::new(ms(100)),
        }
        .into();
        assert!(format!("{t}").contains("ICR"));
        assert_eq!(
            Error::from(Waited::Gone {
                what: Wait::IcrIdle
            }),
            Error::Gone
        );
        assert!(format!("{}", Error::from(Fault::Busy)).contains("busy"));
        assert!(
            format!("{}", Error::from(Fault::Delivery(Esr(0x24)))).contains("Send illegal vector")
        );
        assert!(format!("{}", Error::from(Fault::RemoteIrrStuck { pin: 3 })).contains("pin 3"));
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
