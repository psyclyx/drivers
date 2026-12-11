//! Vendor-keyed behaviour of the TIS interface (`tpm_tis_core.c`:
//! `enum tpm_tis_flags`, `tpm_tis_core_init`'s vendor checks,
//! `vendor_timeout_overrides[]`, `tpm_tis_req_canceled`).
//!
//! A TPM is not a PCI function; its identity is the 32-bit `TPM_DID_VID`
//! register (vendor id low, device id high), so the tables here are keyed
//! on [`DidVid`] rather than `pure_hw::PciId`.

use core::time::Duration;

use pure_hw::flags;

use crate::regs::vid;

/// `TPM_DID_VID`: vendor id in the low half, device id in the high half.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct DidVid(pub u32);

impl DidVid {
    /// From a vendor and device id.
    #[must_use]
    pub const fn new(vendor: u16, device: u16) -> Self {
        Self((device as u32) << 16 | vendor as u32)
    }
    /// The vendor id (`TPM_VID_*`).
    #[inline]
    #[must_use]
    pub const fn vendor(self) -> u16 {
        self.0 as u16
    }
    /// The device id.
    #[inline]
    #[must_use]
    pub const fn device(self) -> u16 {
        (self.0 >> 16) as u16
    }
    /// All ones: nothing on the bus.
    #[inline]
    #[must_use]
    pub const fn is_gone(self) -> bool {
        self.0 == u32::MAX
    }
}

impl core::fmt::Display for DidVid {
    /// `vendor-id 0x%X, device-id 0x%X` as `tpm_tis_core_init` logs it.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "vendor-id {:#X}, device-id {:#X}",
            self.vendor(),
            self.device()
        )
    }
}

flags! {
    /// TIS behaviour flags, bit-compatible with Linux `enum tpm_tis_flags`.
    pub struct TisFlags(u32) {
        /// The chip's `TPM_STS_DATA_EXPECT` is unreliable; do not check it
        /// (Intel iTPM, `probe_itpm`).
        ITPM_WORKAROUND = 0, "TPM_TIS_ITPM_WORKAROUND";
        /// An invalid `TPM_STS` was seen once (logged once).
        INVALID_STATUS = 1, "TPM_TIS_INVALID_STATUS";
        /// Use the spec's cancellation test (`status == COMMAND_READY`)
        /// rather than the Winbond/STM vendor forms.
        DEFAULT_CANCELLATION = 2, "TPM_TIS_DEFAULT_CANCELLATION";
        /// The interrupt was seen to work.
        IRQ_TESTED = 3, "TPM_TIS_IRQ_TESTED";
        /// Retry a send whose `stsValid` wait timed out (Infineon).
        STATUS_VALID_RETRY = 4, "TPM_TIS_STATUS_VALID_RETRY";
        /// Sleep `TPM_TIMEOUT` after relinquishing a locality (Winbond 0x00FE).
        SETTLE_AFTER_RELINQUISH = 5, "TPM_TIS_SETTLE_AFTER_RELINQUISH";
    }
}

/// `tpm_tis_core_init`'s vendor checks: the flags a chip starts with.
#[must_use]
pub fn tis_flags(id: DidVid) -> TisFlags {
    let mut f = TisFlags::NONE;
    if id.vendor() == vid::IFX {
        f |= TisFlags::STATUS_VALID_RETRY;
    }
    if id.vendor() == vid::WINBOND && id.device() == 0x00FE {
        f |= TisFlags::SETTLE_AFTER_RELINQUISH;
    }
    f
}

/// `tpm_tis_req_canceled`: does `status` mean the command was cancelled?
/// Winbond and STM chips report it with `stsValid` set; the spec form is a
/// bare `commandReady`.
#[inline]
#[must_use]
pub const fn req_canceled(vendor: u16, flags: TisFlags, status: u8) -> bool {
    const VALID: u8 = 0x80;
    const COMMAND_READY: u8 = 0x40;
    if !flags.contains(TisFlags::DEFAULT_CANCELLATION) {
        match vendor {
            vid::WINBOND => return status == VALID || status == VALID | COMMAND_READY,
            vid::STM => return status == VALID | COMMAND_READY,
            _ => {}
        }
    }
    status == COMMAND_READY
}

/// The `usleep_range(timeout_min, timeout_max)` between status polls on an
/// Atmel TPM 1.2: `TIS_TIMEOUT_MIN/MAX_ATML` (`tpm_tis_core_init`:
/// `vendor_id == TPM_VID_ATML && !TPM2`); `None` means Linux's default
/// `TPM_TIMEOUT_USECS_MIN/MAX` (in `Timeouts`).
#[must_use]
pub const fn atml_stat_poll_range(id: DidVid, tpm2: bool) -> Option<(Duration, Duration)> {
    if id.vendor() == vid::ATML && !tpm2 {
        Some((Duration::from_micros(14700), Duration::from_millis(15)))
    } else {
        None
    }
}

/// `vendor_timeout_overrides[]`: timeouts A..D in microseconds for chips
/// whose `TPM_CAP_PROP_TIS_TIMEOUT` answer is wrong (TPM 1.2 only; the
/// table has one row, Atmel 3204).
pub const VENDOR_TIMEOUT_OVERRIDES: &[(DidVid, [u64; 4])] =
    &[(DidVid(0x3204_1114), [750_000, 4_000_000, 750_000, 750_000])];

/// `tpm_tis_update_timeouts`: the override for `id`, if any.
#[must_use]
pub fn timeout_override(id: DidVid) -> Option<[Duration; 4]> {
    VENDOR_TIMEOUT_OVERRIDES
        .iter()
        .find(|(d, _)| *d == id)
        .map(|(_, us)| us.map(Duration::from_micros))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn did_vid_and_flags() {
        let ifx = DidVid::new(vid::IFX, 0x001b);
        assert_eq!(ifx.vendor(), 0x15d1);
        assert_eq!(ifx.device(), 0x1b);
        assert_eq!(ifx.0, 0x001b_15d1);
        assert_eq!(tis_flags(ifx), TisFlags::STATUS_VALID_RETRY);
        assert_eq!(
            tis_flags(DidVid::new(vid::WINBOND, 0x00fe)),
            TisFlags::SETTLE_AFTER_RELINQUISH
        );
        assert_eq!(tis_flags(DidVid::new(vid::WINBOND, 0x00ff)), TisFlags::NONE);
        assert_eq!(tis_flags(DidVid::new(vid::INTEL, 1)), TisFlags::NONE);
        assert!(DidVid(u32::MAX).is_gone());
        assert_eq!(
            std::format!("{}", DidVid::new(0x1014, 0x0001)),
            "vendor-id 0x1014, device-id 0x1"
        );
        assert_eq!(TisFlags::ALL.len(), 6);
        assert_eq!(TisFlags::SETTLE_AFTER_RELINQUISH.0, 1 << 5);
    }

    #[test]
    fn cancellation_forms() {
        assert!(req_canceled(vid::INTEL, TisFlags::NONE, 0x40));
        assert!(!req_canceled(vid::INTEL, TisFlags::NONE, 0xc0));
        assert!(req_canceled(vid::WINBOND, TisFlags::NONE, 0x80));
        assert!(req_canceled(vid::WINBOND, TisFlags::NONE, 0xc0));
        assert!(!req_canceled(vid::WINBOND, TisFlags::NONE, 0x40));
        assert!(req_canceled(vid::STM, TisFlags::NONE, 0xc0));
        assert!(!req_canceled(vid::STM, TisFlags::NONE, 0x80));
        assert!(req_canceled(vid::STM, TisFlags::DEFAULT_CANCELLATION, 0x40));
    }

    #[test]
    fn timeouts() {
        assert_eq!(
            atml_stat_poll_range(DidVid::new(vid::ATML, 0x3204), false),
            Some((Duration::from_micros(14700), Duration::from_millis(15)))
        );
        assert_eq!(
            atml_stat_poll_range(DidVid::new(vid::ATML, 0x3204), true),
            None
        );
        assert_eq!(
            atml_stat_poll_range(DidVid::new(vid::IFX, 0x3204), false),
            None
        );
        assert_eq!(
            timeout_override(DidVid(0x3204_1114)).unwrap()[1],
            Duration::from_secs(4)
        );
        assert!(timeout_override(DidVid(0x0001_1014)).is_none());
    }
}
