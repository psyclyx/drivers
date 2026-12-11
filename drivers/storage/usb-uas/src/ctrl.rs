//! Configuration: every bound and delay the UAS transport uses, with
//! Linux's values, the device's quirk flags, and the values those flags
//! resolve to at attach ([`Params`]).
//!
//! UAS has no PCI identity; Linux's table is keyed on the USB ids
//! (`uas_usb_ids[]` = `unusual_uas.h` + the class match), so the
//! constructor beside `Config::LINUX` is [`Config::for_usb`].

use core::time::Duration;

use hw::Bound;
use hw::time::{ms, s, us};

use crate::quirks::{UasFlags, unusual_uas};

/// Every bounded wait, with Linux's values. A waiting control-path
/// function polls the host for completions every `poll` of its bound (an
/// interrupt-driven host wakes it sooner).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// One command from submit to its Sense IU: the SCSI disk command
    /// timeout `SD_TIMEOUT` (30 s), which is what bounds a UAS command in
    /// Linux (the transport itself never times out; the SCSI layer calls
    /// `uas_eh_abort_handler`).
    pub command: Bound,
    /// A task management function to its Response IU: the SCSI error
    /// handler's per-command bound `SCSI_DEFAULT_EH_TIMEOUT` (10 s).
    pub tmf: Bound,
    /// `uas_wait_for_pending_cmnds`: status reads and data transfers to
    /// drain before a reset or suspend (5 s overall).
    pub drain: Bound,
    /// What the host may take for SET_INTERFACE, stream allocation,
    /// cancels and CLEAR_HALT (`USB_CTRL_SET_TIMEOUT`, 5 s); handed to the
    /// host, which waits itself.
    pub ctrl: Duration,
}

impl Timeouts {
    /// Linux's values; completions polled every 100 µs.
    pub const LINUX: Self = Self {
        command: Bound::new(s(30), us(100)),
        tmf: Bound::new(s(10), us(100)),
        drain: Bound::new(s(5), us(100)),
        ctrl: ms(5000),
    };
}

/// Caller-supplied configuration of one UAS binding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Wait bounds.
    pub timeouts: Timeouts,
    /// `US_FL_*` flags: `unusual_uas.h` plus whatever the caller adds
    /// (Linux's `quirks=` parameter, `usb_stor_adjust_quirks`).
    /// [`detect::detect`](crate::detect::detect) adds the
    /// `uas_use_uas_driver` rules; nothing changes them after attach.
    pub flags: UasFlags,
    /// When an altsetting has no (or incomplete) Pipe Usage descriptors,
    /// assume the fixed endpoint layout early UAS firmware used (command
    /// = EP1 OUT, status = EP1 IN, data-in = EP2 IN, data-out = EP2 OUT;
    /// `uas.c` before v3.15) instead of declining the interface. Current
    /// Linux declines (`uas_find_endpoints` returns `-ENODEV`), so
    /// [`Config::LINUX`] has it off.
    pub fixed_order_fallback: bool,
}

impl Config {
    /// Linux's defaults for a device with no `unusual_uas.h` row.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
        flags: UasFlags::NONE,
        fixed_order_fallback: false,
    };

    /// Linux's defaults for the device with these ids: its
    /// `unusual_uas.h` flags (`uas_usb_ids[]`).
    #[must_use]
    pub fn for_usb(vendor: u16, product: u16, bcd_device: u16) -> Self {
        Self {
            flags: unusual_uas(vendor, product, bcd_device),
            ..Self::LINUX
        }
    }

    /// [`for_usb`](Self::for_usb) reading the ids from the device's
    /// descriptor.
    #[must_use]
    pub fn for_device(dev: &usb::Device) -> Self {
        let d = &dev.descriptor;
        Self::for_usb(d.vendor_id, d.product_id, d.device_version)
    }
}

/// What the transport's own code reads, resolved from the flags once at
/// attach (D8.3b). The flags stay for display and for the SCSI layer's
/// [`ScsiHints`](crate::ScsiHints).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Params {
    /// `US_FL_NO_ATA_1X`: ATA(12)/ATA(16) pass-through is failed locally
    /// with CHECK CONDITION / INVALID FIELD IN CDB (`uas_queuecommand_lck`).
    pub fail_ata_passthrough: bool,
}

impl Params {
    /// The values `flags` select.
    #[must_use]
    pub const fn from_flags(flags: UasFlags) -> Self {
        Self {
            fail_ata_passthrough: flags.contains(UasFlags::NO_ATA_1X),
        }
    }
}
