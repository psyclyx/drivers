//! UAS quirks: the `US_FL_*` flags UAS consults
//! (`include/linux/usb_usual.h`, bit-compatible), Linux's
//! `unusual_uas.h` table, and what `uas_sdev_configure` /
//! `uas_target_alloc` tell the SCSI disk driver about a flagged device.

use pure_hw::flags;

flags! {
    /// The `US_FL_*` flags `uas.c` and `uas-detect.h` look at, with
    /// Linux's bit numbers.
    pub struct UasFlags(u32) {
        /// Allow access to LUN 0 only.
        SINGLE_LUN = 0, "US_FL_SINGLE_LUN";
        /// READ CAPACITY reports the block count, not the last LBA.
        FIX_CAPACITY = 4, "US_FL_FIX_CAPACITY";
        /// Bogus residues (in `unusual_uas.h` for one bridge; UAS itself
        /// reports the data stage's residue).
        IGNORE_RESIDUE = 5, "US_FL_IGNORE_RESIDUE";
        /// Do not use MODE SENSE page 0x3f to detect write protect.
        NO_WP_DETECT = 9, "US_FL_NO_WP_DETECT";
        /// At most 64 sectors per command.
        MAX_SECTORS_64 = 10, "US_FL_MAX_SECTORS_64";
        /// Guess the capacity when it looks odd.
        CAPACITY_HEURISTICS = 12, "US_FL_CAPACITY_HEURISTICS";
        /// READ CAPACITY (16) is broken.
        NO_READ_CAPACITY_16 = 19, "US_FL_NO_READ_CAPACITY_16";
        /// Do not bind UAS; use the Bulk-Only transport.
        IGNORE_UAS = 23, "US_FL_IGNORE_UAS";
        /// FUA is broken.
        BROKEN_FUA = 24, "US_FL_BROKEN_FUA";
        /// ATA(12)/ATA(16) pass-through is broken: fail them locally.
        NO_ATA_1X = 25, "US_FL_NO_ATA_1X";
        /// REPORT SUPPORTED OPERATION CODES is broken.
        NO_REPORT_OPCODES = 26, "US_FL_NO_REPORT_OPCODES";
        /// At most 240 sectors per command (ASM1053).
        MAX_SECTORS_240 = 27, "US_FL_MAX_SECTORS_240";
        /// REPORT LUNS is broken.
        NO_REPORT_LUNS = 28, "US_FL_NO_REPORT_LUNS";
        /// The device lies about caching: always sync.
        ALWAYS_SYNC = 29, "US_FL_ALWAYS_SYNC";
        /// WRITE SAME is broken.
        NO_SAME = 30, "US_FL_NO_SAME";
    }
}

/// One `UNUSUAL_DEV` row of `unusual_uas.h`: `idVendor`, `idProduct`,
/// the inclusive `bcdDevice` range, and the flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UnusualDev {
    /// `idVendor`.
    pub vendor: u16,
    /// `idProduct`.
    pub product: u16,
    /// Lowest `bcdDevice` matched.
    pub bcd_min: u16,
    /// Highest `bcdDevice` matched.
    pub bcd_max: u16,
    /// Flags.
    pub flags: UasFlags,
}

const fn row(vendor: u16, product: u16, bcd_min: u16, bcd_max: u16, flags: u32) -> UnusualDev {
    UnusualDev {
        vendor,
        product,
        bcd_min,
        bcd_max,
        flags: UasFlags(flags),
    }
}

const NRO: u32 = UasFlags::NO_REPORT_OPCODES.0;
const NSAME: u32 = UasFlags::NO_SAME.0;
const IGN: u32 = UasFlags::IGNORE_UAS.0;
const NRL: u32 = UasFlags::NO_REPORT_LUNS.0;
const ATA: u32 = UasFlags::NO_ATA_1X.0;
const RES: u32 = UasFlags::IGNORE_RESIDUE.0;
const FUA: u32 = UasFlags::BROKEN_FUA.0;
const SYNC: u32 = UasFlags::ALWAYS_SYNC.0;

/// `unusual_uas.h`, every row, in Linux's order.
pub const UNUSUAL_UAS: &[UnusualDev] = &[
    row(0x054c, 0x087d, 0x0000, 0x9999, NRO), // Sony PSZ-HA*
    row(0x059f, 0x105f, 0x0000, 0x9999, NRO | NSAME), // LaCie 2Big Quadra USB3
    row(0x059f, 0x1061, 0x0000, 0x9999, NRO | NSAME), // LaCie Rugged USB3-FW
    row(0x0781, 0x55e8, 0x0000, 0x9999, IGN), // SanDisk
    row(0x090c, 0x2000, 0x0000, 0x9999, IGN), // Hiksemi External HDD
    row(0x0984, 0x0301, 0x0128, 0x0128, IGN), // Apricorn
    row(0x0b05, 0x1932, 0x0000, 0x9999, IGN), // ASUS External HDD
    row(0x0bc2, 0x331a, 0x0000, 0x9999, NRL), // Seagate Expansion Desk
    row(0x125f, 0xa94a, 0x0160, 0x0160, ATA), // ADATA Portable HDD CH94
    row(0x13fd, 0x3940, 0x0000, 0x0309, ATA | RES), // Initio INIC-3069
    row(0x152d, 0x0539, 0x0000, 0x9999, NRO), // JMicron JMS539
    row(0x152d, 0x0567, 0x0000, 0x9999, FUA | NRO), // JMicron JMS567
    row(0x152d, 0x0578, 0x0000, 0x9999, FUA), // JMicron JMS567
    row(0x152d, 0x0583, 0x0000, 0x9999, NRO), // JMicron JMS583Gen 2
    row(0x154b, 0xf009, 0x0000, 0x9999, ATA | NRO), // PNY ELITE PSSD
    row(0x154b, 0xf00b, 0x0000, 0x9999, ATA), // PNY Pro Elite SSD
    row(0x154b, 0xf00d, 0x0000, 0x9999, ATA), // PNY Pro Elite SSD
    row(0x17ef, 0x3899, 0x0000, 0x9999, IGN), // Thinkplus External HDD
    row(0x2109, 0x0711, 0x0000, 0x9999, ATA), // VIA VL711
    row(0x2537, 0x1068, 0x0000, 0x9999, IGN), // Norelsys NS1068X
    row(0x357d, 0x7788, 0x0000, 0x9999, NRO | IGN), // JMicron JMS566
    row(0x4971, 0x1012, 0x0000, 0x9999, IGN), // Hitachi External HDD
    row(0x4971, 0x8017, 0x0000, 0x9999, NRO), // SimpleTech External HDD
    row(0x4971, 0x8024, 0x0000, 0x9999, SYNC), // SimpleTech External HDD
];

/// The flags `uas_usb_ids[]` gives a device: the first matching row of
/// `unusual_uas.h` (`USB_DEVICE_VER` matches the id pair and
/// `bcdDevice` in range), or none (the class-matched rows carry no flags).
#[must_use]
pub fn unusual_uas(vendor: u16, product: u16, bcd_device: u16) -> UasFlags {
    UNUSUAL_UAS
        .iter()
        .find(|r| {
            r.vendor == vendor
                && r.product == product
                && r.bcd_min <= bcd_device
                && bcd_device <= r.bcd_max
        })
        .map_or(UasFlags::NONE, |r| r.flags)
}

/// What `uas_target_alloc` and `uas_sdev_configure` tell the SCSI disk
/// driver: limits and command-set hints for the layer above the transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ScsiHints {
    /// `lim->max_hw_sectors` (64 or 240 sectors), if limited.
    pub max_hw_sectors: Option<u32>,
    /// `starget->no_report_luns`.
    pub no_report_luns: bool,
    /// `sdev->no_report_opcodes`.
    pub no_report_opcodes: bool,
    /// `sdev->broken_fua`.
    pub broken_fua: bool,
    /// `sdev->skip_ms_page_3f` (ALWAYS_SYNC or NO_WP_DETECT).
    pub skip_ms_page_3f: bool,
    /// `sdev->skip_ms_page_8` (ALWAYS_SYNC).
    pub skip_ms_page_8: bool,
    /// `sdev->wce_default_on` (ALWAYS_SYNC).
    pub wce_default_on: bool,
    /// `sdev->no_read_capacity_16`.
    pub no_read_capacity_16: bool,
    /// `sdev->no_write_same`.
    pub no_write_same: bool,
    /// `sdev->fix_capacity`.
    pub fix_capacity: bool,
    /// `sdev->guess_capacity`.
    pub guess_capacity: bool,
    /// `sdev->read_before_ms`: always set by UAS ("some devices report
    /// generic values until the media has been accessed").
    pub read_before_ms: bool,
    /// `scsi_change_queue_depth(sdev, qdepth - 2)`.
    pub queue_depth: u16,
}

impl ScsiHints {
    /// Linux `uas_target_alloc` + `uas_sdev_configure` for `flags` and a
    /// binding with `qdepth` tags.
    #[must_use]
    pub const fn from_flags(flags: UasFlags, qdepth: u16) -> Self {
        let sync = flags.contains(UasFlags::ALWAYS_SYNC);
        Self {
            max_hw_sectors: if flags.contains(UasFlags::MAX_SECTORS_64) {
                Some(64)
            } else if flags.contains(UasFlags::MAX_SECTORS_240) {
                Some(240)
            } else {
                None
            },
            no_report_luns: flags.contains(UasFlags::NO_REPORT_LUNS),
            no_report_opcodes: flags.contains(UasFlags::NO_REPORT_OPCODES),
            broken_fua: flags.contains(UasFlags::BROKEN_FUA),
            skip_ms_page_3f: sync || flags.contains(UasFlags::NO_WP_DETECT),
            skip_ms_page_8: sync,
            wce_default_on: sync,
            no_read_capacity_16: flags.contains(UasFlags::NO_READ_CAPACITY_16),
            no_write_same: flags.contains(UasFlags::NO_SAME),
            fix_capacity: flags.contains(UasFlags::FIX_CAPACITY),
            guess_capacity: flags.contains(UasFlags::CAPACITY_HEURISTICS),
            read_before_ms: true,
            queue_depth: qdepth.saturating_sub(2),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_matches_unusual_uas_h() {
        assert_eq!(UNUSUAL_UAS.len(), 24);
        // Sorted by (vendor, product) like the file.
        assert!(
            UNUSUAL_UAS
                .windows(2)
                .all(|w| (w[0].vendor, w[0].product) < (w[1].vendor, w[1].product))
        );
        assert_eq!(
            unusual_uas(0x152d, 0x0567, 0x0100),
            UasFlags::BROKEN_FUA | UasFlags::NO_REPORT_OPCODES
        );
        // bcdDevice ranges: Apricorn only at 0x0128.
        assert_eq!(unusual_uas(0x0984, 0x0301, 0x0128), UasFlags::IGNORE_UAS);
        assert_eq!(unusual_uas(0x0984, 0x0301, 0x0129), UasFlags::NONE);
        assert_eq!(unusual_uas(0x13fd, 0x3940, 0x0310), UasFlags::NONE);
        assert_eq!(unusual_uas(0x1234, 0x5678, 0), UasFlags::NONE);
        // Bit numbers are Linux's.
        assert_eq!(UasFlags::IGNORE_UAS.0, 0x0080_0000);
        assert_eq!(UasFlags::NO_ATA_1X.0, 0x0200_0000);
        assert_eq!(UasFlags::NO_SAME.0, 0x4000_0000);
    }

    #[test]
    fn sdev_configure_hints() {
        let h = ScsiHints::from_flags(UasFlags::ALWAYS_SYNC | UasFlags::MAX_SECTORS_240, 256);
        assert_eq!(h.max_hw_sectors, Some(240));
        assert!(h.skip_ms_page_3f && h.skip_ms_page_8 && h.wce_default_on && h.read_before_ms);
        assert_eq!(h.queue_depth, 254);
        let h = ScsiHints::from_flags(UasFlags::MAX_SECTORS_64 | UasFlags::MAX_SECTORS_240, 32);
        assert_eq!((h.max_hw_sectors, h.queue_depth), (Some(64), 30));
    }
}
