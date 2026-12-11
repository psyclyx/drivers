//! `pl031_ids[]` and `struct pl031_vendor_data`: which silicon this is and
//! what differs (`rtc-pl031.c`).

use pure_hw::AmbaId;

/// Which register semantics the cell has (`pl031_vendor_data.ops`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Variant {
    /// The original ARM PL031: a 32-bit second counter.
    Arm,
    /// The first ST derivative: still a second counter, with a clockwatch
    /// and the weekday reset bug.
    StV1,
    /// The second ST derivative: a packed calendar word and a BCD year.
    StV2,
}

/// `struct pl031_vendor_data`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vendor {
    /// Register semantics.
    pub variant: Variant,
    /// `clockwatch`: enable with `CR.CWEN` instead of `CR.EN`.
    pub clockwatch: bool,
    /// `st_weekday`: the reset value needs the weekday fix.
    pub st_weekday: bool,
    /// `range_min`: earliest time the hardware represents, seconds since the epoch.
    pub range_min: i64,
    /// `range_max`: latest time, seconds since the epoch.
    pub range_max: i64,
}

/// `RTC_TIMESTAMP_BEGIN_0000`: 0000-01-01 00:00:00.
pub const RTC_TIMESTAMP_BEGIN_0000: i64 = -62_167_219_200;
/// `RTC_TIMESTAMP_END_9999`: 9999-12-31 23:59:59.
pub const RTC_TIMESTAMP_END_9999: i64 = 253_402_300_799;

/// `arm_pl031`.
pub const ARM_PL031: Vendor = Vendor {
    variant: Variant::Arm,
    clockwatch: false,
    st_weekday: false,
    range_min: 0,
    range_max: u32::MAX as i64,
};
/// `stv1_pl031`.
pub const STV1_PL031: Vendor = Vendor {
    variant: Variant::StV1,
    clockwatch: true,
    st_weekday: true,
    range_min: 0,
    range_max: u32::MAX as i64,
};
/// `stv2_pl031`.
pub const STV2_PL031: Vendor = Vendor {
    variant: Variant::StV2,
    clockwatch: true,
    st_weekday: true,
    range_min: RTC_TIMESTAMP_BEGIN_0000,
    range_max: RTC_TIMESTAMP_END_9999,
};

/// One row of an AMBA id table (`struct amba_id`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AmbaMatch {
    /// `id`.
    pub id: u32,
    /// `mask`.
    pub mask: u32,
    /// `data`.
    pub vendor: Vendor,
}

/// `pl031_ids[]`.
pub const PL031_IDS: &[AmbaMatch] = &[
    AmbaMatch {
        id: 0x0004_1031,
        mask: 0x000f_ffff,
        vendor: ARM_PL031,
    },
    AmbaMatch {
        id: 0x0018_0031,
        mask: 0x00ff_ffff,
        vendor: STV1_PL031,
    },
    AmbaMatch {
        id: 0x0028_0031,
        mask: 0x00ff_ffff,
        vendor: STV2_PL031,
    },
];

/// The vendor row for a peripheral id (`amba_lookup`), `None` if
/// `rtc-pl031` would not bind it.
#[must_use]
pub fn vendor_for(id: AmbaId) -> Option<Vendor> {
    PL031_IDS
        .iter()
        .find(|m| id.matches(m.id, m.mask))
        .map(|m| m.vendor)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table() {
        // QEMU's pl031: PeriphID 0x00041031.
        assert_eq!(vendor_for(AmbaId(0x0004_1031)), Some(ARM_PL031));
        // Any ARM revision binds.
        assert_eq!(vendor_for(AmbaId(0x0034_1031)), Some(ARM_PL031));
        assert_eq!(
            vendor_for(AmbaId(0x0018_0031)).map(|v| v.variant),
            Some(Variant::StV1)
        );
        assert_eq!(
            vendor_for(AmbaId(0x0028_0031)).map(|v| v.variant),
            Some(Variant::StV2)
        );
        assert_eq!(
            vendor_for(AmbaId(0x0004_1011)),
            None,
            "a PL011 is not an RTC"
        );
        assert_eq!(PL031_IDS.len(), 3);
        assert_eq!(
            STV2_PL031.range_max - STV2_PL031.range_min,
            253_402_300_799 + 62_167_219_200
        );
    }
}
