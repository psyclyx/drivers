//! Controller quirks: the knowledge in Linux `nvme_id_table`
//! (`drivers/nvme/host/pci.c`), `core_quirks` (`drivers/nvme/host/core.c`)
//! and `check_vendor_combination_bug()` (`pci.c`), as data.
//!
//! Flags are numerically identical to Linux `enum nvme_quirks`
//! (`drivers/nvme/host/nvme.h`) so a reader can grep either tree. Entries
//! are listed in Linux's order and, like `pci_match_id()`, the first match
//! wins; the table has three duplicated PCI ids and the first entry is the
//! one Linux applies.
//!
//! The quirks the driver itself acts on are documented at their use sites:
//! `DELAY_BEFORE_CHK_RDY` (`ctrl.rs`), `MEDIUM_PRIO_SQ`, `QDEPTH_ONE`,
//! `SHARED_TAGS`, `128_BYTES_SQES`, `IDENTIFY_CNS`. The rest are reported
//! to the caller through [`Quirks`] for the block layer / power management
//! decisions Linux takes with them.

use core::time::Duration;

use crate::regs::Cap;

/// A set of quirk flags.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct Quirks(pub u32);

macro_rules! quirks {
    ($( $(#[$m:meta])* $name:ident = $bit:expr, $linux:literal; )*) => {
        impl Quirks {
            $( $(#[$m])* pub const $name: Quirks = Quirks(1 << $bit); )*

            /// Every flag with its Linux name, in bit order.
            pub const ALL: &'static [(Quirks, &'static str)] = &[ $( (Quirks::$name, $linux), )* ];
        }
    };
}

quirks! {
    /// Prefers I/O aligned to a stripe size in a vendor specific Identify
    /// field (Intel).
    STRIPE_SIZE = 0, "NVME_QUIRK_STRIPE_SIZE";
    /// Identify CNS values other than 0 and 1 are mishandled; do not issue
    /// an active namespace list, scan NSIDs 1..=NN instead.
    IDENTIFY_CNS = 1, "NVME_QUIRK_IDENTIFY_CNS";
    /// Reads of deallocated blocks deterministically return zeroes, so
    /// Write Zeroes may be implemented as Dataset Management/deallocate.
    DEALLOCATE_ZEROES = 2, "NVME_QUIRK_DEALLOCATE_ZEROES";
    /// Wait [`DELAY_BEFORE_CHK_RDY`] after clearing `CC.EN` before polling
    /// `CSTS.RDY` (Linux `nvme_disable_ctrl()`).
    DELAY_BEFORE_CHK_RDY = 3, "NVME_QUIRK_DELAY_BEFORE_CHK_RDY";
    /// Autonomous Power State Transitions must not be used.
    NO_APST = 4, "NVME_QUIRK_NO_APST";
    /// The deepest power state must not be used.
    NO_DEEPEST_PS = 5, "NVME_QUIRK_NO_DEEPEST_PS";
    /// Problems with concurrent commands: queue depth 2 (one in flight).
    QDEPTH_ONE = 6, "NVME_QUIRK_QDEPTH_ONE";
    /// Create I/O SQs with medium priority: the firmware auto-enables WRR
    /// and an all-zero priority field means URGENT.
    MEDIUM_PRIO_SQ = 7, "NVME_QUIRK_MEDIUM_PRIO_SQ";
    /// Ignore the device's SUBNQN (duplicates across devices).
    IGNORE_DEV_SUBNQN = 8, "NVME_QUIRK_IGNORE_DEV_SUBNQN";
    /// Write Zeroes is broken; do not use it.
    DISABLE_WRITE_ZEROES = 9, "NVME_QUIRK_DISABLE_WRITE_ZEROES";
    /// Use the simple (D3) suspend path.
    SIMPLE_SUSPEND = 10, "NVME_QUIRK_SIMPLE_SUSPEND";
    /// One interrupt vector for all queues (Apple).
    SINGLE_VECTOR = 11, "NVME_QUIRK_SINGLE_VECTOR";
    /// Non-standard 128-byte I/O SQEs (Apple); `CC.IOSQES` is ignored by
    /// the device.
    SQES_128_BYTES = 12, "NVME_QUIRK_128_BYTES_SQES";
    /// Command ids must not overlap between the admin and I/O queues
    /// (Apple); only one I/O queue, depth at least `AQ_DEPTH + 2`.
    SHARED_TAGS = 13, "NVME_QUIRK_SHARED_TAGS";
    /// Do not change the temperature threshold feature.
    NO_TEMP_THRESH_CHANGE = 14, "NVME_QUIRK_NO_TEMP_THRESH_CHANGE";
    /// Identify CNS 03h (NS descriptor list) is broken despite 1.3 claims.
    NO_NS_DESC_LIST = 15, "NVME_QUIRK_NO_NS_DESC_LIST";
    /// DMA addresses above 48 bits are mishandled (Amazon); the caller
    /// must restrict its DMA mask.
    DMA_ADDRESS_BITS_48 = 16, "NVME_QUIRK_DMA_ADDRESS_BITS_48";
    /// Command ids must stay small: do not encode a generation counter in
    /// the upper bits.
    SKIP_CID_GEN = 17, "NVME_QUIRK_SKIP_CID_GEN";
    /// Namespace identifiers (EUI64/NGUID/UUID) are garbage.
    BOGUS_NID = 18, "NVME_QUIRK_BOGUS_NID";
    /// No temperature thresholds for sensors other than the composite one.
    NO_SECONDARY_TEMP_THRESH = 19, "NVME_QUIRK_NO_SECONDARY_TEMP_THRESH";
    /// Never use the simple suspend path even if the platform asks.
    FORCE_NO_SIMPLE_SUSPEND = 20, "NVME_QUIRK_FORCE_NO_SIMPLE_SUSPEND";
    /// MSI (not MSI-X) interrupts never fire; the caller must use MSI-X or
    /// INTx.
    BROKEN_MSI = 21, "NVME_QUIRK_BROKEN_MSI";
    /// PRP/SGL list allocations must be 512-byte aligned.
    DMAPOOL_ALIGN_512 = 22, "NVME_QUIRK_DMAPOOL_ALIGN_512";
    /// Admin queue DMA buffers must be page aligned.
    ADMIN_PAGE_ALIGN = 23, "NVME_QUIRK_ADMIN_PAGE_ALIGN";
    /// FUA writes are extremely slow; do not advertise FUA, emulate with
    /// Flush.
    NO_FUA = 24, "NVME_QUIRK_NO_FUA";
}

impl Quirks {
    /// No quirks.
    pub const NONE: Quirks = Quirks(0);

    /// Is every flag of `q` set?
    #[inline]
    #[must_use]
    pub const fn contains(self, q: Quirks) -> bool {
        self.0 & q.0 == q.0
    }
    /// Is any flag of `q` set?
    #[inline]
    #[must_use]
    pub const fn intersects(self, q: Quirks) -> bool {
        self.0 & q.0 != 0
    }
    /// Union.
    #[inline]
    #[must_use]
    pub const fn with(self, q: Quirks) -> Quirks {
        Quirks(self.0 | q.0)
    }
    /// Difference.
    #[inline]
    #[must_use]
    pub const fn without(self, q: Quirks) -> Quirks {
        Quirks(self.0 & !q.0)
    }
    /// Is the set empty?
    #[inline]
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }
}

impl core::ops::BitOr for Quirks {
    type Output = Quirks;
    fn bitor(self, rhs: Quirks) -> Quirks {
        self.with(rhs)
    }
}
impl core::ops::BitOrAssign for Quirks {
    fn bitor_assign(&mut self, rhs: Quirks) {
        self.0 |= rhs.0;
    }
}

impl core::fmt::Debug for Quirks {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let mut set = f.debug_set();
        for (q, name) in Quirks::ALL {
            if self.contains(*q) {
                set.entry(&format_args!("{}", &name[11..])); // strip "NVME_QUIRK_"
            }
        }
        set.finish()
    }
}

/// `NVME_QUIRK_DELAY_AMOUNT`: how long [`Quirks::DELAY_BEFORE_CHK_RDY`]
/// controllers need between clearing `CC.EN` and the first `CSTS.RDY`
/// read, "found empirically" (`drivers/nvme/host/nvme.h`).
pub const DELAY_BEFORE_CHK_RDY: Duration = Duration::from_millis(2300);

/// A PCI vendor/device id pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PciId {
    /// Vendor id.
    pub vendor: u16,
    /// Device id.
    pub device: u16,
}

impl PciId {
    /// An id pair.
    #[must_use]
    pub const fn new(vendor: u16, device: u16) -> Self {
        Self { vendor, device }
    }
}

/// PCI vendor ids that appear in the table (`PCI_VENDOR_ID_*`).
pub mod vendor {
    #![allow(missing_docs)]
    pub const INTEL: u16 = 0x8086;
    pub const REDHAT: u16 = 0x1b36;
    pub const AMAZON: u16 = 0x1d0f;
    pub const APPLE: u16 = 0x106b;
    pub const SAMSUNG: u16 = 0x144d;
    pub const TOSHIBA: u16 = 0x1179;
    pub const KIOXIA: u16 = 0x1e0f;
}

/// One row of `nvme_id_table`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PciQuirk {
    /// The device.
    pub id: PciId,
    /// Its quirks.
    pub quirks: Quirks,
    /// Linux's comment naming the product.
    pub product: &'static str,
}

const fn row(vendor: u16, device: u16, quirks: Quirks, product: &'static str) -> PciQuirk {
    PciQuirk {
        id: PciId::new(vendor, device),
        quirks,
        product,
    }
}

use Quirks as Q;

/// Linux `nvme_id_table` (`drivers/nvme/host/pci.c`), minus the class-code
/// catch-all (`PCI_DEVICE_CLASS(PCI_CLASS_STORAGE_EXPRESS, 0xffffff)`)
/// that binds every other NVMe device with no quirks.
pub const PCI_ID_TABLE: &[PciQuirk] = &[
    row(
        vendor::INTEL,
        0x0953,
        Q::STRIPE_SIZE.with(Q::DEALLOCATE_ZEROES),
        "Intel 750/P3500/P3600/P3700",
    ),
    row(
        vendor::INTEL,
        0x0a53,
        Q::STRIPE_SIZE.with(Q::DEALLOCATE_ZEROES),
        "Intel P3520",
    ),
    row(
        vendor::INTEL,
        0x0a54,
        Q::STRIPE_SIZE.with(Q::IGNORE_DEV_SUBNQN).with(Q::BOGUS_NID),
        "Intel P4500/P4600",
    ),
    row(
        vendor::INTEL,
        0x0a55,
        Q::STRIPE_SIZE,
        "Dell Express Flash P4600",
    ),
    row(
        vendor::INTEL,
        0xf1a5,
        Q::NO_DEEPEST_PS
            .with(Q::MEDIUM_PRIO_SQ)
            .with(Q::NO_TEMP_THRESH_CHANGE)
            .with(Q::DISABLE_WRITE_ZEROES),
        "Intel 600P/P3100",
    ),
    row(
        vendor::INTEL,
        0xf1a6,
        Q::IGNORE_DEV_SUBNQN,
        "Intel 760p/Pro 7600p",
    ),
    row(
        vendor::INTEL,
        0x5845,
        Q::IDENTIFY_CNS
            .with(Q::DISABLE_WRITE_ZEROES)
            .with(Q::BOGUS_NID),
        "Qemu emulated controller",
    ),
    row(
        vendor::REDHAT,
        0x0010,
        Q::BOGUS_NID,
        "Qemu emulated controller",
    ),
    row(
        0x1217,
        0x8760,
        Q::DMAPOOL_ALIGN_512,
        "O2 Micro 64GB Steam Deck",
    ),
    row(
        0x126f,
        0x1001,
        Q::NO_DEEPEST_PS.with(Q::IGNORE_DEV_SUBNQN),
        "Silicon Motion generic",
    ),
    row(
        0x126f,
        0x2262,
        Q::NO_DEEPEST_PS.with(Q::BOGUS_NID),
        "Silicon Motion generic",
    ),
    row(
        0x126f,
        0x2263,
        Q::NO_NS_DESC_LIST.with(Q::BOGUS_NID),
        "Silicon Motion unidentified",
    ),
    row(
        0x1bb1,
        0x0100,
        Q::DELAY_BEFORE_CHK_RDY.with(Q::NO_NS_DESC_LIST),
        "Seagate Nytro Flash Storage",
    ),
    row(0x1c58, 0x0003, Q::DELAY_BEFORE_CHK_RDY, "HGST adapter"),
    row(0x1c58, 0x0023, Q::DELAY_BEFORE_CHK_RDY, "WDC SN200 adapter"),
    row(
        0x1c5f,
        0x0540,
        Q::DELAY_BEFORE_CHK_RDY,
        "Memblaze Pblaze4 adapter",
    ),
    row(
        0x1c5f,
        0x0555,
        Q::NO_NS_DESC_LIST,
        "Memblaze Pblaze5 adapter",
    ),
    row(
        vendor::SAMSUNG,
        0xa821,
        Q::DELAY_BEFORE_CHK_RDY,
        "Samsung PM1725",
    ),
    row(
        vendor::SAMSUNG,
        0xa822,
        Q::DELAY_BEFORE_CHK_RDY
            .with(Q::DISABLE_WRITE_ZEROES)
            .with(Q::IGNORE_DEV_SUBNQN),
        "Samsung PM1725a",
    ),
    row(0x15b7, 0x5008, Q::BROKEN_MSI, "Sandisk SN530"),
    row(
        0x15b7,
        0x5009,
        Q::BROKEN_MSI.with(Q::NO_DEEPEST_PS),
        "Sandisk SN550",
    ),
    row(0x1987, 0x5012, Q::BOGUS_NID, "Phison E12"),
    row(
        0x1987,
        0x5016,
        Q::IGNORE_DEV_SUBNQN.with(Q::BOGUS_NID),
        "Phison E16",
    ),
    row(0x1987, 0x5019, Q::DISABLE_WRITE_ZEROES, "phison E19"),
    row(0x1987, 0x5021, Q::DISABLE_WRITE_ZEROES, "Phison E21"),
    row(
        0x1b4b,
        0x1092,
        Q::NO_NS_DESC_LIST.with(Q::IGNORE_DEV_SUBNQN),
        "Lexar 256 GB SSD",
    ),
    row(0x1cc1, 0x33f8, Q::BOGUS_NID, "ADATA IM2P33F8ABR1 1 TB"),
    row(
        0x10ec,
        0x5762,
        Q::IGNORE_DEV_SUBNQN.with(Q::BOGUS_NID),
        "ADATA SX6000LNP",
    ),
    row(0x10ec, 0x5763, Q::BOGUS_NID, "ADATA SX6000PNP"),
    row(
        0x1cc1,
        0x8201,
        Q::NO_DEEPEST_PS.with(Q::IGNORE_DEV_SUBNQN),
        "ADATA SX8200PNP 512GB",
    ),
    row(
        0x1344,
        0x5407,
        Q::IGNORE_DEV_SUBNQN,
        "Micron Technology Inc NVMe SSD",
    ),
    row(0x1344, 0x6001, Q::BOGUS_NID, "Micron Nitro NVMe"),
    row(0x1344, 0x6004, Q::DMAPOOL_ALIGN_512, "Micron 4100AT"),
    row(vendor::KIOXIA, 0x0032, Q::DMAPOOL_ALIGN_512, "KIOXIA XG10d"),
    row(0x1c5c, 0x1504, Q::DISABLE_WRITE_ZEROES, "SK Hynix PC400"),
    row(0x1c5c, 0x174a, Q::BOGUS_NID, "SK Hynix P31 SSD"),
    row(0x1c5c, 0x1d59, Q::DISABLE_WRITE_ZEROES, "SK Hynix BC901"),
    row(0x15b7, 0x2001, Q::DISABLE_WRITE_ZEROES, "Sandisk Skyhawk"),
    row(0x1d97, 0x2263, Q::DISABLE_WRITE_ZEROES, "SPCC"),
    row(
        vendor::SAMSUNG,
        0xa80b,
        Q::DISABLE_WRITE_ZEROES.with(Q::BOGUS_NID),
        "Samsung PM9B1 256G and 512G",
    ),
    row(
        vendor::SAMSUNG,
        0xa809,
        Q::DISABLE_WRITE_ZEROES,
        "Samsung MZALQ256HBJD 256G",
    ),
    row(vendor::SAMSUNG, 0xa802, Q::BOGUS_NID, "Samsung SM953"),
    row(
        0x1cc4,
        0x6303,
        Q::DISABLE_WRITE_ZEROES,
        "UMIS RPJTJ512MGE1QDY 512G",
    ),
    row(
        0x1cc4,
        0x6302,
        Q::DISABLE_WRITE_ZEROES,
        "UMIS RPJTJ256MGE1QDY 256G",
    ),
    row(
        0x2646,
        0x2262,
        Q::NO_DEEPEST_PS,
        "KINGSTON SKC2000 NVMe SSD",
    ),
    row(0x2646, 0x2263, Q::NO_DEEPEST_PS, "KINGSTON A2000 NVMe SSD"),
    row(
        0x2646,
        0x5013,
        Q::NO_SECONDARY_TEMP_THRESH,
        "Kingston KC3000, Kingston FURY Renegade",
    ),
    row(
        0x2646,
        0x5018,
        Q::DISABLE_WRITE_ZEROES,
        "KINGSTON OM8SFP4xxxxP OS21012 NVMe SSD",
    ),
    row(
        0x2646,
        0x5016,
        Q::DISABLE_WRITE_ZEROES,
        "KINGSTON OM3PGP4xxxxP OS21011 NVMe SSD",
    ),
    row(
        0x2646,
        0x501a,
        Q::DISABLE_WRITE_ZEROES,
        "KINGSTON OM8PGP4xxxxP OS21005 NVMe SSD",
    ),
    row(
        0x2646,
        0x501b,
        Q::DISABLE_WRITE_ZEROES,
        "KINGSTON OM8PGP4xxxxQ OS21005 NVMe SSD",
    ),
    row(
        0x2646,
        0x501e,
        Q::DISABLE_WRITE_ZEROES,
        "KINGSTON OM3PGP4xxxxQ OS21011 NVMe SSD",
    ),
    row(
        0x2646,
        0x502f,
        Q::DISABLE_WRITE_ZEROES,
        "KINGSTON OM3SGP4xxxxK NVMe SSD",
    ),
    row(
        0x1f40,
        0x1202,
        Q::BOGUS_NID,
        "Netac Technologies Co. NV3000 NVMe SSD",
    ),
    row(
        0x1f40,
        0x5236,
        Q::BOGUS_NID,
        "Netac Technologies Co. NV7000 NVMe SSD",
    ),
    row(0x1e4b, 0x1001, Q::BOGUS_NID, "MAXIO MAP1001"),
    row(0x1e4b, 0x1002, Q::BOGUS_NID, "MAXIO MAP1002"),
    row(0x1e4b, 0x1202, Q::BOGUS_NID, "MAXIO MAP1202"),
    row(0x1e4b, 0x1602, Q::BOGUS_NID, "MAXIO MAP1602"),
    row(0x1cc1, 0x5350, Q::BOGUS_NID, "ADATA XPG GAMMIX S50"),
    row(0x1cc1, 0x5370, Q::NO_FUA, "ADATA XPG GAMMIX S70 BLADE"),
    row(
        0x1dbe,
        0x5216,
        Q::BOGUS_NID,
        "Acer/INNOGRIT FA100/5216 NVMe SSD",
    ),
    row(0x1dbe, 0x5236, Q::BOGUS_NID, "ADATA XPG GAMMIX S70"),
    row(
        0x1e49,
        0x0021,
        Q::NO_DEEPEST_PS,
        "ZHITAI TiPro5000 NVMe SSD",
    ),
    row(
        0x1e49,
        0x0041,
        Q::NO_DEEPEST_PS,
        "ZHITAI TiPro7000 NVMe SSD",
    ),
    row(
        0x1fa0,
        0x2283,
        Q::NO_SECONDARY_TEMP_THRESH,
        "Wodposit WPBSNM8-256GTP",
    ),
    row(
        0x025e,
        0xf1ac,
        Q::NO_DEEPEST_PS,
        "SOLIDIGM P44 pro SSDPFKKW020X7",
    ),
    row(0xc0a9, 0x540a, Q::BOGUS_NID, "Crucial P2"),
    row(
        0x1d97,
        0x2263,
        Q::BOGUS_NID,
        "Lexar NM610 (shadowed by SPCC above)",
    ),
    row(0x1d97, 0x1d97, Q::BOGUS_NID, "Lexar NM620"),
    row(
        0x1d97,
        0x2269,
        Q::BOGUS_NID.with(Q::IGNORE_DEV_SUBNQN),
        "Lexar NM760",
    ),
    row(
        0x10ec,
        0x5763,
        Q::BOGUS_NID,
        "TEAMGROUP T-FORCE CARDEA ZERO Z330 SSD",
    ),
    row(0x1e4b, 0x1602, Q::BOGUS_NID, "HS-SSD-FUTURE 2048G"),
    row(0x10ec, 0x5765, Q::BOGUS_NID, "TEAMGROUP MP33 2TB SSD"),
    row(vendor::AMAZON, 0x0061, Q::DMA_ADDRESS_BITS_48, "Amazon"),
    row(vendor::AMAZON, 0x0065, Q::DMA_ADDRESS_BITS_48, "Amazon"),
    row(vendor::AMAZON, 0x8061, Q::DMA_ADDRESS_BITS_48, "Amazon"),
    row(vendor::AMAZON, 0xcd00, Q::DMA_ADDRESS_BITS_48, "Amazon"),
    row(vendor::AMAZON, 0xcd01, Q::DMA_ADDRESS_BITS_48, "Amazon"),
    row(vendor::AMAZON, 0xcd02, Q::DMA_ADDRESS_BITS_48, "Amazon"),
    row(
        vendor::APPLE,
        0x2001,
        Q::SINGLE_VECTOR.with(Q::QDEPTH_ONE),
        "Apple MacBook8,1 / some MacBook7,1",
    ),
    row(vendor::APPLE, 0x2003, Q::NONE, "Apple"),
    row(
        vendor::APPLE,
        0x2005,
        Q::SINGLE_VECTOR
            .with(Q::SQES_128_BYTES)
            .with(Q::SHARED_TAGS)
            .with(Q::SKIP_CID_GEN)
            .with(Q::IDENTIFY_CNS),
        "Apple",
    ),
];

/// Quirks for a PCI id: the first matching row of [`PCI_ID_TABLE`], or
/// none (the class-code catch-all).
#[must_use]
pub fn pci_quirks(id: PciId) -> Quirks {
    PCI_ID_TABLE
        .iter()
        .find(|r| r.id == id)
        .map_or(Quirks::NONE, |r| r.quirks)
}

/// One row of Linux `core_quirks`: matched on Identify Controller `VID`
/// plus optional model number and firmware revision.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IdentifyQuirk {
    /// Identify `VID`.
    pub vid: u16,
    /// Model number to match (space padding in the device string ignored).
    pub mn: Option<&'static str>,
    /// Firmware revision to match.
    pub fr: Option<&'static str>,
    /// Its quirks.
    pub quirks: Quirks,
}

/// Linux `core_quirks` (`drivers/nvme/host/core.c`).
pub const CORE_QUIRKS: &[IdentifyQuirk] = &[
    // This Toshiba device seems to die using any APST states.
    IdentifyQuirk {
        vid: vendor::TOSHIBA,
        mn: Some("THNSF5256GPUK TOSHIBA"),
        fr: None,
        quirks: Q::NO_APST,
    },
    // LiteON CL1-3D*-Q11 firmware with a suspend-to-idle race.
    IdentifyQuirk {
        vid: 0x14a4,
        mn: None,
        fr: Some("22301111"),
        quirks: Q::SIMPLE_SUSPEND,
    },
    // Kioxia CD6-V / HPE PE8030 times out and aborts I/O under load.
    IdentifyQuirk {
        vid: vendor::KIOXIA,
        mn: Some("KCD6XVUL6T40"),
        fr: None,
        quirks: Q::NO_APST,
    },
    // External Samsung X5 shares a PCI id with the internal 970 Evo Plus.
    IdentifyQuirk {
        vid: vendor::SAMSUNG,
        mn: Some("Samsung Portable SSD X5"),
        fr: None,
        quirks: Q::DELAY_BEFORE_CHK_RDY
            .with(Q::NO_DEEPEST_PS)
            .with(Q::IGNORE_DEV_SUBNQN),
    },
];

/// Linux `string_matches()`: `idstr` is space padded, `m` is NUL
/// terminated; they match if `m` is a prefix and the rest is spaces.
fn string_matches(idstr: &[u8], m: Option<&str>) -> bool {
    let Some(m) = m else { return true };
    let m = m.as_bytes();
    if m.len() > idstr.len() || &idstr[..m.len()] != m {
        return false;
    }
    idstr[m.len()..].iter().all(|&b| b == b' ')
}

/// Quirks keyed on Identify Controller data (Linux `quirk_matches()` over
/// `core_quirks`, applied in `nvme_init_identify()`).
#[must_use]
pub fn identify_quirks(vid: u16, mn: &[u8; 40], fr: &[u8; 8]) -> Quirks {
    CORE_QUIRKS
        .iter()
        .filter(|q| q.vid == vid && string_matches(mn, q.mn) && string_matches(fr, q.fr))
        .fold(Quirks::NONE, |acc, q| acc | q.quirks)
}

/// The platform identification strings `check_vendor_combination_bug()`
/// consults (`DMI_SYS_VENDOR`, `DMI_PRODUCT_NAME`, `DMI_BOARD_VENDOR`,
/// `DMI_BOARD_NAME`). The caller reads them from SMBIOS; `None` if unknown.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DmiInfo<'a> {
    /// System vendor.
    pub sys_vendor: Option<&'a str>,
    /// Product name.
    pub product_name: Option<&'a str>,
    /// Board vendor.
    pub board_vendor: Option<&'a str>,
    /// Board name.
    pub board_name: Option<&'a str>,
}

/// Linux `check_vendor_combination_bug()` (`pci.c`): quirks that depend on
/// the device *and* the platform it is in.
#[must_use]
pub fn vendor_combination_quirks(id: PciId, dmi: &DmiInfo<'_>) -> Quirks {
    let board = dmi.board_name.unwrap_or("");
    let board_vendor = dmi.board_vendor.unwrap_or("");
    let sys_vendor = dmi.sys_vendor.unwrap_or("");
    let product = dmi.product_name.unwrap_or("");
    match (id.vendor, id.device) {
        // Samsung SM951/PM951/950 PRO drop off the bus with APST on two Dell laptops.
        (vendor::SAMSUNG, 0xa802) => {
            if sys_vendor == "Dell Inc." && matches!(product, "XPS 15 9550" | "Precision 5510") {
                return Q::NO_DEEPEST_PS;
            }
        }
        // Samsung 960 EVO drops off the bus on ASUS PRIME B350M-A / Z370-A.
        (vendor::SAMSUNG, 0xa804) => {
            if board_vendor == "ASUSTeK COMPUTER INC."
                && matches!(board, "PRIME B350M-A" | "PRIME Z370-A")
            {
                return Q::NO_APST;
            }
        }
        // Lenovo C640: host managed power settings for Samsung and Toshiba.
        (vendor::SAMSUNG, 0xa801 | 0xa808 | 0xa809) | (vendor::KIOXIA, 0x0001) => {
            if board_vendor == "LENOVO" && board == "LNVNB161216" {
                return Q::SIMPLE_SUSPEND;
            }
        }
        // Kingston NV1 / A2000 on some TUXEDO platforms: full suspend saves power.
        (0x2646, 0x2263 | 0x500f) => {
            if matches!(
                board,
                "NS5X_NS7XAU" | "NS5x_7xAU" | "NS5x_7xPU" | "PH4PRX1_PH6PRX1"
            ) {
                return Q::FORCE_NO_SIMPLE_SUSPEND;
            }
        }
        // Samsung 990 Evo: high s2idle power on some Intel boards.
        (vendor::SAMSUNG, 0xa80d) => {
            if matches!(
                board,
                "DN50Z-140HC-YD"
                    | "GMxPXxx"
                    | "GXxMRXx"
                    | "NS5X_NS7XAU"
                    | "PH4PG31"
                    | "PH4PRX1_PH6PRX1"
                    | "PH6PG01_PH6PG71"
            ) {
                return Q::FORCE_NO_SIMPLE_SUSPEND;
            }
        }
        _ => {}
    }
    // NVMe SSD drops off the bus after 10 idle hours on a Lenovo N60z board.
    if board == "LXKT-ZXEG-N6" {
        return Q::NO_APST;
    }
    Quirks::NONE
}

/// Linux's default `io_queue_depth` module parameter.
pub const DEFAULT_IO_QUEUE_DEPTH: u32 = 1024;
/// Largest `io_queue_depth` Linux accepts (`NVME_PCI_MAX_QUEUE_SIZE`).
pub const MAX_IO_QUEUE_DEPTH: u32 = 4095;

/// The I/O queue depth Linux settles on in `nvme_pci_enable()`:
/// `min(CAP.MQES + 1, wanted)`, then the quirks:
///
/// * `QDEPTH_ONE`: depth 2;
/// * Samsung PM1725 (`144d:a821`/`a822`) reporting `MQES == 0`: depth 64
///   ("detected PM1725 NVMe controller, set queue depth=64");
/// * `SHARED_TAGS`: at least `AQ_DEPTH + 2` so the admin queue gets its 32
///   tags.
#[must_use]
pub fn io_queue_depth(cap: Cap, id: PciId, quirks: Quirks, wanted: u32) -> u32 {
    let wanted = wanted.clamp(crate::queue::MIN_QUEUE_DEPTH, MAX_IO_QUEUE_DEPTH);
    let mut depth = cap.max_queue_entries().min(wanted);
    if quirks.contains(Q::QDEPTH_ONE) {
        depth = 2;
    } else if id.vendor == vendor::SAMSUNG
        && (id.device == 0xa821 || id.device == 0xa822)
        && cap.get(Cap::MQES) == 0
    {
        depth = 64;
    }
    if quirks.contains(Q::SHARED_TAGS) && depth < crate::queue::ADMIN_QUEUE_DEPTH + 2 {
        depth = crate::queue::ADMIN_QUEUE_DEPTH + 2;
    }
    depth
}

/// `log2` of the I/O SQE size: 7 for `SQES_128_BYTES` controllers, else
/// 6 (`dev->io_sqes` in `nvme_pci_enable()`).
#[must_use]
pub const fn io_sqe_shift(quirks: Quirks) -> u8 {
    if quirks.contains(Q::SQES_128_BYTES) {
        7
    } else {
        crate::queue::SQE_SHIFT
    }
}

/// Linux `nvme_max_io_queues()`: `SHARED_TAGS` controllers get one I/O
/// queue; otherwise the caller's CPU count (plus any write/poll queues).
#[must_use]
pub const fn max_io_queues(quirks: Quirks, wanted: u16) -> u16 {
    if quirks.contains(Q::SHARED_TAGS) {
        1
    } else {
        wanted
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flags_match_linux_bits() {
        assert_eq!(Q::STRIPE_SIZE.0, 1 << 0);
        assert_eq!(Q::DELAY_BEFORE_CHK_RDY.0, 1 << 3);
        assert_eq!(Q::MEDIUM_PRIO_SQ.0, 1 << 7);
        assert_eq!(Q::NO_FUA.0, 1 << 24);
        assert_eq!(Q::ALL.len(), 25);
    }

    #[test]
    fn id_table_lookups() {
        assert_eq!(
            pci_quirks(PciId::new(vendor::INTEL, 0x5845)),
            Q::IDENTIFY_CNS | Q::DISABLE_WRITE_ZEROES | Q::BOGUS_NID
        );
        assert_eq!(pci_quirks(PciId::new(vendor::APPLE, 0x2003)), Q::NONE);
        assert_eq!(pci_quirks(PciId::new(0xdead, 0xbeef)), Q::NONE);
        // duplicated id: the first row wins, as pci_match_id does
        assert_eq!(
            pci_quirks(PciId::new(0x1d97, 0x2263)),
            Q::DISABLE_WRITE_ZEROES
        );
        assert!(pci_quirks(PciId::new(vendor::SAMSUNG, 0xa822)).contains(Q::DELAY_BEFORE_CHK_RDY));
        assert_eq!(PCI_ID_TABLE.len(), 83);
    }

    fn padded<const N: usize>(s: &str) -> [u8; N] {
        let mut b = [b' '; N];
        b[..s.len()].copy_from_slice(s.as_bytes());
        b
    }

    #[test]
    fn identify_string_matching() {
        let mn = padded::<40>("THNSF5256GPUK TOSHIBA");
        let fr = padded::<8>("1.0");
        assert_eq!(identify_quirks(vendor::TOSHIBA, &mn, &fr), Q::NO_APST);
        // Different vendor, same model: no match.
        assert_eq!(identify_quirks(0x1234, &mn, &fr), Q::NONE);
        // Prefix with trailing non-space: no match.
        let mn2 = padded::<40>("THNSF5256GPUK TOSHIBAX");
        assert_eq!(identify_quirks(vendor::TOSHIBA, &mn2, &fr), Q::NONE);
        // Firmware keyed.
        let fr2 = padded::<8>("22301111");
        assert_eq!(
            identify_quirks(0x14a4, &padded::<40>("whatever"), &fr2),
            Q::SIMPLE_SUSPEND
        );
        let x5 = identify_quirks(
            vendor::SAMSUNG,
            &padded::<40>("Samsung Portable SSD X5"),
            &fr,
        );
        assert!(x5.contains(Q::DELAY_BEFORE_CHK_RDY | Q::NO_DEEPEST_PS | Q::IGNORE_DEV_SUBNQN));
    }

    #[test]
    fn vendor_combination() {
        let dell = DmiInfo {
            sys_vendor: Some("Dell Inc."),
            product_name: Some("XPS 15 9550"),
            ..DmiInfo::default()
        };
        assert_eq!(
            vendor_combination_quirks(PciId::new(vendor::SAMSUNG, 0xa802), &dell),
            Q::NO_DEEPEST_PS
        );
        assert_eq!(
            vendor_combination_quirks(PciId::new(vendor::SAMSUNG, 0xa804), &dell),
            Q::NONE
        );
        let lenovo = DmiInfo {
            board_name: Some("LXKT-ZXEG-N6"),
            ..DmiInfo::default()
        };
        assert_eq!(
            vendor_combination_quirks(PciId::new(1, 2), &lenovo),
            Q::NO_APST
        );
        assert_eq!(
            vendor_combination_quirks(PciId::new(1, 2), &DmiInfo::default()),
            Q::NONE
        );
    }

    #[test]
    fn queue_depth_policy() {
        let cap = Cap(0).with(Cap::MQES, 2047);
        let plain = PciId::new(1, 1);
        assert_eq!(io_queue_depth(cap, plain, Q::NONE, 1024), 1024);
        assert_eq!(
            io_queue_depth(Cap(0).with(Cap::MQES, 63), plain, Q::NONE, 1024),
            64
        );
        assert_eq!(io_queue_depth(cap, plain, Q::QDEPTH_ONE, 1024), 2);
        assert_eq!(
            io_queue_depth(Cap(0), PciId::new(vendor::SAMSUNG, 0xa821), Q::NONE, 1024),
            64
        );
        assert_eq!(
            io_queue_depth(Cap(0).with(Cap::MQES, 7), plain, Q::SHARED_TAGS, 1024),
            34
        );
        assert_eq!(io_queue_depth(cap, plain, Q::NONE, 100_000), 2048);
        assert_eq!(io_sqe_shift(Q::SQES_128_BYTES), 7);
        assert_eq!(io_sqe_shift(Q::NONE), 6);
        assert_eq!(max_io_queues(Q::SHARED_TAGS, 8), 1);
    }

    #[test]
    fn debug_lists_names() {
        let s = std::format!("{:?}", Q::NO_FUA | Q::BOGUS_NID);
        assert!(s.contains("NO_FUA") && s.contains("BOGUS_NID"));
    }
}
