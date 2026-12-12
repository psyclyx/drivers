//! What each Tigon3 *is* and *does*, as data: Linux's chip identification
//! (`tg3_detect_asic_rev()`) and its flag ladder (`tg3_get_invariants()`:
//! `5705_PLUS` .. `5717_PLUS`, the TSO, MSI, ring-size, jumbo, DMA-limit
//! and buffer-manager decisions spread over `tg3.c`), collected into one
//! row per ASIC ([`AsicInfo`], [`ASICS`]) and resolved once at attach,
//! with the revision exceptions, into a [`Chip`].
//!
//! Code reads `chip.tso`, `chip.rings.ret`, `chip.class.contains(..)` and
//! the revision-exception columns of [`Chip`] (`chip.poll_fw_extra`,
//! `chip.rdma_rsrv_1_5k`, ...); it never re-derives a family predicate
//! from the revision. What can only be learned from the running chip (the
//! bootcode's configuration in NIC SRAM, PCI Express, the board id that
//! marks a 5788) is a [`crate::ctrl::Detected`], not a column here.

use hw::flags;

use crate::error::Unsupported;
use crate::quirks::dev;

/// `tp->pci_chip_rev_id`: the chip revision, from `TG3PCI_MISC_HOST_CTRL`
/// bits 31:16 or, on parts that say [`ASIC_REV_USE_PROD_ID_REG`], from a
/// product-id register.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ChipRevId(pub u32);

/// `ASIC_REV_USE_PROD_ID_REG`: the revision lives in a product-id register.
pub const ASIC_REV_USE_PROD_ID_REG: u32 = 0x0f;

#[allow(missing_docs)]
impl ChipRevId {
    pub const CHIPREV_ID_5700_B0: Self = Self(0x7100);
    pub const CHIPREV_ID_5701_A0: Self = Self(0x0000);
    pub const CHIPREV_ID_5701_B0: Self = Self(0x0100);
    pub const CHIPREV_ID_5703_A1: Self = Self(0x1001);
    pub const CHIPREV_ID_5704_A0: Self = Self(0x2000);
    pub const CHIPREV_ID_5704_A1: Self = Self(0x2001);
    pub const CHIPREV_ID_5705_A0: Self = Self(0x3000);
    pub const CHIPREV_ID_5705_A1: Self = Self(0x3001);
    pub const CHIPREV_ID_5705_A2: Self = Self(0x3002);
    pub const CHIPREV_ID_5750_A0: Self = Self(0x4000);
    pub const CHIPREV_ID_5750_A1: Self = Self(0x4001);
    pub const CHIPREV_ID_5750_A3: Self = Self(0x4003);
    pub const CHIPREV_ID_5750_C2: Self = Self(0x4202);
    pub const CHIPREV_ID_5752_A0_HW: Self = Self(0x5000);
    pub const CHIPREV_ID_5752_A0: Self = Self(0x6000);
    pub const CHIPREV_ID_5714_A2: Self = Self(0x9002);
    pub const CHIPREV_ID_5906_A1: Self = Self(0xc001);
    pub const CHIPREV_ID_57780_A0: Self = Self(0x5778_0000);
    pub const CHIPREV_ID_57780_A1: Self = Self(0x5778_0001);
    pub const CHIPREV_ID_5717_A0: Self = Self(0x0571_7000);
    pub const CHIPREV_ID_5717_C0: Self = Self(0x0571_7200);
    pub const CHIPREV_ID_57765_A0: Self = Self(0x5778_5000);
    pub const CHIPREV_ID_5719_A0: Self = Self(0x0571_9000);
    pub const CHIPREV_ID_5720_A0: Self = Self(0x0572_0000);
    pub const CHIPREV_ID_5762_A0: Self = Self(0x0576_2000);
}

/// `tg3_chip_rev()` values Linux compares against.
#[allow(missing_docs)]
pub mod chiprev {
    pub const CHIPREV_5700_AX: u32 = 0x70;
    pub const CHIPREV_5700_BX: u32 = 0x71;
    pub const CHIPREV_5703_AX: u32 = 0x10;
    pub const CHIPREV_5704_AX: u32 = 0x20;
    pub const CHIPREV_5704_BX: u32 = 0x21;
    pub const CHIPREV_5750_AX: u32 = 0x40;
    pub const CHIPREV_5750_BX: u32 = 0x41;
    pub const CHIPREV_5784_AX: u32 = 0x57840;
    pub const CHIPREV_5761_AX: u32 = 0x57610;
    pub const CHIPREV_57765_AX: u32 = 0x0057_7650;
}

impl ChipRevId {
    /// `tg3_asic_rev()`: `pci_chip_rev_id >> 12`.
    #[inline]
    #[must_use]
    pub const fn asic_rev(self) -> u32 {
        self.0 >> 12
    }
    /// `tg3_chip_rev()`: `pci_chip_rev_id >> 8`.
    #[inline]
    #[must_use]
    pub const fn chip_rev(self) -> u32 {
        self.0 >> 8
    }
    /// `tg3_detect_asic_rev()`'s fix-ups after the read: "Wrong chip ID in
    /// 5752 A0" and the 5717 C0 that is a 5720 A0.
    #[inline]
    #[must_use]
    pub const fn normalized(self) -> Self {
        if self.0 == Self::CHIPREV_ID_5752_A0_HW.0 {
            Self::CHIPREV_ID_5752_A0
        } else if self.0 == Self::CHIPREV_ID_5717_C0.0 {
            Self::CHIPREV_ID_5720_A0
        } else {
            self
        }
    }
}

/// Where `tg3_detect_asic_rev()` reads the revision of a part whose
/// `MISC_HOST_CTRL` revision is [`ASIC_REV_USE_PROD_ID_REG`], by PCI
/// device id: `TG3PCI_GEN2_PRODID_ASICREV`, `TG3PCI_GEN15_PRODID_ASICREV`
/// or `TG3PCI_PRODID_ASICREV` (a configuration-space offset, mirrored in
/// BAR0).
#[must_use]
pub const fn prodid_register(device: u16) -> u16 {
    match device {
        dev::TIGON3_5717
        | dev::TIGON3_5717_C
        | dev::TIGON3_5718
        | dev::TIGON3_5719
        | dev::TIGON3_5720
        | dev::TIGON3_57767
        | dev::TIGON3_57764
        | dev::TIGON3_5762
        | dev::TIGON3_5725
        | dev::TIGON3_5727
        | dev::TIGON3_57787 => 0xf4,
        dev::TIGON3_57781
        | dev::TIGON3_57785
        | dev::TIGON3_57761
        | dev::TIGON3_57765
        | dev::TIGON3_57791
        | dev::TIGON3_57795
        | dev::TIGON3_57762
        | dev::TIGON3_57766
        | dev::TIGON3_57782
        | dev::TIGON3_57786 => 0xfc,
        _ => 0xbc,
    }
}

/// `tg3_detect_asic_rev()`: the revision from `MISC_HOST_CTRL`, or from
/// the product-id register `prodid` returns for the offset
/// [`prodid_register`] names; then the 5752/5717 fix-ups. Returns the
/// revision and whether it came from the product-id register (Linux:
/// "All devices that use the alternate ASIC REV location have a CPMU").
pub fn detect(
    misc_host_ctrl: u32,
    device: u16,
    prodid: impl FnOnce(u16) -> u32,
) -> (ChipRevId, bool) {
    let rev = ChipRevId(misc_host_ctrl >> 16);
    if rev.asic_rev() == ASIC_REV_USE_PROD_ID_REG {
        (
            ChipRevId(prodid(prodid_register(device))).normalized(),
            true,
        )
    } else {
        (rev.normalized(), false)
    }
}

/// `ASIC_REV_*`: the silicon family.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(missing_docs)]
pub enum Asic {
    A5700,
    A5701,
    A5703,
    A5704,
    A5705,
    A5750,
    A5752,
    A5780,
    A5714,
    A5755,
    A5787,
    A5906,
    A5784,
    A5761,
    A5785,
    A57780,
    A5717,
    A57765,
    A5719,
    A5720,
    A57766,
    A5762,
}

impl Asic {
    /// The `ASIC_REV_*` value.
    #[must_use]
    pub const fn code(self) -> u32 {
        match self {
            Asic::A5700 => 0x07,
            Asic::A5701 => 0x00,
            Asic::A5703 => 0x01,
            Asic::A5704 => 0x02,
            Asic::A5705 => 0x03,
            Asic::A5750 => 0x04,
            Asic::A5752 => 0x06,
            Asic::A5780 => 0x08,
            Asic::A5714 => 0x09,
            Asic::A5755 => 0x0a,
            Asic::A5787 => 0x0b,
            Asic::A5906 => 0x0c,
            Asic::A5784 => 0x5784,
            Asic::A5761 => 0x5761,
            Asic::A5785 => 0x5785,
            Asic::A57780 => 0x57780,
            Asic::A5717 => 0x5717,
            Asic::A57765 => 0x57785,
            Asic::A5719 => 0x5719,
            Asic::A5720 => 0x5720,
            Asic::A57766 => 0x57766,
            Asic::A5762 => 0x5762,
        }
    }

    /// The family of an `ASIC_REV_*` value, `None` for one Linux does not
    /// know.
    #[must_use]
    pub const fn from_code(code: u32) -> Option<Self> {
        let mut i = 0;
        while i < ASICS.len() {
            if ASICS[i].asic.code() == code {
                return Some(ASICS[i].asic);
            }
            i += 1;
        }
        None
    }
}

flags! {
    /// The family classes of `enum TG3_FLAGS` that `tg3_detect_asic_rev()`
    /// derives from the ASIC alone (`TG3_FLAG_5705_PLUS` .. `5717_PLUS`,
    /// `CPMU_PRESENT`).
    pub struct Class(u16) {
        /// `TG3_FLAG_5705_PLUS`.
        PLUS_5705 = 0, "TG3_FLAG_5705_PLUS";
        /// `TG3_FLAG_5750_PLUS`.
        PLUS_5750 = 1, "TG3_FLAG_5750_PLUS";
        /// `TG3_FLAG_5755_PLUS`.
        PLUS_5755 = 2, "TG3_FLAG_5755_PLUS";
        /// `TG3_FLAG_57765_PLUS`.
        PLUS_57765 = 3, "TG3_FLAG_57765_PLUS";
        /// `TG3_FLAG_57765_CLASS`.
        CLASS_57765 = 4, "TG3_FLAG_57765_CLASS";
        /// `TG3_FLAG_5717_PLUS`.
        PLUS_5717 = 5, "TG3_FLAG_5717_PLUS";
        /// `TG3_FLAG_5780_CLASS`.
        CLASS_5780 = 6, "TG3_FLAG_5780_CLASS";
        /// `TG3_FLAG_CPMU_PRESENT`: the revision came from a product-id
        /// register (the 5784/5761/5785/57780 and everything after).
        CPMU_PRESENT = 7, "TG3_FLAG_CPMU_PRESENT";
    }
}

/// How the chip segments TCP (`tg3_get_invariants()`'s "Determine TSO
/// capabilities").
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tso {
    /// No TSO.
    None,
    /// `TG3_FLAG_HW_TSO_1` (5750/5752/5780 class): header length in MSS
    /// bits 15:11; `bug` is `TG3_FLAG_TSO_BUG` (headers over 80 bytes).
    Hw1 {
        /// `TG3_FLAG_TSO_BUG`.
        bug: bool,
    },
    /// `TG3_FLAG_HW_TSO_2` (5755 .. 5785, 5906): header length << 9 in the MSS field.
    Hw2,
    /// `TG3_FLAG_HW_TSO_3` (57765 and later): header length split over the
    /// MSS field and the BD flags.
    Hw3,
    /// `TG3_FLAG_FW_TSO` (5703, 5704, 5705): TSO by firmware the driver
    /// loads into an on-chip CPU (`tg3_load_tso_firmware()`, from the
    /// caller's `tigon/tg3_tso.bin` or `tg3_tso5.bin`). Without the image,
    /// or with ASF, the chip runs without TSO
    /// ([`Controller::tso`](crate::Controller::tso)).
    Firmware {
        /// A 5705: the firmware runs on the RX CPU from the MBUF pool, and
        /// the IP/TCP option dwords go in MSS bits 15:11 as on `HW_TSO_1`
        /// (on the 5703/5704 in `base_flags` bits 15:12).
        a5705: bool,
    },
}

impl Tso {
    /// `HW_TSO_1 || HW_TSO_2 || HW_TSO_3`.
    #[must_use]
    pub const fn is_hw(self) -> bool {
        matches!(self, Tso::Hw1 { .. } | Tso::Hw2 | Tso::Hw3)
    }
    /// `TG3_FLAG_TSO_CAPABLE`: any TSO.
    #[must_use]
    pub const fn capable(self) -> bool {
        !matches!(self, Tso::None)
    }
}

/// Which interrupt modes the chip supports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Msi {
    /// INTx only.
    None,
    /// `TG3_FLAG_SUPPORT_MSI`.
    Msi,
    /// `TG3_FLAG_SUPPORT_MSI` + `TG3_FLAG_1SHOT_MSI` (5755 and later, 5906).
    OneShot,
}

/// Which `tg3_get_*_nvram_info()` decodes `NVRAM_CFG1`
/// ([`crate::wire::nvram`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NvramFamily {
    /// 5700/5701: a serial EEPROM behind `GRC_EEPROM_ADDR`, no NVRAM interface.
    Eeprom,
    /// `tg3_get_nvram_info()`.
    Legacy,
    /// `tg3_get_5752_nvram_info()`.
    N5752,
    /// `tg3_get_5755_nvram_info()`.
    N5755,
    /// `tg3_get_5787_nvram_info()` (5787, 5784, 5785).
    N5787,
    /// `tg3_get_5761_nvram_info()`.
    N5761,
    /// `tg3_get_5906_nvram_info()`.
    N5906,
    /// `tg3_get_57780_nvram_info()` (57780, 57765 class).
    N57780,
    /// `tg3_get_5717_nvram_info()` (5717, 5719).
    N5717,
    /// `tg3_get_5720_nvram_info()` (5720, 5762).
    N5720,
}

/// Where the APE lock registers live (`tg3_ape_lock()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApeLocks {
    /// `TG3_APE_LOCK_REQ`/`TG3_APE_LOCK_GRANT` (5761), no GPIO lock.
    Legacy,
    /// `TG3_APE_PER_LOCK_REQ`/`TG3_APE_PER_LOCK_GRANT`.
    PerFunction,
}

/// `struct tg3_bufmgr_config` (`tg3_init_bufmgr_config()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bufmgr {
    /// `mbuf_read_dma_low_water`.
    pub rdma_low: u32,
    /// `mbuf_mac_rx_low_water`.
    pub macrx_low: u32,
    /// `mbuf_high_water`.
    pub high: u32,
    /// `mbuf_read_dma_low_water_jumbo`.
    pub rdma_low_jumbo: u32,
    /// `mbuf_mac_rx_low_water_jumbo`.
    pub macrx_low_jumbo: u32,
    /// `mbuf_high_water_jumbo`.
    pub high_jumbo: u32,
}

/// `DEFAULT_DMA_LOW_WATER`.
pub const DMA_LOW_WATER: u32 = 0x05;
/// `DEFAULT_DMA_HIGH_WATER`.
pub const DMA_HIGH_WATER: u32 = 0x0a;

const BUFMGR_57765: Bufmgr = Bufmgr {
    rdma_low: 0x00,
    macrx_low: 0x2a,
    high: 0xa0,
    rdma_low_jumbo: 0x00,
    macrx_low_jumbo: 0x7e,
    high_jumbo: 0xea,
};
const BUFMGR_5705: Bufmgr = Bufmgr {
    rdma_low: 0x00,
    macrx_low: 0x10,
    high: 0x60,
    rdma_low_jumbo: 0x00,
    macrx_low_jumbo: 0x4b,
    high_jumbo: 0x96,
};
const BUFMGR_5906: Bufmgr = Bufmgr {
    macrx_low: 0x04,
    high: 0x10,
    ..BUFMGR_5705
};
const BUFMGR_5700: Bufmgr = Bufmgr {
    rdma_low: 0x50,
    macrx_low: 0x20,
    high: 0x60,
    rdma_low_jumbo: 0x130,
    macrx_low_jumbo: 0x98,
    high_jumbo: 0x17c,
};

/// Ring sizes the hardware fixes per family (`TG3_RX_STD_RING_SIZE`,
/// `TG3_RX_JMB_RING_SIZE`, `tg3_rx_ret_ring_size()`), in descriptors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rings {
    /// The standard producer ring.
    pub std: u32,
    /// The jumbo producer ring.
    pub jumbo: u32,
    /// The receive return ring.
    pub ret: u32,
}

/// One ASIC's row: every decision `tg3.c` makes from the ASIC alone.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AsicInfo {
    /// The family.
    pub asic: Asic,
    /// A name for logs.
    pub name: &'static str,
    /// The family classes.
    pub class: Class,
    /// TSO before revision exceptions.
    pub tso: Tso,
    /// MSI support before revision exceptions.
    pub msi: Msi,
    /// `TG3_FLAG_LRG_PROD_RING_CAP`: 2048-entry standard ring (5717/5719/5720/5762).
    pub lrg_prod_ring: bool,
    /// `TG3_FLAG_SHORT_DMA_BUG`: a DMA of 8 bytes or less hangs the chip.
    pub short_dma_bug: bool,
    /// `tp->dma_limit`: transmit BDs longer than this are split (5719: 4 KiB).
    pub dma_limit: u32,
    /// `tp->rx_std_max_post`: "Increment the rx prod index on the rx std
    /// ring by at most 8 for these chips to workaround hw errata" (5750,
    /// 5752, 5755); `None` is the ring size.
    pub rx_std_max_post: Option<u32>,
    /// The standard ring BD cache (`TG3_SRAM_RX_STD_BDCACHE_SIZE_*`).
    pub std_bdcache: u32,
    /// `tg3_init_bufmgr_config()`.
    pub bufmgr: Bufmgr,
    /// Send ring control blocks in NIC SRAM (`tg3_tx_rcbs_disable()`).
    pub tx_rcbs: u32,
    /// Receive return ring control blocks (`tg3_rx_ret_rcbs_disable()`).
    pub ret_rcbs: u32,
    /// The NVRAM decoder.
    pub nvram: NvramFamily,
    /// The APE lock registers.
    pub ape_locks: ApeLocks,
    /// The function sits on PCI-X (or conventional PCI) and Linux needs its
    /// PCI-X capability (`!5705_PLUS || 5780_CLASS`; `tg3_get_invariants()`:
    /// "Cannot find PCI-X capability, aborting").
    pub pcix: bool,
    /// DMA address bits the chip (or the bridge inside it) can reach:
    /// 40 on the 5780 class (`TG3_FLAG_40BIT_DMA_BUG`: "The EPB bridge inside
    /// 5714, 5715, and 5780 cannot support DMA addresses > 40-bit"), else 64.
    pub dma_bits: u8,
    /// `BUFMGR_MB_POOL_SIZE` on parts that need the MBUF/descriptor pools
    /// placed (before the 5705: 64 KiB on the 5704, 96 KiB otherwise).
    pub mbuf_pool: Option<u32>,
    /// The 5906's VCPU: the bootcode reports through `VCPU_STATUS`, and
    /// the mailboxes sit behind `GRCMBOX_BASE`.
    pub vcpu: bool,
    /// `TG3_FLAG_USE_PHYLIB` (5785, 57780): an external PHY driven through
    /// Linux's phylib ([`crate::phylib`]).
    pub phylib: bool,
}

const fn class(asic: Asic) -> Class {
    use Asic as A;
    let mut c = Class::NONE;
    let p5717 = matches!(asic, A::A5717 | A::A5719 | A::A5720);
    let c57765 = matches!(asic, A::A57765 | A::A57766);
    if p5717 {
        c = c.with(Class::PLUS_5717);
    }
    if c57765 {
        c = c.with(Class::CLASS_57765);
    }
    let p57765 = p5717 || c57765 || matches!(asic, A::A5762);
    if p57765 {
        c = c.with(Class::PLUS_57765);
    }
    // "Intentionally exclude ASIC_REV_5906"
    let p5755 = p57765
        || matches!(
            asic,
            A::A5755 | A::A5787 | A::A5784 | A::A5761 | A::A5785 | A::A57780
        );
    if p5755 {
        c = c.with(Class::PLUS_5755);
    }
    let c5780 = matches!(asic, A::A5780 | A::A5714);
    if c5780 {
        c = c.with(Class::CLASS_5780);
    }
    let p5750 = p5755 || c5780 || matches!(asic, A::A5750 | A::A5752 | A::A5906);
    if p5750 {
        c = c.with(Class::PLUS_5750);
    }
    if p5750 || matches!(asic, A::A5705) {
        c = c.with(Class::PLUS_5705);
    }
    // ASIC_REV_USE_PROD_ID_REG parts: 5784 and later families.
    if p57765 || matches!(asic, A::A5784 | A::A5761 | A::A5785 | A::A57780) {
        c = c.with(Class::CPMU_PRESENT);
    }
    c
}

const fn row(asic: Asic, name: &'static str) -> AsicInfo {
    use Asic as A;
    let class = class(asic);
    let tso = if class.contains(Class::PLUS_57765) {
        Tso::Hw3
    } else if class.contains(Class::PLUS_5755) || matches!(asic, A::A5906) {
        Tso::Hw2
    } else if class.contains(Class::PLUS_5750) {
        Tso::Hw1 { bug: true }
    } else if !matches!(asic, A::A5700 | A::A5701) {
        Tso::Firmware {
            a5705: matches!(asic, A::A5705),
        }
    } else {
        Tso::None
    };
    let msi = if class.contains(Class::PLUS_5755) || matches!(asic, A::A5906) {
        Msi::OneShot
    } else if class.contains(Class::PLUS_5750) {
        Msi::Msi
    } else {
        Msi::None
    };
    let lrg_prod_ring = matches!(asic, A::A5717 | A::A5719 | A::A5720 | A::A5762);
    let std_bdcache = if !class.contains(Class::PLUS_5750)
        || class.contains(Class::CLASS_5780)
        || matches!(asic, A::A5750 | A::A5752)
        || class.contains(Class::PLUS_57765)
    {
        128
    } else if matches!(asic, A::A5755 | A::A5787) {
        64
    } else {
        32
    };
    let bufmgr = if class.contains(Class::PLUS_57765) {
        BUFMGR_57765
    } else if matches!(asic, A::A5906) {
        BUFMGR_5906
    } else if class.contains(Class::PLUS_5705) {
        BUFMGR_5705
    } else {
        BUFMGR_5700
    };
    let tx_rcbs = if !class.contains(Class::PLUS_5705) {
        16
    } else if class.contains(Class::PLUS_5717) {
        4
    } else if class.contains(Class::CLASS_57765) || matches!(asic, A::A5762) {
        2
    } else {
        1
    };
    let ret_rcbs = if class.contains(Class::PLUS_5717) {
        17
    } else if !class.contains(Class::PLUS_5705) {
        16
    } else if matches!(asic, A::A5755 | A::A5762) || class.contains(Class::CLASS_57765) {
        4
    } else {
        1
    };
    let nvram = match asic {
        A::A5700 | A::A5701 => NvramFamily::Eeprom,
        A::A5752 => NvramFamily::N5752,
        A::A5755 => NvramFamily::N5755,
        A::A5787 | A::A5784 | A::A5785 => NvramFamily::N5787,
        A::A5761 => NvramFamily::N5761,
        A::A5906 => NvramFamily::N5906,
        A::A57780 | A::A57765 | A::A57766 => NvramFamily::N57780,
        A::A5717 | A::A5719 => NvramFamily::N5717,
        A::A5720 | A::A5762 => NvramFamily::N5720,
        _ => NvramFamily::Legacy,
    };
    AsicInfo {
        asic,
        name,
        class,
        tso,
        msi,
        lrg_prod_ring,
        short_dma_bug: class.contains(Class::PLUS_5755) || matches!(asic, A::A5906),
        dma_limit: if matches!(asic, A::A5719) { 4096 } else { 0 },
        rx_std_max_post: if matches!(asic, A::A5750 | A::A5752 | A::A5755) {
            Some(8)
        } else {
            None
        },
        std_bdcache,
        bufmgr,
        tx_rcbs,
        ret_rcbs,
        nvram,
        ape_locks: if matches!(asic, A::A5761) {
            ApeLocks::Legacy
        } else {
            ApeLocks::PerFunction
        },
        pcix: !class.contains(Class::PLUS_5705) || class.contains(Class::CLASS_5780),
        dma_bits: if class.contains(Class::CLASS_5780) {
            40
        } else {
            64
        },
        mbuf_pool: if class.contains(Class::PLUS_5705) {
            None
        } else if matches!(asic, A::A5704) {
            Some(crate::regs::sram::MBUF_POOL_SIZE64)
        } else {
            Some(crate::regs::sram::MBUF_POOL_SIZE96)
        },
        vcpu: matches!(asic, A::A5906),
        phylib: matches!(asic, A::A5785 | A::A57780),
    }
}

/// One row per `ASIC_REV_*` Linux knows.
pub const ASICS: &[AsicInfo] = &[
    row(Asic::A5700, "BCM5700"),
    row(Asic::A5701, "BCM5701"),
    row(Asic::A5703, "BCM5703"),
    row(Asic::A5704, "BCM5704"),
    row(Asic::A5705, "BCM5705"),
    row(Asic::A5750, "BCM5750"),
    row(Asic::A5752, "BCM5752"),
    row(Asic::A5780, "BCM5780"),
    row(Asic::A5714, "BCM5714"),
    row(Asic::A5755, "BCM5755"),
    row(Asic::A5787, "BCM5787"),
    row(Asic::A5906, "BCM5906"),
    row(Asic::A5784, "BCM5784"),
    row(Asic::A5761, "BCM5761"),
    row(Asic::A5785, "BCM5785"),
    row(Asic::A57780, "BCM57780"),
    row(Asic::A5717, "BCM5717"),
    row(Asic::A57765, "BCM57765"),
    row(Asic::A5719, "BCM5719"),
    row(Asic::A5720, "BCM5720"),
    row(Asic::A57766, "BCM57766"),
    row(Asic::A5762, "BCM5762"),
];

/// The row of `asic`.
#[must_use]
pub const fn info(asic: Asic) -> &'static AsicInfo {
    let mut i = 0;
    while i < ASICS.len() {
        if matches_asic(ASICS[i].asic, asic) {
            return &ASICS[i];
        }
        i += 1;
    }
    &ASICS[0]
}

const fn matches_asic(a: Asic, b: Asic) -> bool {
    a.code() == b.code()
}

/// A Tigon3 resolved at attach: its revision, its ASIC row, and every
/// decision Linux makes from the revision on top of the row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chip {
    /// `tp->pci_chip_rev_id`.
    pub rev: ChipRevId,
    /// The ASIC row.
    pub info: &'static AsicInfo,
    /// The family classes.
    pub class: Class,
    /// TSO, after "5719 A0: Do nothing. HW bug" and the 5750 C2 TSO bug fix.
    pub tso: Tso,
    /// MSI, after "5750 AX/BX: no MSI".
    pub msi: Msi,
    /// `TG3_FLAG_SUPPORT_MSIX`: up to [`MSIX_VECTORS`] vectors (57765 and later).
    pub msix: bool,
    /// `TG3_FLAG_USE_JUMBO_BDFLAG` (57765 and later, except 5719 A0).
    pub jumbo_bdflag: bool,
    /// `TG3_FLAG_JUMBO_CAPABLE`.
    pub jumbo_capable: bool,
    /// The fixed ring sizes.
    pub rings: Rings,
    /// "Set these bits to enable statistics workaround" (5717, 5762, 5719
    /// A0, 5720 A0): `HOSTCC_MODE_ATTN`, `GRC_MODE_IRQ_ON_FLOW_ATTN`,
    /// `BUFMGR_MODE_MBLOW_ATTN_ENAB`, and `rx_discards` from
    /// `HOSTCC_FLOW_ATTN` rather than `RCVLPC_IN_DISCARDS_CNT`.
    pub stats_attn: bool,
    /// "The 57765 A0 needs a little more time" after the bootcode (`tg3_poll_fw()`).
    pub poll_fw_extra: bool,
    /// 5719 A0 / 5762: `TG3_RDMA_RSRVCTRL` margins of 320 B and FIFO marks
    /// of 1.5 KiB (`tg3_reset_hw()`).
    pub rdma_rsrv_1_5k: bool,
    /// The 5784 AX CPMU clock fix-ups (`tg3_reset_hw()`, `tg3_setup_phy()`).
    pub cpmu_5784_ax: bool,
    /// 5784 AX / 5761 AX: drop the 12.5 MHz 1000 Mb/s MAC clock after a
    /// PHY reset (`tg3_phy_reset()`).
    pub lspd_1000mb_fix: bool,
    /// 5762 A0: PHY DSP `0xffb = 0x4000` after a PHY reset.
    pub phydsp_5762_a0: bool,
    /// The PHY can do EEE (`tg3_phy_probe()`: 5719, 5720, 57766, 5762, and
    /// 5717/57765 past A0), given a copper PHY.
    pub eee: bool,
    /// 5700 BX: "5700 BX chips need to have their TX producer index
    /// mailboxes written twice to workaround a bug" (`TG3_FLAG_TXD_MBOX_HWBUG`).
    pub txd_mbox_hwbug: bool,
    /// 5701: "Back to back register writes can cause problems on these
    /// chips, the workaround is to read back all reg writes except those to
    /// mailbox regs" (`tg3_write_flush_reg32()`).
    pub flush_writes: bool,
    /// 5703/5704 AX: `TG3_PHYFLG_ADC_BUG`.
    pub adc_bug: bool,
    /// 5704 A0: `TG3_PHYFLG_5704_A0_BUG`, and `PCISTATE_RETRY_SAME_DMA` in PCI-X mode.
    pub a0_5704: bool,
    /// 5704 BX: "Enable some hw fixes" in `TG3PCI_MSI_DATA`.
    pub msi_data_fix_5704_bx: bool,
    /// 5703 A1: `MAC_SERDES_CFG = 0x616000` on a TBI SerDes.
    pub serdes_cfg_5703_a1: bool,
    /// 5906 A1: `ISO_PKT_TX` set to 2.
    pub iso_pkt_tx_5906_a1: bool,
    /// 5704 past A1: the hardware-autonegotiation workaround writes
    /// `MAC_SERDES_CFG` (`tg3_setup_fiber_hw_autoneg()`).
    pub hw_autoneg_workaround: bool,
}

/// `TG3_IRQ_MAX_VECS`: MSI-X vectors a 57765+ part can use.
pub const MSIX_VECTORS: u32 = 5;

impl Chip {
    /// Resolve the revision read at attach: the ASIC row plus Linux's
    /// revision exceptions. `Unsupported::Chip` for an ASIC Linux does
    /// not know.
    pub const fn resolve(rev: ChipRevId) -> Result<Self, Unsupported> {
        let Some(asic) = Asic::from_code(rev.asic_rev()) else {
            return Err(Unsupported::Chip(rev.0));
        };
        Ok(Self::of(rev, info(asic)))
    }

    /// The firmware image Linux requests for this chip (`tp->fw_needed`):
    /// the 5701 A0 fix, or the TSO firmware of a 5703/5704/5705 (the
    /// 57766's EEE patch is not loaded by this driver).
    #[must_use]
    pub const fn firmware(&self) -> Option<crate::wire::fw::Need> {
        use crate::wire::fw::Need;
        if self.rev.0 == ChipRevId::CHIPREV_ID_5701_A0.0 {
            return Some(Need::Fix5701A0);
        }
        match self.tso {
            Tso::Firmware { a5705: true } => Some(Need::Tso5705),
            Tso::Firmware { a5705: false } => Some(Need::Tso),
            _ => None,
        }
    }

    /// The resolution itself, for any row (the table's tests use it on
    /// every ASIC, supported or not).
    #[must_use]
    pub const fn of(rev: ChipRevId, info: &'static AsicInfo) -> Self {
        use Asic as A;
        let class = info.class;
        let asic = info.asic;
        let tso = if rev.0 == ChipRevId::CHIPREV_ID_5719_A0.0 {
            // linux: "Do nothing. HW bug."
            Tso::None
        } else if rev.0 == ChipRevId::CHIPREV_ID_5705_A0.0 {
            Tso::None
        } else {
            match info.tso {
                Tso::Hw1 { .. } => Tso::Hw1 {
                    bug: !(matches!(asic, A::A5750) && rev.0 >= ChipRevId::CHIPREV_ID_5750_C2.0),
                },
                t => t,
            }
        };
        // linux: "5750 AX/BX" and the single-port 5714 up to A2 do not do
        // MSI; the 5714 test needs the peer function, so every 5714 up to
        // A2 runs INTx here.
        let msi = match info.msi {
            Msi::Msi
                if rev.chip_rev() == chiprev::CHIPREV_5750_AX
                    || rev.chip_rev() == chiprev::CHIPREV_5750_BX
                    || (matches!(asic, A::A5714) && rev.0 <= ChipRevId::CHIPREV_ID_5714_A2.0) =>
            {
                Msi::None
            }
            m => m,
        };
        let jumbo_bdflag =
            class.contains(Class::PLUS_57765) && rev.0 != ChipRevId::CHIPREV_ID_5719_A0.0;
        let jumbo_capable =
            !class.contains(Class::PLUS_5705) || class.contains(Class::CLASS_5780) || jumbo_bdflag;
        let ret = if info.lrg_prod_ring {
            4096
        } else if jumbo_capable && !class.contains(Class::CLASS_5780) {
            1024
        } else {
            512
        };
        let rings = Rings {
            std: if info.lrg_prod_ring { 2048 } else { 512 },
            jumbo: if info.lrg_prod_ring { 1024 } else { 256 },
            ret,
        };
        let a0_5719_5720 =
            rev.0 == ChipRevId::CHIPREV_ID_5719_A0.0 || rev.0 == ChipRevId::CHIPREV_ID_5720_A0.0;
        let eee = match asic {
            A::A5719 | A::A5720 | A::A57766 | A::A5762 => true,
            A::A5717 => rev.0 != ChipRevId::CHIPREV_ID_5717_A0.0,
            A::A57765 => rev.0 != ChipRevId::CHIPREV_ID_57765_A0.0,
            _ => false,
        };
        Self {
            rev,
            info,
            class,
            tso,
            msi,
            msix: class.contains(Class::PLUS_57765),
            jumbo_bdflag,
            jumbo_capable,
            rings,
            stats_attn: matches!(asic, A::A5717 | A::A5762) || a0_5719_5720,
            poll_fw_extra: rev.0 == ChipRevId::CHIPREV_ID_57765_A0.0,
            rdma_rsrv_1_5k: rev.0 == ChipRevId::CHIPREV_ID_5719_A0.0 || matches!(asic, A::A5762),
            cpmu_5784_ax: rev.chip_rev() == chiprev::CHIPREV_5784_AX,
            lspd_1000mb_fix: rev.chip_rev() == chiprev::CHIPREV_5784_AX
                || rev.chip_rev() == chiprev::CHIPREV_5761_AX,
            phydsp_5762_a0: rev.0 == ChipRevId::CHIPREV_ID_5762_A0.0,
            eee,
            txd_mbox_hwbug: rev.chip_rev() == chiprev::CHIPREV_5700_BX,
            flush_writes: matches!(asic, A::A5701),
            adc_bug: rev.chip_rev() == chiprev::CHIPREV_5703_AX
                || rev.chip_rev() == chiprev::CHIPREV_5704_AX,
            a0_5704: rev.0 == ChipRevId::CHIPREV_ID_5704_A0.0,
            msi_data_fix_5704_bx: rev.chip_rev() == chiprev::CHIPREV_5704_BX,
            serdes_cfg_5703_a1: rev.0 == ChipRevId::CHIPREV_ID_5703_A1.0,
            iso_pkt_tx_5906_a1: rev.0 == ChipRevId::CHIPREV_ID_5906_A1.0,
            hw_autoneg_workaround: matches!(asic, A::A5704)
                && rev.0 != ChipRevId::CHIPREV_ID_5704_A0.0
                && rev.0 != ChipRevId::CHIPREV_ID_5704_A1.0,
        }
    }

    /// The ASIC.
    #[inline]
    #[must_use]
    pub const fn asic(&self) -> Asic {
        self.info.asic
    }
    /// Is the ASIC `a`?
    #[inline]
    #[must_use]
    pub const fn is(&self, a: Asic) -> bool {
        matches_asic(self.info.asic, a)
    }
    /// Is any of the classes in `c` set?
    #[inline]
    #[must_use]
    pub const fn has(&self, c: Class) -> bool {
        self.class.intersects(c)
    }
    /// `tp->rx_std_max_post`.
    #[inline]
    #[must_use]
    pub const fn rx_std_max_post(&self) -> u32 {
        match self.info.rx_std_max_post {
            Some(n) => n,
            None => self.rings.std,
        }
    }
    /// `TG3_MAX_MTU()`: 9000 on a jumbo-capable part, 1500 otherwise.
    #[inline]
    #[must_use]
    pub const fn max_mtu(&self) -> u32 {
        if self.jumbo_capable { 9000 } else { 1500 }
    }
    /// Where this chip's mailboxes are.
    #[inline]
    #[must_use]
    pub const fn mailboxes(&self) -> crate::regs::Mailboxes {
        if self.info.vcpu {
            crate::regs::Mailboxes::GRCMBOX
        } else {
            crate::regs::Mailboxes::DIRECT
        }
    }
    /// `TG3_FLAG_SUPPORT_MSI` / `1SHOT_MSI`.
    #[inline]
    #[must_use]
    pub const fn one_shot_msi(&self) -> bool {
        matches!(self.msi, Msi::OneShot)
    }
    /// `tp->mi_mode` (`MAC_MI_MODE_500KHZ_CONST` with a CPMU, else `MAC_MI_MODE_BASE`).
    #[inline]
    #[must_use]
    pub const fn mi_mode(&self) -> u32 {
        if self.class.contains(Class::CPMU_PRESENT) {
            crate::regs::mi::MODE_500KHZ_CONST
        } else {
            crate::regs::mi::MODE_BASE
        }
    }
    /// The TX descriptor rules the data path enforces.
    #[must_use]
    pub const fn tx_caps(&self, mtu: u32) -> crate::wire::tx::TxCaps {
        crate::wire::tx::TxCaps {
            tso: self.tso,
            short_dma_bug: self.info.short_dma_bug,
            dma_limit: if self.is(Asic::A57766) {
                // linux: tg3_reset_hw(): 57766 limits BDs to 2 KiB at the
                // standard MTU.
                if mtu <= 1500 { 2048 } else { 0 }
            } else {
                self.info.dma_limit
            },
            jumbo_bdflag: self.jumbo_bdflag,
            tso_4g_5762: self.is(Asic::A5762),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_code_round_trips() {
        for r in ASICS {
            assert_eq!(Asic::from_code(r.asic.code()), Some(r.asic));
            assert_eq!(info(r.asic), r);
        }
        assert_eq!(Asic::from_code(0x5), None);
    }

    /// The class ladder of `tg3_detect_asic_rev()`: each class implies the
    /// older ones.
    #[test]
    fn classes_nest() {
        for r in ASICS {
            let c = r.class;
            if c.contains(Class::PLUS_5717) || c.contains(Class::CLASS_57765) {
                assert!(c.contains(Class::PLUS_57765), "{}", r.name);
            }
            if c.contains(Class::PLUS_57765) {
                assert!(c.contains(Class::PLUS_5755), "{}", r.name);
            }
            if c.contains(Class::PLUS_5755) || c.contains(Class::CLASS_5780) {
                assert!(c.contains(Class::PLUS_5750), "{}", r.name);
            }
            if c.contains(Class::PLUS_5750) {
                assert!(c.contains(Class::PLUS_5705), "{}", r.name);
            }
        }
        assert!(!info(Asic::A5906).class.contains(Class::PLUS_5755));
        assert!(info(Asic::A5906).class.contains(Class::PLUS_5750));
    }

    #[test]
    fn detection_reads_the_product_id_register() {
        let (rev, alt) = detect(0xf000_0000, dev::TIGON3_5720, |reg| {
            assert_eq!(reg, 0xf4);
            0x0572_0000
        });
        assert!(alt);
        assert_eq!(rev, ChipRevId::CHIPREV_ID_5720_A0);
        let (rev, _) = detect(0xf000_0000, dev::TIGON3_57765, |reg| {
            assert_eq!(reg, 0xfc);
            0x5778_5100
        });
        assert_eq!(Chip::resolve(rev).unwrap().asic(), Asic::A57765);
        let (rev, alt) = detect(0x4201_0000, 0x1677, |_| unreachable!());
        assert!(!alt);
        assert_eq!(rev, ChipRevId(0x4201));
        // 5717 C0 is a 5720 A0; 5752 A0 reports the wrong id.
        let (rev, _) = detect(0xf000_0000, dev::TIGON3_5717_C, |_| 0x0571_7200);
        assert_eq!(rev, ChipRevId::CHIPREV_ID_5720_A0);
        let (rev, _) = detect(0x5000_0000, 0x1600, |_| 0);
        assert_eq!(rev, ChipRevId::CHIPREV_ID_5752_A0);
    }

    #[test]
    fn revision_exceptions() {
        let a0 = Chip::of(ChipRevId::CHIPREV_ID_5719_A0, info(Asic::A5719));
        assert_eq!(a0.tso, Tso::None);
        assert!(!a0.jumbo_bdflag && !a0.jumbo_capable);
        assert!(a0.stats_attn && a0.rdma_rsrv_1_5k);
        let b0 = Chip::of(ChipRevId(0x0571_9001), info(Asic::A5719));
        assert_eq!(b0.tso, Tso::Hw3);
        assert!(b0.jumbo_bdflag && !b0.stats_attn);
        assert_eq!(b0.tx_caps(1500).dma_limit, 4096);
        let c2 = Chip::of(ChipRevId::CHIPREV_ID_5750_C2, info(Asic::A5750));
        assert_eq!(c2.tso, Tso::Hw1 { bug: false });
        let a1 = Chip::of(ChipRevId::CHIPREV_ID_5750_A1, info(Asic::A5750));
        assert_eq!(a1.tso, Tso::Hw1 { bug: true });
        assert_eq!(a1.msi, Msi::None);
        assert_eq!(a1.rx_std_max_post(), 8);
        let c5720 = Chip::of(ChipRevId(0x0572_0100), info(Asic::A5720));
        assert_eq!(
            c5720.rings,
            Rings {
                std: 2048,
                jumbo: 1024,
                ret: 4096
            }
        );
        assert_eq!(c5720.info.tx_rcbs, 4);
        assert_eq!(c5720.info.ret_rcbs, 17);
        let c5761 = Chip::of(ChipRevId(0x0576_1100), info(Asic::A5761));
        assert_eq!(
            c5761.rings,
            Rings {
                std: 512,
                jumbo: 256,
                ret: 512
            }
        );
        assert_eq!(c5761.info.ape_locks, ApeLocks::Legacy);
        let c57766 = Chip::of(ChipRevId(0x5776_6000), info(Asic::A57766));
        assert_eq!(c57766.tx_caps(1500).dma_limit, 2048);
        assert_eq!(c57766.tx_caps(9000).dma_limit, 0);
        assert_eq!(c57766.rings.ret, 1024);
    }

    #[test]
    fn every_known_family_resolves() {
        use crate::wire::fw::Need;
        // The phylib parts; the 5701 A0 with its fix; the FW TSO parts.
        let c = Chip::resolve(ChipRevId(0x0578_5000)).unwrap();
        assert!(c.info.phylib && c.firmware().is_none());
        assert!(
            Chip::resolve(ChipRevId::CHIPREV_ID_57780_A1)
                .unwrap()
                .info
                .phylib
        );
        let a0 = Chip::resolve(ChipRevId::CHIPREV_ID_5701_A0).unwrap();
        assert_eq!(a0.firmware(), Some(Need::Fix5701A0));
        assert_eq!(a0.tso, Tso::None);
        assert_eq!(
            Chip::resolve(ChipRevId(0x2100)).unwrap().firmware(),
            Some(Need::Tso)
        );
        assert_eq!(
            Chip::resolve(ChipRevId(0x3003)).unwrap().firmware(),
            Some(Need::Tso5705)
        );
        // 5705 A0: no TSO, no firmware.
        assert_eq!(
            Chip::resolve(ChipRevId::CHIPREV_ID_5705_A0)
                .unwrap()
                .firmware(),
            None
        );
        for rev in [0x7100, 0x0105, 0x1002, 0x2003, 0x9003, 0xc001] {
            assert!(Chip::resolve(ChipRevId(rev)).is_ok(), "{rev:#x}");
        }
        assert!(matches!(
            Chip::resolve(ChipRevId(0x5000)),
            Err(Unsupported::Chip(_))
        ));
        assert!(Chip::resolve(ChipRevId(0x0572_0000)).is_ok());
    }
}
