//! The ATA task file as a plain value (Linux `struct ata_taskfile`,
//! `include/linux/libata.h`; ACS-3 §7.1 "Command inputs/outputs") and the
//! status/error register and signature decoders around it.
//!
//! A [`Taskfile`] is what a Register H2D FIS carries to the device and what
//! a D2H Register FIS, a PIO Setup FIS or the NCQ error log carries back.
//! Encoding LBA28/LBA48 addresses into it (`ata_build_rw_tf()`) and reading
//! them back are the only arithmetic here, and both are proven in
//! `proofs.rs`.

/// ATA status register bits (`ATA_BUSY` ... `ATA_ERR`, ACS-3 §6.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct Status(pub u8);

impl Status {
    /// Busy (`ATA_BUSY`).
    pub const BSY: u8 = 1 << 7;
    /// Device Ready (`ATA_DRDY`).
    pub const DRDY: u8 = 1 << 6;
    /// Device Fault (`ATA_DF`).
    pub const DF: u8 = 1 << 5;
    /// Drive Seek Complete (`ATA_DSC`), obsolete.
    pub const DSC: u8 = 1 << 4;
    /// Data Request (`ATA_DRQ`).
    pub const DRQ: u8 = 1 << 3;
    /// Corrected data (`ATA_CORR`), obsolete.
    pub const CORR: u8 = 1 << 2;
    /// Sense Data Available (`ATA_SENSE`).
    pub const SENSE: u8 = 1 << 1;
    /// Error (`ATA_ERR`).
    pub const ERR: u8 = 1 << 0;

    /// `BSY` set.
    #[inline(always)]
    #[must_use]
    pub const fn is_busy(self) -> bool {
        self.0 & Self::BSY != 0
    }
    /// `DRQ` set.
    #[inline(always)]
    #[must_use]
    pub const fn has_drq(self) -> bool {
        self.0 & Self::DRQ != 0
    }
    /// `ERR` or `DF` set: the command failed (`ata_eh_analyze_tf()`:
    /// `stat & (ATA_ERR | ATA_DF)`).
    #[inline(always)]
    #[must_use]
    pub const fn is_error(self) -> bool {
        self.0 & (Self::ERR | Self::DF) != 0
    }
    /// Linux `ata_ok()`: `DRDY` set and none of `BSY`, `DF`, `DRQ`, `ERR`.
    #[inline(always)]
    #[must_use]
    pub const fn is_ok(self) -> bool {
        self.0 & (Self::BSY | Self::DRDY | Self::DF | Self::DRQ | Self::ERR) == Self::DRDY
    }
    /// Linux `ata_eh_analyze_tf()`'s host state machine check: anything
    /// other than exactly `DRDY` among `BSY | DRQ | DRDY` means the device
    /// and host disagree about the protocol state and a reset is needed.
    #[inline(always)]
    #[must_use]
    pub const fn is_hsm_violation(self) -> bool {
        self.0 & (Self::BSY | Self::DRQ | Self::DRDY) != Self::DRDY
    }
    /// Linux `ata_check_ready()`: `Ok(true)` if not busy, `Err(())` if the
    /// status reads `0xff` (no device, or not ready yet), `Ok(false)` if
    /// still busy.
    #[inline]
    #[must_use]
    pub const fn check_ready(self) -> Ready {
        if !self.is_busy() {
            Ready::Ready
        } else if self.0 == 0xff {
            Ready::NoDevice
        } else {
            Ready::Busy
        }
    }
}

/// Result of [`Status::check_ready`] (Linux `ata_check_ready()` returns
/// 1 / -ENODEV / 0).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ready {
    /// `BSY` is clear.
    Ready,
    /// Status reads `0xff`: no device, or a device that has not yet
    /// driven the bus.
    NoDevice,
    /// `BSY` is set.
    Busy,
}

/// ATA error register bits (`ATA_ICRC` ... `ATA_AMNF`, ACS-3 §6.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct AtaError(pub u8);

impl AtaError {
    /// Interface CRC error (`ATA_ICRC`).
    pub const ICRC: u8 = 1 << 7;
    /// Uncorrectable media error (`ATA_UNC`).
    pub const UNC: u8 = 1 << 6;
    /// Media changed (`ATA_MC`).
    pub const MC: u8 = 1 << 5;
    /// ID Not Found (`ATA_IDNF`).
    pub const IDNF: u8 = 1 << 4;
    /// Media change requested (`ATA_MCR`).
    pub const MCR: u8 = 1 << 3;
    /// Command aborted (`ATA_ABORTED`).
    pub const ABRT: u8 = 1 << 2;
    /// Track 0 not found / End of media (`ATA_TRK0NF`).
    pub const TRK0NF: u8 = 1 << 1;
    /// Address mark not found / Illegal length (`ATA_AMNF`).
    pub const AMNF: u8 = 1 << 0;

    /// The device aborted the command (unsupported or illegal).
    #[inline(always)]
    #[must_use]
    pub const fn is_aborted(self) -> bool {
        self.0 & Self::ABRT != 0
    }
    /// `ICRC`: Linux charges `AC_ERR_ATA_BUS` and resets.
    #[inline(always)]
    #[must_use]
    pub const fn is_interface_crc(self) -> bool {
        self.0 & Self::ICRC != 0
    }
    /// `UNC` or `AMNF`: Linux `AC_ERR_MEDIA`.
    #[inline(always)]
    #[must_use]
    pub const fn is_media(self) -> bool {
        self.0 & (Self::UNC | Self::AMNF) != 0
    }
    /// `IDNF`: Linux `AC_ERR_INVALID` (address out of range).
    #[inline(always)]
    #[must_use]
    pub const fn is_invalid_address(self) -> bool {
        self.0 & Self::IDNF != 0
    }
}

/// Device register bits (`ATA_LBA`, `ATA_DEV1`, `ATA_DEVICE_OBS`).
pub mod device {
    /// LBA addressing selected (`ATA_LBA`).
    pub const LBA: u8 = 1 << 6;
    /// FUA bit in the device register of NCQ commands (`ata_build_rw_tf()`:
    /// `tf->device |= 1 << 7` when `ATA_TFLAG_FUA`).
    pub const FUA: u8 = 1 << 7;
    /// Obsolete bits ATA-7 set in the device register (`ATA_DEVICE_OBS`).
    pub const OBS: u8 = (1 << 7) | (1 << 5);
}

/// Device control register bits (`ATA_SRST`, `ATA_NIEN`, `ATA_HOB`).
pub mod control {
    /// Software reset (`ATA_SRST`).
    pub const SRST: u8 = 1 << 2;
    /// Interrupt disable (`ATA_NIEN`).
    pub const NIEN: u8 = 1 << 1;
    /// High Order Byte select (`ATA_HOB`), obsolete on SATA.
    pub const HOB: u8 = 1 << 7;
}

/// Linux `ATA_MAX_SECTORS`: largest LBA28 transfer (count 0 means 256).
pub const MAX_SECTORS_LBA28: u32 = 256;
/// Linux `ATA_MAX_SECTORS_LBA48`: 65535, "avoid count to be 0000h".
pub const MAX_SECTORS_LBA48: u32 = 65535;

/// Linux `lba_28_ok()`: `block + n_block < 2^28 - 1` and `n_block <= 256`.
#[must_use]
#[inline]
pub const fn lba28_ok(block: u64, n_block: u32) -> bool {
    n_block <= MAX_SECTORS_LBA28 && block + (n_block as u64) < (1 << 28) - 1
}

/// Linux `lba_48_ok()`: `block + n_block - 1 < 2^48` and `n_block <= 65535`.
#[must_use]
#[inline]
pub const fn lba48_ok(block: u64, n_block: u32) -> bool {
    n_block >= 1 && n_block <= MAX_SECTORS_LBA48 && block + n_block as u64 - 1 < (1 << 48)
}

/// The ATA task file (Linux `struct ata_taskfile`).
///
/// For a command, `command`/`feature` are what they say. For a result
/// (decoded from a D2H FIS or the NCQ error log) the same two bytes are
/// the status and error registers; read them through [`status`](Self::status)
/// and [`error`](Self::error), as Linux does through its union.
///
/// `lba48` corresponds to `ATA_TFLAG_LBA48`: whether the `hob_*` fields
/// are meaningful. The FIS encoder always transmits them (so does
/// `ata_tf_to_fis()`); the flag only drives the LBA/count decoders.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Taskfile {
    /// Command register (`ATA_CMD_*`); the status register in a result.
    pub command: u8,
    /// Features register; the error register in a result.
    pub feature: u8,
    /// Features register, high byte (LBA48 commands).
    pub hob_feature: u8,
    /// Sector count, low byte.
    pub nsect: u8,
    /// Sector count, high byte.
    pub hob_nsect: u8,
    /// LBA bits 7:0.
    pub lbal: u8,
    /// LBA bits 15:8.
    pub lbam: u8,
    /// LBA bits 23:16.
    pub lbah: u8,
    /// LBA bits 31:24.
    pub hob_lbal: u8,
    /// LBA bits 39:32.
    pub hob_lbam: u8,
    /// LBA bits 47:40.
    pub hob_lbah: u8,
    /// Device register.
    pub device: u8,
    /// Device control register (`control::SRST` for a software reset).
    pub ctl: u8,
    /// Auxiliary field (SATA 3.1 / ACS-3), used by NCQ SEND/RECEIVE.
    pub auxiliary: u32,
    /// `ATA_TFLAG_LBA48`: the HOB fields hold the upper LBA/count bytes.
    pub lba48: bool,
}

impl Taskfile {
    /// An all-zero task file with `device` set as Linux `ata_tf_init()`
    /// does for device 0 (`ATA_DEVICE_OBS`).
    #[must_use]
    pub const fn new(command: u8) -> Self {
        Self {
            command,
            device: device::OBS,
            ..Self::ZERO
        }
    }

    /// Every field zero.
    pub const ZERO: Self = Self {
        command: 0,
        feature: 0,
        hob_feature: 0,
        nsect: 0,
        hob_nsect: 0,
        lbal: 0,
        lbam: 0,
        lbah: 0,
        hob_lbal: 0,
        hob_lbam: 0,
        hob_lbah: 0,
        device: 0,
        ctl: 0,
        auxiliary: 0,
        lba48: false,
    };

    /// Status register of a result task file.
    #[inline(always)]
    #[must_use]
    pub const fn status(&self) -> Status {
        Status(self.command)
    }
    /// Error register of a result task file.
    #[inline(always)]
    #[must_use]
    pub const fn error(&self) -> AtaError {
        AtaError(self.feature)
    }

    /// Set a 28-bit LBA (low 24 bits in `lbal..lbah`, bits 27:24 in the
    /// device register, `ATA_LBA` set) and an LBA28 count (256 encodes as
    /// 0). `ata_build_rw_tf()`, LBA28 branch. The caller checks
    /// [`lba28_ok`].
    #[inline]
    #[must_use]
    pub const fn with_lba28(mut self, block: u64, n_block: u32) -> Self {
        self.lba48 = false;
        self.lbal = block as u8;
        self.lbam = (block >> 8) as u8;
        self.lbah = (block >> 16) as u8;
        self.device = (self.device & 0xf0) | ((block >> 24) as u8 & 0xf) | device::LBA;
        self.nsect = n_block as u8;
        self.hob_nsect = 0;
        self.hob_lbal = 0;
        self.hob_lbam = 0;
        self.hob_lbah = 0;
        self
    }

    /// Set a 48-bit LBA and a 16-bit count across the current and HOB
    /// fields, `ATA_LBA` set. `ata_build_rw_tf()`, LBA48 branch. The
    /// caller checks [`lba48_ok`].
    #[inline]
    #[must_use]
    pub const fn with_lba48(mut self, block: u64, n_block: u32) -> Self {
        self.lba48 = true;
        self.lbal = block as u8;
        self.lbam = (block >> 8) as u8;
        self.lbah = (block >> 16) as u8;
        self.hob_lbal = (block >> 24) as u8;
        self.hob_lbam = (block >> 32) as u8;
        self.hob_lbah = (block >> 40) as u8;
        self.nsect = n_block as u8;
        self.hob_nsect = (n_block >> 8) as u8;
        self.device = (self.device & 0xf0) | device::LBA;
        self
    }

    /// NCQ layout (`ata_build_rw_tf()`, NCQ branch): the sector count
    /// moves to the feature registers, the tag goes to `nsect` bits 7:3
    /// (`ATA_CMD_FPDMA_*`: "NCQ tag"), and the LBA is always 48-bit.
    #[inline]
    #[must_use]
    pub const fn with_ncq(mut self, tag: u8, block: u64, n_block: u32) -> Self {
        self = self.with_lba48(block, n_block);
        self.feature = n_block as u8;
        self.hob_feature = (n_block >> 8) as u8;
        self.nsect = (tag & 0x1f) << 3;
        self.hob_nsect = 0;
        // `tf->device = ATA_LBA` (not `|=`): the obsolete bits go.
        self.device = device::LBA;
        self
    }

    /// Replace the NCQ tag in `nsect` bits 7:3, keeping the rest.
    #[inline(always)]
    #[must_use]
    pub const fn with_ncq_tag(mut self, tag: u8) -> Self {
        self.nsect = (self.nsect & 0x07) | ((tag & 0x1f) << 3);
        self
    }

    /// The NCQ tag in `nsect` bits 7:3.
    #[inline(always)]
    #[must_use]
    pub const fn ncq_tag(&self) -> u8 {
        self.nsect >> 3
    }

    /// Set NCQ priority bits in `hob_nsect` bits 7:6 (`ATA_SHIFT_PRIO`,
    /// `ATA_PRIO_HIGH`; ACS-3 PRIO field).
    #[inline(always)]
    #[must_use]
    pub const fn with_ncq_prio(mut self, prio: NcqPrio) -> Self {
        self.hob_nsect = (self.hob_nsect & 0x3f) | ((prio as u8) << 6);
        self
    }

    /// Set the FUA bit of an NCQ command (device register bit 7).
    #[inline(always)]
    #[must_use]
    pub const fn with_fua(mut self, fua: bool) -> Self {
        if fua {
            self.device |= device::FUA;
        } else {
            self.device &= !device::FUA;
        }
        self
    }

    /// The LBA this task file addresses: 48-bit if `lba48`, else the
    /// 28-bit form (device register bits 3:0 are bits 27:24).
    #[inline]
    #[must_use]
    pub const fn lba(&self) -> u64 {
        let low = self.lbal as u64 | (self.lbam as u64) << 8 | (self.lbah as u64) << 16;
        if self.lba48 {
            low | (self.hob_lbal as u64) << 24
                | (self.hob_lbam as u64) << 32
                | (self.hob_lbah as u64) << 40
        } else {
            low | ((self.device & 0xf) as u64) << 24
        }
    }

    /// The sector count of a non-NCQ command: 16-bit for LBA48, else the
    /// LBA28 rule that 0 means 256.
    #[inline]
    #[must_use]
    pub const fn count(&self) -> u32 {
        if self.lba48 {
            self.nsect as u32 | (self.hob_nsect as u32) << 8
        } else if self.nsect == 0 {
            256
        } else {
            self.nsect as u32
        }
    }

    /// The sector count of an NCQ command (features registers).
    #[inline]
    #[must_use]
    pub const fn ncq_count(&self) -> u32 {
        self.feature as u32 | (self.hob_feature as u32) << 8
    }
}

/// NCQ priority (ACS-3 PRIO field; Linux `ATA_PRIO_HIGH = 2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum NcqPrio {
    /// No priority information.
    None = 0,
    /// High priority (`ATA_PRIO_HIGH`), what Linux uses for
    /// `IOPRIO_CLASS_RT` when NCQ priority is enabled.
    High = 2,
}

/// What the device signature says is attached (Linux `ATA_DEV_*`,
/// `ata_dev_classify()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeviceClass {
    /// ATA disk (`ATA_DEV_ATA`): LBAm/LBAh = 0x00/0x00.
    Ata,
    /// ATAPI packet device (`ATA_DEV_ATAPI`): 0x14/0xeb.
    Atapi,
    /// SATA port multiplier (`ATA_DEV_PMP`): 0x69/0x96.
    PortMultiplier,
    /// Enclosure management bridge (`ATA_DEV_SEMB`): 0x3c/0xc3.
    Semb,
    /// Zoned ATA device (`ATA_DEV_ZAC`): 0xcd/0xab.
    Zac,
    /// No recognised signature (`ATA_DEV_UNKNOWN`).
    Unknown,
    /// No device on the link (`ATA_DEV_NONE`).
    None,
}

impl DeviceClass {
    /// Classify from the signature register (`ahci_dev_classify()` →
    /// `ata_dev_classify()`): PxSIG holds `lbah:lbam:lbal:nsect` of the
    /// first D2H FIS, and only LBAm/LBAh are compared ("Apple's open source
    /// Darwin code hints that some devices only put a proper signature into
    /// the LBA mid/high registers").
    #[must_use]
    pub const fn from_signature(sig: u32) -> Self {
        let lbam = (sig >> 16) as u8;
        let lbah = (sig >> 24) as u8;
        match (lbam, lbah) {
            (0x00, 0x00) => Self::Ata,
            (0x14, 0xeb) => Self::Atapi,
            (0x69, 0x96) => Self::PortMultiplier,
            (0x3c, 0xc3) => Self::Semb,
            (0xcd, 0xab) => Self::Zac,
            _ => Self::Unknown,
        }
    }

    /// The canonical signature a device of this class presents (what the
    /// model puts in PxSIG); `None` for `Unknown`/`None`.
    #[must_use]
    pub const fn signature(self) -> Option<u32> {
        match self {
            Self::Ata => Some(0x0000_0101),
            Self::Atapi => Some(0xeb14_0101),
            Self::PortMultiplier => Some(0x9669_0101),
            Self::Semb => Some(0xc33c_0101),
            Self::Zac => Some(0xabcd_0101),
            Self::Unknown | Self::None => None,
        }
    }

    /// Linux `ata_class_enabled()`: a class the driver can talk to.
    #[must_use]
    pub const fn is_enabled(self) -> bool {
        matches!(
            self,
            Self::Ata | Self::Atapi | Self::PortMultiplier | Self::Semb | Self::Zac
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn status_predicates() {
        assert!(Status(0x50).is_ok());
        assert!(!Status(0x51).is_ok());
        assert!(Status(0x51).is_error());
        assert!(Status(0x70).is_error()); // DF
        assert!(Status(0x58).is_hsm_violation());
        assert!(!Status(0x50).is_hsm_violation());
        assert_eq!(Status(0x80).check_ready(), Ready::Busy);
        assert_eq!(Status(0xff).check_ready(), Ready::NoDevice);
        assert_eq!(Status(0x50).check_ready(), Ready::Ready);
        assert!(!Status(0x7f).is_busy());
        assert!(AtaError(0x04).is_aborted());
        assert!(AtaError(0x84).is_interface_crc());
        assert!(AtaError(0x40).is_media());
        assert!(AtaError(0x10).is_invalid_address());
    }

    #[test]
    fn signatures() {
        assert_eq!(DeviceClass::from_signature(0x0000_0101), DeviceClass::Ata);
        assert_eq!(DeviceClass::from_signature(0xeb14_0101), DeviceClass::Atapi);
        assert_eq!(
            DeviceClass::from_signature(0x9669_0101),
            DeviceClass::PortMultiplier
        );
        assert_eq!(DeviceClass::from_signature(0xc33c_0101), DeviceClass::Semb);
        assert_eq!(DeviceClass::from_signature(0xabcd_0101), DeviceClass::Zac);
        assert_eq!(
            DeviceClass::from_signature(0xffff_ffff),
            DeviceClass::Unknown
        );
        for c in [
            DeviceClass::Ata,
            DeviceClass::Atapi,
            DeviceClass::PortMultiplier,
            DeviceClass::Semb,
            DeviceClass::Zac,
        ] {
            assert_eq!(DeviceClass::from_signature(c.signature().unwrap()), c);
            assert!(c.is_enabled());
        }
        assert!(!DeviceClass::None.is_enabled());
    }

    #[test]
    fn linux_ncq_layout() {
        // ata_build_rw_tf(): nsect = tag << 3, feature = n_block, hob_feature = n_block >> 8
        let tf = Taskfile::new(0x60).with_ncq(5, 0x0001_0203_0405, 0x1234);
        assert_eq!(tf.nsect, 5 << 3);
        assert_eq!(tf.feature, 0x34);
        assert_eq!(tf.hob_feature, 0x12);
        assert_eq!(tf.lbal, 0x05);
        assert_eq!(tf.lbam, 0x04);
        assert_eq!(tf.lbah, 0x03);
        assert_eq!(tf.hob_lbal, 0x02);
        assert_eq!(tf.hob_lbam, 0x01);
        assert_eq!(tf.hob_lbah, 0x00);
        assert_eq!(tf.device, device::LBA);
        assert_eq!(tf.ncq_tag(), 5);
        assert_eq!(tf.ncq_count(), 0x1234);
        assert_eq!(tf.lba(), 0x0001_0203_0405);
        let tf = tf.with_fua(true).with_ncq_prio(NcqPrio::High);
        assert_eq!(tf.device, device::LBA | device::FUA);
        assert_eq!(tf.hob_nsect, 2 << 6);
        assert_eq!(tf.with_ncq_tag(31).ncq_tag(), 31);
    }

    #[test]
    fn lba28_count_zero_is_256() {
        let tf = Taskfile::new(0xc8).with_lba28(0x0abc_def0 & 0x0fff_ffff, 256);
        assert_eq!(tf.nsect, 0);
        assert_eq!(tf.count(), 256);
        assert_eq!(tf.lba(), 0x0abc_def0);
        assert_eq!(tf.device & 0xf, 0xa);
        assert!(tf.device & device::LBA != 0);
        assert!(lba28_ok(0, 256));
        assert!(!lba28_ok(0, 257));
        assert!(!lba28_ok((1 << 28) - 2, 1));
        assert!(lba48_ok((1 << 48) - 1, 1));
        assert!(!lba48_ok((1 << 48) - 1, 2));
        assert!(!lba48_ok(0, 0));
        assert!(!lba48_ok(0, 65536));
    }

    proptest! {
        #[test]
        fn lba48_roundtrip(block in 0u64..(1 << 48), n in 1u32..=65535, dev_hi in 0u8..16) {
            let tf = Taskfile { device: dev_hi << 4, ..Taskfile::ZERO }.with_lba48(block, n);
            prop_assert_eq!(tf.lba(), block);
            prop_assert_eq!(tf.count(), n);
            prop_assert_eq!(tf.device & 0xf0, (dev_hi << 4) | device::LBA);
        }

        #[test]
        fn lba28_roundtrip(block in 0u64..(1 << 28), n in 1u32..=256) {
            let tf = Taskfile::ZERO.with_lba28(block, n);
            prop_assert_eq!(tf.lba(), block);
            prop_assert_eq!(tf.count(), n);
        }

        #[test]
        fn ncq_roundtrip(block in 0u64..(1 << 48), n in 1u32..=65535, tag in 0u8..32) {
            let tf = Taskfile::ZERO.with_ncq(tag, block, n);
            prop_assert_eq!(tf.lba(), block);
            prop_assert_eq!(tf.ncq_count(), n);
            prop_assert_eq!(tf.ncq_tag(), tag);
        }
    }
}
