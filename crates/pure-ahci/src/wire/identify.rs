//! IDENTIFY DEVICE data (ACS-3 §7.12.7; Linux `include/linux/ata.h`
//! `ATA_ID_*` word offsets and the `ata_id_*()` helpers).
//!
//! The block is 256 little-endian 16-bit words. The accessors here read
//! words one at a time from any [`ByteSource`], so the driver can extract
//! the few dozen fields it needs from the DMA buffer the device filled
//! without copying it, and a test can run the same code over a byte array.
//! [`DeviceIdentity`] is the extracted result: what `ata_dev_configure()`
//! keeps in `struct ata_device`.
//!
//! Strings (model, serial, firmware) are stored with each word's bytes
//! swapped (the high byte is the first character: `ata_id_string()`), so
//! [`Identify::string`] swaps them back.

use pure_hw::ByteSource;

use super::taskfile::DeviceClass;

/// Size of the IDENTIFY DEVICE block in bytes.
pub const IDENTIFY_SIZE: usize = 512;
/// Number of 16-bit words.
pub const IDENTIFY_WORDS: usize = 256;

/// Word offsets (`ATA_ID_*`).
pub mod word {
    #![allow(missing_docs)]
    pub const CONFIG: usize = 0;
    pub const CYLS: usize = 1;
    pub const HEADS: usize = 3;
    pub const SECTORS: usize = 6;
    pub const SERNO: usize = 10;
    pub const FW_REV: usize = 23;
    pub const PROD: usize = 27;
    pub const MAX_MULTSECT: usize = 47;
    pub const DWORD_IO: usize = 48;
    pub const TRUSTED: usize = 48;
    pub const CAPABILITY: usize = 49;
    pub const FIELD_VALID: usize = 53;
    pub const CUR_CYLS: usize = 54;
    pub const CUR_HEADS: usize = 55;
    pub const CUR_SECTORS: usize = 56;
    pub const MULTSECT: usize = 59;
    pub const LBA_CAPACITY: usize = 60;
    pub const MWDMA_MODES: usize = 63;
    pub const PIO_MODES: usize = 64;
    pub const ADDITIONAL_SUPP: usize = 69;
    pub const QUEUE_DEPTH: usize = 75;
    pub const SATA_CAPABILITY: usize = 76;
    pub const SATA_CAPABILITY_2: usize = 77;
    pub const FEATURE_SUPP: usize = 78;
    pub const FEATURE_ENABLED: usize = 79;
    pub const MAJOR_VER: usize = 80;
    pub const MINOR_VER: usize = 81;
    pub const COMMAND_SET_1: usize = 82;
    pub const COMMAND_SET_2: usize = 83;
    pub const CFSSE: usize = 84;
    pub const CFS_ENABLE_1: usize = 85;
    pub const CFS_ENABLE_2: usize = 86;
    pub const CSF_DEFAULT: usize = 87;
    pub const UDMA_MODES: usize = 88;
    pub const HW_CONFIG: usize = 93;
    pub const LBA_CAPACITY_2: usize = 100;
    pub const MAX_PAGES_PER_DSM: usize = 105;
    pub const SECTOR_SIZE: usize = 106;
    pub const WWN: usize = 108;
    pub const LOGICAL_SECTOR_SIZE: usize = 117;
    pub const COMMAND_SET_3: usize = 119;
    pub const COMMAND_SET_4: usize = 120;
    pub const DLF: usize = 128;
    pub const FORM_FACTOR: usize = 168;
    pub const DATA_SET_MGMT: usize = 169;
    pub const SCT_CMD_XPORT: usize = 206;
    pub const ALIGNMENT: usize = 209;
    pub const ROT_SPEED: usize = 217;
    pub const INTEGRITY: usize = 255;
}

/// String field lengths in bytes (`ATA_ID_*_LEN`).
pub const SERNO_LEN: usize = 20;
/// Firmware revision length.
pub const FW_REV_LEN: usize = 8;
/// Model number length.
pub const PROD_LEN: usize = 40;

/// A view of an IDENTIFY DEVICE block.
#[derive(Debug, Clone, Copy)]
pub struct Identify<B>(pub B);

impl<B: ByteSource> Identify<B> {
    /// Word `n`.
    #[inline]
    #[must_use]
    pub fn word(&self, n: usize) -> u16 {
        self.0.u16_at(n * 2)
    }
    /// Words `n`, `n+1` as a little-endian u32 (`ata_id_u32()`).
    #[inline]
    #[must_use]
    pub fn u32(&self, n: usize) -> u32 {
        u32::from(self.word(n)) | u32::from(self.word(n + 1)) << 16
    }
    /// Words `n..n+4` as a little-endian u64 (`ata_id_u64()`).
    #[inline]
    #[must_use]
    pub fn u64(&self, n: usize) -> u64 {
        u64::from(self.u32(n)) | u64::from(self.u32(n + 2)) << 32
    }

    /// An ATA string of `N` bytes starting at word `n`, with the per-word
    /// byte swap undone (`ata_id_string()`). Not trimmed.
    #[must_use]
    pub fn string<const N: usize>(&self, n: usize) -> [u8; N] {
        let mut out = [0u8; N];
        let mut i = 0;
        while i + 1 < N {
            let w = self.word(n + i / 2);
            out[i] = (w >> 8) as u8;
            out[i + 1] = w as u8;
            i += 2;
        }
        out
    }
    /// Model number (word 27, 40 bytes, `ATA_ID_PROD`).
    #[must_use]
    pub fn model(&self) -> [u8; PROD_LEN] {
        self.string(word::PROD)
    }
    /// Serial number (word 10, 20 bytes, `ATA_ID_SERNO`).
    #[must_use]
    pub fn serial(&self) -> [u8; SERNO_LEN] {
        self.string(word::SERNO)
    }
    /// Firmware revision (word 23, 8 bytes, `ATA_ID_FW_REV`).
    #[must_use]
    pub fn firmware(&self) -> [u8; FW_REV_LEN] {
        self.string(word::FW_REV)
    }

    /// `ata_id_is_ata()`: word 0 bit 15 clear.
    #[must_use]
    pub fn is_ata(&self) -> bool {
        self.word(word::CONFIG) & (1 << 15) == 0
    }
    /// `ata_id_is_cfa()`: CompactFlash signatures or the CFA feature set bit.
    #[must_use]
    pub fn is_cfa(&self) -> bool {
        let w0 = self.word(word::CONFIG);
        w0 == 0x848a || w0 == 0x844a || (self.word(word::COMMAND_SET_2) & 0xc004) == 0x4004
    }
    /// Word 2 "incomplete response" markers Linux checks for PUIS drives
    /// (`id[2] == 0x37c8 || id[2] == 0x738c`).
    #[must_use]
    pub fn needs_spinup(&self) -> bool {
        matches!(self.word(2), 0x37c8 | 0x738c)
    }
    /// `ata_id_has_lba()`: word 49 bit 9.
    #[must_use]
    pub fn has_lba(&self) -> bool {
        self.word(word::CAPABILITY) & (1 << 9) != 0
    }
    /// `ata_id_has_dma()`: word 49 bit 8.
    #[must_use]
    pub fn has_dma(&self) -> bool {
        self.word(word::CAPABILITY) & (1 << 8) != 0
    }
    /// `ata_id_has_iordy()`: word 49 bit 11.
    #[must_use]
    pub fn has_iordy(&self) -> bool {
        self.word(word::CAPABILITY) & (1 << 11) != 0
    }
    /// Is word 83 valid (`(id[83] & 0xC000) == 0x4000`)?
    fn w83_valid(&self) -> bool {
        self.word(word::COMMAND_SET_2) & 0xc000 == 0x4000
    }
    /// Is word 87 valid (`(id[87] & 0xC000) == 0x4000`)?
    fn w87_valid(&self) -> bool {
        self.word(word::CSF_DEFAULT) & 0xc000 == 0x4000
    }
    /// `ata_id_has_lba48()`: word 83 valid, bit 10, and a non-zero LBA48
    /// capacity.
    #[must_use]
    pub fn has_lba48(&self) -> bool {
        self.w83_valid()
            && self.u64(word::LBA_CAPACITY_2) != 0
            && self.word(word::COMMAND_SET_2) & (1 << 10) != 0
    }
    /// `ata_id_has_flush()`: word 83 bit 12.
    #[must_use]
    pub fn has_flush(&self) -> bool {
        self.w83_valid() && self.word(word::COMMAND_SET_2) & (1 << 12) != 0
    }
    /// `ata_id_has_flush_ext()`: word 83 bit 13.
    #[must_use]
    pub fn has_flush_ext(&self) -> bool {
        self.w83_valid() && self.word(word::COMMAND_SET_2) & (1 << 13) != 0
    }
    /// `ata_id_has_wcache()`: word 82 bit 5 (word 83 valid).
    #[must_use]
    pub fn has_wcache(&self) -> bool {
        self.w83_valid() && self.word(word::COMMAND_SET_1) & (1 << 5) != 0
    }
    /// `ata_id_wcache_enabled()`: word 85 bit 5 (word 87 valid).
    #[must_use]
    pub fn wcache_enabled(&self) -> bool {
        self.w87_valid() && self.word(word::CFS_ENABLE_1) & (1 << 5) != 0
    }
    /// `ata_id_has_fua()`: word 84 valid and bit 6.
    #[must_use]
    pub fn has_fua(&self) -> bool {
        let w = self.word(word::CFSSE);
        (w & 0xc000) == 0x4000 && w & (1 << 6) != 0
    }
    /// `ata_id_has_ncq()`: word 76 bit 8.
    #[must_use]
    pub fn has_ncq(&self) -> bool {
        self.word(word::SATA_CAPABILITY) & (1 << 8) != 0
    }
    /// `ata_id_queue_depth()`: word 75 bits 4:0, plus one.
    #[must_use]
    pub fn queue_depth(&self) -> u8 {
        (self.word(word::QUEUE_DEPTH) & 0x1f) as u8 + 1
    }
    /// Is word 76 meaningful (not 0 or 0xffff)?
    fn sata_cap_valid(&self) -> bool {
        !matches!(self.word(word::SATA_CAPABILITY), 0 | 0xffff)
    }
    /// `ata_id_has_fpdma_aa()`: word 78 bit 2.
    #[must_use]
    pub fn has_fpdma_aa(&self) -> bool {
        self.sata_cap_valid() && self.word(word::FEATURE_SUPP) & (1 << 2) != 0
    }
    /// `ata_id_has_dipm()`: word 78 bit 3.
    #[must_use]
    pub fn has_dipm(&self) -> bool {
        self.sata_cap_valid() && self.word(word::FEATURE_SUPP) & (1 << 3) != 0
    }
    /// `ata_id_has_atapi_AN()`: word 78 bit 5.
    #[must_use]
    pub fn has_atapi_an(&self) -> bool {
        self.sata_cap_valid() && self.word(word::FEATURE_SUPP) & (1 << 5) != 0
    }
    /// `ata_id_has_devslp()`: word 78 bit 8.
    #[must_use]
    pub fn has_devslp(&self) -> bool {
        self.sata_cap_valid() && self.word(word::FEATURE_SUPP) & (1 << 8) != 0
    }
    /// `ata_id_has_hipm()`: word 76 bit 9.
    #[must_use]
    pub fn has_hipm(&self) -> bool {
        self.sata_cap_valid() && self.word(word::SATA_CAPABILITY) & (1 << 9) != 0
    }
    /// `ata_id_has_ncq_prio()`: word 76 bit 12.
    #[must_use]
    pub fn has_ncq_prio(&self) -> bool {
        self.word(word::SATA_CAPABILITY) & (1 << 12) != 0
    }
    /// `ata_id_has_ncq_send_and_recv()`: word 77 bit 6.
    #[must_use]
    pub fn has_ncq_send_recv(&self) -> bool {
        self.word(word::SATA_CAPABILITY_2) & (1 << 6) != 0
    }
    /// `ata_id_has_ncq_non_data()`: word 77 bit 5.
    #[must_use]
    pub fn has_ncq_non_data(&self) -> bool {
        self.word(word::SATA_CAPABILITY_2) & (1 << 5) != 0
    }
    /// `ata_id_has_ncq_autosense()`: word 78 bit 7.
    #[must_use]
    pub fn has_ncq_autosense(&self) -> bool {
        self.sata_cap_valid() && self.word(word::FEATURE_SUPP) & (1 << 7) != 0
    }
    /// SATA signalling generations the device supports, from word 76 bits
    /// 3:1 (Gen1, Gen2, Gen3): the highest, 0 if none advertised.
    #[must_use]
    pub fn sata_gen(&self) -> u8 {
        if !self.sata_cap_valid() {
            return 0;
        }
        let w = self.word(word::SATA_CAPABILITY);
        // Bits 3:1 are Gen3, Gen2, Gen1; the highest set bit wins.
        let gens = (w >> 1) & 0x7;
        (16 - gens.leading_zeros()) as u8
    }
    /// `ata_id_major_version()`: the highest bit set in word 80, 0 if
    /// unknown.
    #[must_use]
    pub fn major_version(&self) -> u8 {
        let w = self.word(word::MAJOR_VER);
        if w == 0xffff {
            return 0;
        }
        let mut v = 14;
        while v >= 1 {
            if w & (1 << v) != 0 {
                return v;
            }
            v -= 1;
        }
        0
    }
    /// `ata_id_is_sata()`: word 93 zero and ATA-5 or later.
    #[must_use]
    pub fn is_sata(&self) -> bool {
        self.word(word::HW_CONFIG) == 0 && self.word(word::MAJOR_VER).cast_signed() >= 0x0020
    }
    /// `ata_id_has_read_log_dma_ext()`.
    #[must_use]
    pub fn has_read_log_dma_ext(&self) -> bool {
        if self.word(word::CFS_ENABLE_2) & (1 << 15) == 0 {
            return false;
        }
        (self.word(word::COMMAND_SET_3) & 0xc008) == 0x4008
            || (self.word(word::COMMAND_SET_4) & 0xc008) == 0x4008
    }
    /// `ata_id_has_sense_reporting()`.
    #[must_use]
    pub fn has_sense_reporting(&self) -> bool {
        if self.word(word::CFS_ENABLE_2) & (1 << 15) == 0 {
            return false;
        }
        let w = self.word(word::COMMAND_SET_3);
        (w & 0xc000) == 0x4000 && w & (1 << 6) != 0
    }
    /// `ata_id_has_trim()`: ATA-7 or later and word 169 bit 0.
    #[must_use]
    pub fn has_trim(&self) -> bool {
        self.major_version() >= 7 && self.word(word::DATA_SET_MGMT) & 1 != 0
    }
    /// `ata_id_dsm_max_pages()`: word 105, 0 means no stated limit.
    #[must_use]
    pub fn dsm_max_pages(&self) -> u16 {
        self.word(word::MAX_PAGES_PER_DSM)
    }
    /// `ata_id_has_zero_after_trim()`: TRIM plus DRAT and RZAT (word 69
    /// bits 14 and 5).
    #[must_use]
    pub fn has_zero_after_trim(&self) -> bool {
        self.has_trim() && (self.word(word::ADDITIONAL_SUPP) & 0x4020) == 0x4020
    }
    /// `ata_id_is_ssd()`: word 217 == 1.
    #[must_use]
    pub fn is_ssd(&self) -> bool {
        self.word(word::ROT_SPEED) == 1
    }
    /// `ata_id_is_locked()`: word 128 bits 2:0 all set.
    #[must_use]
    pub fn is_locked(&self) -> bool {
        self.word(word::DLF) & 0x7 == 0x7
    }
    /// `ata_id_has_wwn()`: word 87 bits 14 and 8.
    #[must_use]
    pub fn has_wwn(&self) -> bool {
        (self.word(word::CSF_DEFAULT) & 0xc100) == 0x4100
    }
    /// World Wide Name (words 108..111), if present.
    #[must_use]
    pub fn wwn(&self) -> Option<u64> {
        self.has_wwn().then(|| {
            u64::from(self.word(word::WWN)) << 48
                | u64::from(self.word(word::WWN + 1)) << 32
                | u64::from(self.word(word::WWN + 2)) << 16
                | u64::from(self.word(word::WWN + 3))
        })
    }
    /// `ata_id_logical_sector_size()`: words 117-118 in 16-bit units when
    /// word 106 bit 12 says so, else 512.
    #[must_use]
    pub fn logical_sector_size(&self) -> u32 {
        if (self.word(word::SECTOR_SIZE) & 0xd000) == 0x5000 {
            self.u32(word::LOGICAL_SECTOR_SIZE) * 2
        } else {
            512
        }
    }
    /// `ata_id_log2_per_physical_sector()`: word 106 bits 3:0 when bit 13
    /// says so, else 0.
    #[must_use]
    pub fn log2_per_physical_sector(&self) -> u8 {
        if (self.word(word::SECTOR_SIZE) & 0xe000) == 0x6000 {
            (self.word(word::SECTOR_SIZE) & 0xf) as u8
        } else {
            0
        }
    }
    /// `ata_id_logical_sector_offset()`: alignment of logical sector 0
    /// within a physical sector (word 209).
    #[must_use]
    pub fn logical_sector_offset(&self, log2_per_phys: u8) -> u16 {
        let w = self.word(word::ALIGNMENT);
        if log2_per_phys > 1 && (w & 0xc000) == 0x4000 {
            let first = w & 0x3fff;
            if first > 0 {
                return (1 << log2_per_phys) - first;
            }
        }
        0
    }
    /// `ata_id_current_chs_valid()`.
    #[must_use]
    pub fn current_chs_valid(&self) -> bool {
        self.word(word::FIELD_VALID) & 1 != 0
            && self.word(word::CUR_CYLS) != 0
            && self.word(word::CUR_HEADS) != 0
            && self.word(word::CUR_HEADS) <= 16
            && self.word(word::CUR_SECTORS) != 0
    }
    /// `ata_id_n_sectors()`: LBA48 capacity, else LBA28 capacity, else
    /// CHS geometry.
    #[must_use]
    pub fn sectors(&self) -> u64 {
        if self.has_lba() {
            if self.has_lba48() {
                return self.u64(word::LBA_CAPACITY_2);
            }
            return u64::from(self.u32(word::LBA_CAPACITY));
        }
        if self.current_chs_valid() {
            return u64::from(self.word(word::CUR_CYLS))
                * u64::from(self.word(word::CUR_HEADS))
                * u64::from(self.word(word::CUR_SECTORS));
        }
        u64::from(self.word(word::CYLS))
            * u64::from(self.word(word::HEADS))
            * u64::from(self.word(word::SECTORS))
    }
    /// Highest UDMA mode supported (word 88 bits 6:0), `None` if none.
    #[must_use]
    pub fn max_udma_mode(&self) -> Option<u8> {
        let w = self.word(word::UDMA_MODES) & 0x7f;
        (w != 0).then(|| 15 - w.leading_zeros() as u8)
    }
    /// `atapi_cdb_len()`: 12 or 16 from word 0 bits 1:0, or `None`.
    #[must_use]
    pub fn atapi_cdb_len(&self) -> Option<u8> {
        match self.word(word::CONFIG) & 0x3 {
            0 => Some(12),
            1 => Some(16),
            _ => None,
        }
    }

    /// Extract everything the driver keeps.
    #[must_use]
    pub fn identity(&self, class: DeviceClass) -> DeviceIdentity {
        let log2_pps = self.log2_per_physical_sector();
        DeviceIdentity {
            class,
            model: self.model(),
            serial: self.serial(),
            firmware: self.firmware(),
            sectors: self.sectors(),
            logical_sector_size: self.logical_sector_size(),
            log2_per_physical_sector: log2_pps,
            logical_sector_offset: self.logical_sector_offset(log2_pps),
            major_version: self.major_version(),
            lba: self.has_lba(),
            lba48: self.has_lba48(),
            ncq: self.has_ncq(),
            queue_depth: self.queue_depth(),
            fpdma_aa: self.has_fpdma_aa(),
            ncq_prio: self.has_ncq_prio(),
            ncq_send_recv: self.has_ncq_send_recv(),
            ncq_non_data: self.has_ncq_non_data(),
            ncq_autosense: self.has_ncq_autosense(),
            fua: self.has_fua(),
            flush: self.has_flush(),
            flush_ext: self.has_flush_ext(),
            wcache: self.has_wcache(),
            wcache_enabled: self.wcache_enabled(),
            trim: self.has_trim(),
            dsm_max_pages: self.dsm_max_pages(),
            zero_after_trim: self.has_zero_after_trim(),
            dipm: self.has_dipm(),
            hipm: self.has_hipm(),
            devslp: self.has_devslp(),
            read_log_dma_ext: self.has_read_log_dma_ext(),
            sense_reporting: self.has_sense_reporting(),
            sata_gen: self.sata_gen(),
            is_sata: self.is_sata(),
            ssd: self.is_ssd(),
            locked: self.is_locked(),
            wwn: self.wwn(),
            max_udma_mode: self.max_udma_mode(),
        }
    }
}

/// Trim ATA string padding (spaces and NULs) from both ends.
#[must_use]
pub fn trim_ascii(s: &[u8]) -> &[u8] {
    let is_pad = |b: &u8| *b == b' ' || *b == 0;
    let start = s.iter().position(|b| !is_pad(b)).unwrap_or(s.len());
    let end = s.iter().rposition(|b| !is_pad(b)).map_or(start, |e| e + 1);
    &s[start..end]
}

/// What `ata_dev_configure()` learns from IDENTIFY DEVICE.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeviceIdentity {
    /// Class from the signature.
    pub class: DeviceClass,
    /// Model number, byte-swapped, space padded.
    pub model: [u8; PROD_LEN],
    /// Serial number.
    pub serial: [u8; SERNO_LEN],
    /// Firmware revision.
    pub firmware: [u8; FW_REV_LEN],
    /// Addressable sectors (`dev->n_sectors`).
    pub sectors: u64,
    /// Logical sector size in bytes.
    pub logical_sector_size: u32,
    /// log2 of logical sectors per physical sector.
    pub log2_per_physical_sector: u8,
    /// Alignment offset of logical sector 0 within a physical sector.
    pub logical_sector_offset: u16,
    /// ATA major version (0 if unknown).
    pub major_version: u8,
    /// LBA supported (`ATA_DFLAG_LBA`).
    pub lba: bool,
    /// LBA48 supported (`ATA_DFLAG_LBA48`).
    pub lba48: bool,
    /// NCQ supported.
    pub ncq: bool,
    /// NCQ queue depth the device supports (1..=32).
    pub queue_depth: u8,
    /// DMA Setup FIS auto-activate supported.
    pub fpdma_aa: bool,
    /// NCQ priority.
    pub ncq_prio: bool,
    /// NCQ SEND/RECEIVE (queued TRIM).
    pub ncq_send_recv: bool,
    /// NCQ NON-DATA.
    pub ncq_non_data: bool,
    /// NCQ autosense.
    pub ncq_autosense: bool,
    /// WRITE DMA FUA EXT supported.
    pub fua: bool,
    /// FLUSH CACHE supported.
    pub flush: bool,
    /// FLUSH CACHE EXT supported.
    pub flush_ext: bool,
    /// Volatile write cache present.
    pub wcache: bool,
    /// Volatile write cache currently enabled.
    pub wcache_enabled: bool,
    /// DATA SET MANAGEMENT TRIM supported.
    pub trim: bool,
    /// Max 512-byte pages per TRIM command (0 = unspecified).
    pub dsm_max_pages: u16,
    /// Deterministic zeroes after TRIM.
    pub zero_after_trim: bool,
    /// Device Initiated Power Management.
    pub dipm: bool,
    /// Host Initiated Power Management.
    pub hipm: bool,
    /// Device Sleep.
    pub devslp: bool,
    /// READ LOG DMA EXT.
    pub read_log_dma_ext: bool,
    /// Sense Data Reporting.
    pub sense_reporting: bool,
    /// Highest SATA generation advertised (1..=3, 0 unknown).
    pub sata_gen: u8,
    /// `ata_id_is_sata()`.
    pub is_sata: bool,
    /// Solid state (rotation rate 1).
    pub ssd: bool,
    /// Security locked.
    pub locked: bool,
    /// World Wide Name.
    pub wwn: Option<u64>,
    /// Highest UDMA mode (6 for every SATA device).
    pub max_udma_mode: Option<u8>,
}

impl DeviceIdentity {
    /// Model without padding.
    #[must_use]
    pub fn model_str(&self) -> &[u8] {
        trim_ascii(&self.model)
    }
    /// Serial without padding.
    #[must_use]
    pub fn serial_str(&self) -> &[u8] {
        trim_ascii(&self.serial)
    }
    /// Firmware without padding.
    #[must_use]
    pub fn firmware_str(&self) -> &[u8] {
        trim_ascii(&self.firmware)
    }
    /// Capacity in bytes.
    #[must_use]
    pub const fn capacity_bytes(&self) -> u64 {
        self.sectors * self.logical_sector_size as u64
    }
    /// Linux `ata_dev_configure()`: `ATA_DFLAG_FLUSH_EXT` when LBA48,
    /// more than 2^28 sectors and FLUSH CACHE EXT is supported.
    #[must_use]
    pub const fn use_flush_ext(&self) -> bool {
        self.lba48 && self.sectors >= (1 << 28) && self.flush_ext
    }
}

/// Builder for an IDENTIFY DEVICE block (device models, tests). Writes the
/// words Linux reads; everything else stays zero. Word 255 gets the
/// integrity signature and checksum.
#[derive(Debug, Clone)]
pub struct IdentifyBuilder {
    words: [u16; IDENTIFY_WORDS],
}

impl Default for IdentifyBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl IdentifyBuilder {
    /// A block for an ATA-8 SATA Gen3 disk: LBA, LBA48, DMA, UDMA0-6,
    /// FLUSH/FLUSH EXT, write cache present and enabled, NCQ with depth 32,
    /// no TRIM/FUA until requested.
    #[must_use]
    pub fn new() -> Self {
        let mut w = [0u16; IDENTIFY_WORDS];
        w[word::CONFIG] = 0x0040; // ATA, fixed
        w[word::CAPABILITY] = (1 << 9) | (1 << 8) | (1 << 11); // LBA, DMA, IORDY
        w[word::FIELD_VALID] = 0x0006;
        w[word::MWDMA_MODES] = 0x0407;
        w[word::PIO_MODES] = 0x0003;
        w[word::QUEUE_DEPTH] = 31;
        w[word::SATA_CAPABILITY] = (1 << 1) | (1 << 2) | (1 << 3) | (1 << 8) | (1 << 9); // Gen1-3, NCQ, HIPM
        w[word::FEATURE_SUPP] = (1 << 1) | (1 << 2) | (1 << 3); // non-zero offsets, FPDMA AA, DIPM
        w[word::MAJOR_VER] = 0x01f0; // ATA-4..8
        w[word::MINOR_VER] = 0x0039;
        w[word::COMMAND_SET_1] = (1 << 5) | (1 << 3) | (1 << 14); // wcache, PM, NOP
        w[word::COMMAND_SET_2] = 0x4000 | (1 << 10) | (1 << 12) | (1 << 13); // valid, LBA48, FLUSH, FLUSH EXT
        w[word::CFSSE] = 0x4000;
        w[word::CFS_ENABLE_1] = (1 << 5) | (1 << 3) | (1 << 14);
        w[word::CFS_ENABLE_2] = 0x4000 | (1 << 10) | (1 << 12) | (1 << 13);
        w[word::CSF_DEFAULT] = 0x4000;
        w[word::UDMA_MODES] = 0x007f | (1 << 14); // UDMA0-6, UDMA6 selected
        w[word::HW_CONFIG] = 0; // SATA
        w[word::ROT_SPEED] = 1; // SSD
        Self { words: w }
    }
    /// Set an ATA string (padded with spaces, byte-swapped per word).
    #[must_use]
    pub fn string(mut self, start: usize, len: usize, s: &str) -> Self {
        let bytes = s.as_bytes();
        for i in 0..len / 2 {
            let hi = bytes.get(2 * i).copied().unwrap_or(b' ');
            let lo = bytes.get(2 * i + 1).copied().unwrap_or(b' ');
            self.words[start + i] = u16::from(hi) << 8 | u16::from(lo);
        }
        self
    }
    /// Model number.
    #[must_use]
    pub fn model(self, s: &str) -> Self {
        self.string(word::PROD, PROD_LEN, s)
    }
    /// Serial number.
    #[must_use]
    pub fn serial(self, s: &str) -> Self {
        self.string(word::SERNO, SERNO_LEN, s)
    }
    /// Firmware revision.
    #[must_use]
    pub fn firmware(self, s: &str) -> Self {
        self.string(word::FW_REV, FW_REV_LEN, s)
    }
    /// Capacity in sectors; sets both the LBA28 (capped at 0x0fff_ffff)
    /// and LBA48 fields.
    #[must_use]
    pub fn sectors(mut self, n: u64) -> Self {
        let lba28 = n.min(0x0fff_ffff) as u32;
        self.words[word::LBA_CAPACITY] = lba28 as u16;
        self.words[word::LBA_CAPACITY + 1] = (lba28 >> 16) as u16;
        for i in 0..4 {
            self.words[word::LBA_CAPACITY_2 + i] = (n >> (16 * i)) as u16;
        }
        self
    }
    /// Disable LBA48 (word 83 bit 10 and the LBA48 capacity).
    #[must_use]
    pub fn no_lba48(mut self) -> Self {
        self.words[word::COMMAND_SET_2] &= !(1 << 10);
        self.words[word::CFS_ENABLE_2] &= !(1 << 10);
        self
    }
    /// Logical sector size other than 512 (word 106 bit 12, words 117-118)
    /// and `log2` logical per physical (bit 13, bits 3:0).
    #[must_use]
    pub fn sector_sizes(mut self, logical: u32, log2_per_phys: u8) -> Self {
        let mut w106 = 0x4000;
        if logical != 512 {
            w106 |= 1 << 12;
            let halves = logical / 2;
            self.words[word::LOGICAL_SECTOR_SIZE] = halves as u16;
            self.words[word::LOGICAL_SECTOR_SIZE + 1] = (halves >> 16) as u16;
        }
        if log2_per_phys != 0 {
            w106 |= 1 << 13 | u16::from(log2_per_phys & 0xf);
        }
        self.words[word::SECTOR_SIZE] = w106;
        self
    }
    /// NCQ support and depth (1..=32); `depth = 0` clears NCQ.
    #[must_use]
    pub fn ncq(mut self, depth: u8) -> Self {
        if depth == 0 {
            self.words[word::SATA_CAPABILITY] &= !(1 << 8);
            self.words[word::QUEUE_DEPTH] = 0;
        } else {
            self.words[word::SATA_CAPABILITY] |= 1 << 8;
            self.words[word::QUEUE_DEPTH] = u16::from(depth.clamp(1, 32) - 1);
        }
        self
    }
    /// TRIM support (word 169 bit 0) with `max_pages` and DRAT/RZAT.
    #[must_use]
    pub fn trim(mut self, max_pages: u16, zero_after: bool) -> Self {
        self.words[word::DATA_SET_MGMT] = 1;
        self.words[word::MAX_PAGES_PER_DSM] = max_pages;
        if zero_after {
            self.words[word::ADDITIONAL_SUPP] |= 0x4020;
        }
        self
    }
    /// WRITE DMA FUA EXT support (word 84 bit 6).
    #[must_use]
    pub fn fua(mut self, yes: bool) -> Self {
        if yes {
            self.words[word::CFSSE] |= 1 << 6;
        } else {
            self.words[word::CFSSE] &= !(1 << 6);
        }
        self
    }
    /// Write cache enabled bit (word 85 bit 5).
    #[must_use]
    pub fn wcache_enabled(mut self, yes: bool) -> Self {
        if yes {
            self.words[word::CFS_ENABLE_1] |= 1 << 5;
        } else {
            self.words[word::CFS_ENABLE_1] &= !(1 << 5);
        }
        self
    }
    /// Device Sleep supported (word 78 bit 8).
    #[must_use]
    pub fn devslp(mut self, yes: bool) -> Self {
        if yes {
            self.words[word::FEATURE_SUPP] |= 1 << 8;
        } else {
            self.words[word::FEATURE_SUPP] &= !(1 << 8);
        }
        self
    }
    /// Set an arbitrary word.
    #[must_use]
    pub fn word(mut self, n: usize, v: u16) -> Self {
        self.words[n] = v;
        self
    }
    /// Finish: word 255 = 0xa5 signature and a checksum making the byte
    /// sum zero.
    #[must_use]
    pub fn build(mut self) -> [u8; IDENTIFY_SIZE] {
        self.words[word::INTEGRITY] = 0x00a5;
        let mut out = [0u8; IDENTIFY_SIZE];
        for (i, w) in self.words.iter().enumerate() {
            out[2 * i..2 * i + 2].copy_from_slice(&w.to_le_bytes());
        }
        let sum = out[..IDENTIFY_SIZE - 1]
            .iter()
            .fold(0u8, |a, b| a.wrapping_add(*b));
        out[IDENTIFY_SIZE - 1] = 0u8.wrapping_sub(sum);
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn strings_are_byte_swapped() {
        let id = IdentifyBuilder::new()
            .model("QEMU HARDDISK")
            .serial("QM00001")
            .firmware("2.5+")
            .build();
        // In memory the first word of the model holds 'Q','E' as hi,lo:
        assert_eq!(id[word::PROD * 2], b'E');
        assert_eq!(id[word::PROD * 2 + 1], b'Q');
        let v = Identify(&id[..]);
        assert_eq!(trim_ascii(&v.model()), b"QEMU HARDDISK");
        assert_eq!(trim_ascii(&v.serial()), b"QM00001");
        assert_eq!(trim_ascii(&v.firmware()), b"2.5+");
        assert_eq!(trim_ascii(b"   "), b"");
        assert_eq!(trim_ascii(b"\0\0ab \0"), b"ab");
    }

    #[test]
    fn features_from_builder() {
        let id = IdentifyBuilder::new()
            .sectors(1 << 30)
            .ncq(32)
            .trim(8, true)
            .fua(true)
            .sector_sizes(4096, 0)
            .build();
        let v = Identify(&id[..]);
        let d = v.identity(DeviceClass::Ata);
        assert!(d.lba && d.lba48 && d.ncq && d.trim && d.fua && d.flush_ext && d.wcache);
        assert_eq!(d.queue_depth, 32);
        assert_eq!(d.sectors, 1 << 30);
        assert_eq!(d.logical_sector_size, 4096);
        assert_eq!(d.dsm_max_pages, 8);
        assert!(d.zero_after_trim);
        assert!(d.is_sata);
        assert_eq!(d.sata_gen, 3);
        assert_eq!(d.major_version, 8);
        assert!(d.ssd);
        assert!(d.fpdma_aa && d.dipm && d.hipm);
        assert_eq!(d.max_udma_mode, Some(6));
        assert!(d.use_flush_ext());
        assert_eq!(d.capacity_bytes(), (1u64 << 30) * 4096);
        // checksum
        assert_eq!(id.iter().fold(0u8, |a, b| a.wrapping_add(*b)), 0);
        assert_eq!(id[510], 0xa5);
    }

    #[test]
    fn lba28_only_device() {
        let id = IdentifyBuilder::new()
            .sectors(1000)
            .no_lba48()
            .ncq(0)
            .build();
        let v = Identify(&id[..]);
        assert!(!v.has_lba48());
        assert!(!v.has_ncq());
        assert_eq!(v.queue_depth(), 1);
        assert_eq!(v.sectors(), 1000);
        assert_eq!(v.logical_sector_size(), 512);
        assert_eq!(v.log2_per_physical_sector(), 0);
        let big = IdentifyBuilder::new().sectors(1 << 40).build();
        assert_eq!(Identify(&big[..]).sectors(), 1 << 40);
        // physical sector 4 KiB with 512 logical, aligned
        let phys = IdentifyBuilder::new()
            .sector_sizes(512, 3)
            .word(209, 0x4000)
            .build();
        let v = Identify(&phys[..]);
        assert_eq!(v.log2_per_physical_sector(), 3);
        assert_eq!(v.logical_sector_offset(3), 0);
        let off = IdentifyBuilder::new()
            .sector_sizes(512, 3)
            .word(209, 0x4001)
            .build();
        assert_eq!(Identify(&off[..]).logical_sector_offset(3), 7);
    }

    #[test]
    fn all_ones_block_is_not_ata() {
        let id = [0xffu8; 512];
        let v = Identify(&id[..]);
        assert!(!v.is_ata());
        assert_eq!(v.major_version(), 0);
        assert!(!v.has_fpdma_aa());
        assert!(!v.has_lba48()); // word 83 "valid" bits are 11b
        assert!(!v.is_sata());
        assert_eq!(v.sata_gen(), 0);
    }

    proptest! {
        #[test]
        fn string_roundtrip(s in "[ -~]{0,40}") {
            let id = IdentifyBuilder::new().model(&s).build();
            let got = Identify(&id[..]).model();
            prop_assert_eq!(trim_ascii(&got), trim_ascii(s.as_bytes()));
        }

        #[test]
        fn sectors_roundtrip(n in 1u64..(1 << 48)) {
            let id = IdentifyBuilder::new().sectors(n).build();
            prop_assert_eq!(Identify(&id[..]).sectors(), n);
            let id28 = IdentifyBuilder::new().sectors(n).no_lba48().build();
            prop_assert_eq!(Identify(&id28[..]).sectors(), n.min(0x0fff_ffff));
        }
    }
}
