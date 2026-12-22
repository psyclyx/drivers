//! ATA command builders and the payload codecs that go with them (ACS-3
//! §7; Linux `include/linux/ata.h` `ATA_CMD_*`, `ata_build_rw_tf()`,
//! `ata_scsi_flush_xlat()`, `ata_dev_set_feature()`,
//! `ata_dev_set_xfermode()`, `ata_read_log_page()`,
//! `ata_scsi_write_same_xlat()` / `ata_format_dsm_trim_descr()`,
//! `ata_eh_read_log_10h()`).
//!
//! A [`Command`] is a task file plus the transfer protocol the HBA must
//! be told about (the command header's `W`/`A` bits, and whether the slot
//! is NCQ). The builders here produce the exact register values Linux
//! would; the port code only copies them into a command table.

use super::taskfile::{
    AtaError, MAX_SECTORS_LBA28, MAX_SECTORS_LBA48, NcqPrio, Status, Taskfile, lba28_ok, lba48_ok,
};
use crate::error::Invalid;

/// ATA command opcodes (`ATA_CMD_*`).
pub mod opcode {
    #![allow(missing_docs)]
    pub const NOP: u8 = 0x00;
    pub const DSM: u8 = 0x06;
    pub const DEV_RESET: u8 = 0x08;
    pub const REQ_SENSE_DATA: u8 = 0x0b;
    pub const PIO_READ: u8 = 0x20;
    pub const PIO_READ_EXT: u8 = 0x24;
    pub const READ_EXT: u8 = 0x25;
    pub const READ_NATIVE_MAX_EXT: u8 = 0x27;
    pub const READ_MULTI_EXT: u8 = 0x29;
    pub const READ_LOG_EXT: u8 = 0x2f;
    pub const PIO_WRITE: u8 = 0x30;
    pub const PIO_WRITE_EXT: u8 = 0x34;
    pub const WRITE_EXT: u8 = 0x35;
    pub const SET_MAX_EXT: u8 = 0x37;
    pub const WRITE_MULTI_EXT: u8 = 0x39;
    pub const WRITE_FUA_EXT: u8 = 0x3d;
    pub const WRITE_LOG_EXT: u8 = 0x3f;
    pub const VERIFY: u8 = 0x40;
    pub const VERIFY_EXT: u8 = 0x42;
    pub const READ_LOG_DMA_EXT: u8 = 0x47;
    pub const WRITE_LOG_DMA_EXT: u8 = 0x57;
    pub const FPDMA_READ: u8 = 0x60;
    pub const FPDMA_WRITE: u8 = 0x61;
    pub const NCQ_NON_DATA: u8 = 0x63;
    pub const FPDMA_SEND: u8 = 0x64;
    pub const FPDMA_RECV: u8 = 0x65;
    pub const EDD: u8 = 0x90;
    pub const INIT_DEV_PARAMS: u8 = 0x91;
    pub const PACKET: u8 = 0xa0;
    pub const ID_ATAPI: u8 = 0xa1;
    pub const SMART: u8 = 0xb0;
    pub const READ: u8 = 0xc8;
    pub const WRITE: u8 = 0xca;
    pub const STANDBYNOW1: u8 = 0xe0;
    pub const IDLEIMMEDIATE: u8 = 0xe1;
    pub const STANDBY: u8 = 0xe2;
    pub const IDLE: u8 = 0xe3;
    pub const CHK_POWER: u8 = 0xe5;
    pub const SLEEP: u8 = 0xe6;
    pub const FLUSH: u8 = 0xe7;
    pub const FLUSH_EXT: u8 = 0xea;
    pub const ID_ATA: u8 = 0xec;
    pub const SET_FEATURES: u8 = 0xef;
    pub const READ_NATIVE_MAX: u8 = 0xf8;
}

/// Name of an opcode, for diagnostics.
#[must_use]
pub const fn opcode_name(op: u8) -> &'static str {
    match op {
        opcode::NOP => "NOP",
        opcode::DSM => "DATA SET MANAGEMENT",
        opcode::DEV_RESET => "DEVICE RESET",
        opcode::PIO_READ => "READ SECTOR(S)",
        opcode::PIO_READ_EXT => "READ SECTOR(S) EXT",
        opcode::READ_EXT => "READ DMA EXT",
        opcode::READ_LOG_EXT => "READ LOG EXT",
        opcode::PIO_WRITE => "WRITE SECTOR(S)",
        opcode::PIO_WRITE_EXT => "WRITE SECTOR(S) EXT",
        opcode::WRITE_EXT => "WRITE DMA EXT",
        opcode::WRITE_FUA_EXT => "WRITE DMA FUA EXT",
        opcode::READ_LOG_DMA_EXT => "READ LOG DMA EXT",
        opcode::FPDMA_READ => "READ FPDMA QUEUED",
        opcode::FPDMA_WRITE => "WRITE FPDMA QUEUED",
        opcode::NCQ_NON_DATA => "NCQ NON-DATA",
        opcode::FPDMA_SEND => "SEND FPDMA QUEUED",
        opcode::FPDMA_RECV => "RECEIVE FPDMA QUEUED",
        opcode::PACKET => "PACKET",
        opcode::ID_ATAPI => "IDENTIFY PACKET DEVICE",
        opcode::SMART => "SMART",
        opcode::READ => "READ DMA",
        opcode::WRITE => "WRITE DMA",
        opcode::STANDBYNOW1 => "STANDBY IMMEDIATE",
        opcode::IDLEIMMEDIATE => "IDLE IMMEDIATE",
        opcode::CHK_POWER => "CHECK POWER MODE",
        opcode::FLUSH => "FLUSH CACHE",
        opcode::FLUSH_EXT => "FLUSH CACHE EXT",
        opcode::ID_ATA => "IDENTIFY DEVICE",
        opcode::SET_FEATURES => "SET FEATURES",
        _ => "unknown ATA command",
    }
}

/// SET FEATURES subcommands (`SETFEATURES_*`, ACS-3 §7.45).
pub mod features {
    /// Set transfer mode; `nsect` carries the `XFER_*` mode.
    pub const XFER: u8 = 0x03;
    /// Enable volatile write cache.
    pub const WC_ON: u8 = 0x02;
    /// Disable volatile write cache.
    pub const WC_OFF: u8 = 0x82;
    /// Enable read look-ahead.
    pub const RA_ON: u8 = 0xaa;
    /// Disable read look-ahead.
    pub const RA_OFF: u8 = 0x55;
    /// Spin up a drive that powered up in standby (PUIS).
    pub const SPINUP: u8 = 0x07;
    /// Enable a SATA feature named in `nsect` (`sata::*`).
    pub const SATA_ENABLE: u8 = 0x10;
    /// Disable a SATA feature named in `nsect`.
    pub const SATA_DISABLE: u8 = 0x90;
    /// Enable/disable Sense Data Reporting (`SETFEATURE_SENSE_DATA`).
    pub const SENSE_DATA: u8 = 0xc3;
}

/// SATA features for `features::SATA_ENABLE`/`SATA_DISABLE` (`SATA_*`).
pub mod sata {
    /// FPDMA non-zero buffer offsets.
    pub const FPDMA_OFFSET: u8 = 0x01;
    /// DMA Setup FIS Auto-Activate (`SATA_FPDMA_AA`).
    pub const FPDMA_AA: u8 = 0x02;
    /// Device Initiated Power Management (`SATA_DIPM`).
    pub const DIPM: u8 = 0x03;
    /// FPDMA in-order data delivery.
    pub const FPDMA_IN_ORDER: u8 = 0x04;
    /// Asynchronous Notification (`SATA_AN`).
    pub const AN: u8 = 0x05;
    /// Software Settings Preservation.
    pub const SSP: u8 = 0x06;
    /// Device Sleep (`SATA_DEVSLP`).
    pub const DEVSLP: u8 = 0x09;
}

/// Transfer mode codes for `features::XFER` (`XFER_*`).
pub mod xfer {
    #![allow(missing_docs)]
    pub const UDMA_6: u8 = 0x46;
    pub const UDMA_5: u8 = 0x45;
    pub const UDMA_4: u8 = 0x44;
    pub const UDMA_3: u8 = 0x43;
    pub const UDMA_2: u8 = 0x42;
    pub const UDMA_1: u8 = 0x41;
    pub const UDMA_0: u8 = 0x40;
    pub const MW_DMA_2: u8 = 0x22;
    pub const PIO_4: u8 = 0x0c;
    pub const PIO_0: u8 = 0x08;
}

/// Log addresses for READ LOG EXT (`ATA_LOG_*`).
pub mod log {
    /// General Purpose Log Directory.
    pub const DIRECTORY: u8 = 0x00;
    /// NCQ Command Error log (`ATA_LOG_SATA_NCQ`).
    pub const SATA_NCQ: u8 = 0x10;
    /// NCQ Non-Data log.
    pub const NCQ_NON_DATA: u8 = 0x12;
    /// NCQ Send and Receive log.
    pub const NCQ_SEND_RECV: u8 = 0x13;
    /// Identify Device Data log (`ATA_LOG_IDENTIFY_DEVICE`); pages below.
    pub const IDENTIFY_DEVICE: u8 = 0x30;
    /// Identify Device Data log page: Supported Capabilities.
    pub const PAGE_SUPPORTED_CAPABILITIES: u8 = 0x03;
    /// Identify Device Data log page: Current Settings.
    pub const PAGE_CURRENT_SETTINGS: u8 = 0x04;
    /// Identify Device Data log page: SATA Settings (`ATA_LOG_SATA_SETTINGS`).
    pub const PAGE_SATA_SETTINGS: u8 = 0x08;
}

/// SMART feature register values (`ATA_SMART_*`, ACS-3 §7.46).
pub mod smart {
    /// SMART READ DATA.
    pub const READ_DATA: u8 = 0xd0;
    /// SMART RETURN STATUS.
    pub const RETURN_STATUS: u8 = 0xda;
    /// SMART ENABLE OPERATIONS.
    pub const ENABLE: u8 = 0xd8;
    /// LBA mid/high "key" the command requires (`ATA_SMART_LBAM_PASS`,
    /// `ATA_SMART_LBAH_PASS`).
    pub const LBAM_KEY: u8 = 0x4f;
    /// See [`LBAM_KEY`].
    pub const LBAH_KEY: u8 = 0xc2;
}

/// DATA SET MANAGEMENT feature bits.
pub mod dsm {
    /// TRIM (`ATA_DSM_TRIM`).
    pub const TRIM: u8 = 0x01;
}

/// Size of an ATA sector / log page (`ATA_SECT_SIZE`).
pub const SECTOR_SIZE: usize = 512;

/// How the command moves data; what the HBA must know beyond the FIS
/// (Linux `ATA_PROT_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Protocol {
    /// No data phase (`ATA_PROT_NODATA`).
    NoData,
    /// PIO data-in (`ATA_PROT_PIO`, device to host): the result status
    /// comes from the PIO Setup FIS.
    PioIn,
    /// PIO data-out (`ATA_PROT_PIO`, host to device).
    PioOut,
    /// DMA data-in (`ATA_PROT_DMA`).
    DmaIn,
    /// DMA data-out (`ATA_PROT_DMA`).
    DmaOut,
    /// NCQ (`ATA_PROT_NCQ`): issued through PxSACT as well as PxCI; the
    /// tag lives in the FIS; completion by SDB FIS.
    Ncq,
    /// NCQ, host to device data (`ATA_PROT_NCQ` with `ATA_TFLAG_WRITE`).
    NcqOut,
    /// ATAPI PACKET without data (`ATAPI_PROT_NODATA`).
    AtapiNoData,
    /// ATAPI PACKET with PIO data (`ATAPI_PROT_PIO`).
    AtapiPio,
    /// ATAPI PACKET with DMA data, device to host (`ATAPI_PROT_DMA`).
    AtapiDmaIn,
    /// ATAPI PACKET with DMA data, host to device.
    AtapiDmaOut,
}

impl Protocol {
    /// Linux `ata_is_ncq()`.
    #[inline(always)]
    #[must_use]
    pub const fn is_ncq(self) -> bool {
        matches!(self, Self::Ncq | Self::NcqOut)
    }
    /// Linux `ata_is_atapi()`.
    #[inline(always)]
    #[must_use]
    pub const fn is_atapi(self) -> bool {
        matches!(
            self,
            Self::AtapiNoData | Self::AtapiPio | Self::AtapiDmaIn | Self::AtapiDmaOut
        )
    }
    /// Is the data direction host to device (`ATA_TFLAG_WRITE`)?
    #[inline(always)]
    #[must_use]
    pub const fn is_write(self) -> bool {
        matches!(
            self,
            Self::PioOut | Self::DmaOut | Self::NcqOut | Self::AtapiDmaOut
        )
    }
    /// Is the result task file taken from the PIO Setup FIS
    /// (`ahci_qc_fill_rtf()`: PIO protocol, DMA_FROM_DEVICE)?
    #[inline(always)]
    #[must_use]
    pub const fn result_from_pio_setup(self) -> bool {
        matches!(self, Self::PioIn)
    }
    /// Does the command carry data?
    #[inline(always)]
    #[must_use]
    pub const fn has_data(self) -> bool {
        !matches!(self, Self::NoData | Self::AtapiNoData)
    }
}

/// An ATA command ready for a command table.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Command {
    /// The task file sent as a Register H2D FIS.
    pub tf: Taskfile,
    /// Transfer protocol.
    pub protocol: Protocol,
    /// ATAPI command packet (CDB), used when `protocol.is_atapi()`.
    pub cdb: [u8; 16],
}

impl Command {
    /// A non-ATAPI command.
    #[must_use]
    pub const fn new(tf: Taskfile, protocol: Protocol) -> Self {
        Self {
            tf,
            protocol,
            cdb: [0; 16],
        }
    }

    /// The opcode.
    #[inline(always)]
    #[must_use]
    pub const fn opcode(&self) -> u8 {
        self.tf.command
    }

    /// With the NCQ tag set (the port does this once a slot is chosen).
    #[inline(always)]
    #[must_use]
    pub const fn with_tag(mut self, tag: u8) -> Self {
        if self.protocol.is_ncq() {
            self.tf = self.tf.with_ncq_tag(tag);
        }
        self
    }
}

// ---------------------------------------------------------------------------
// Builders
// ---------------------------------------------------------------------------

/// IDENTIFY DEVICE (`ata_dev_read_id()`): PIO data-in, one 512-byte
/// sector.
#[must_use]
pub const fn identify_device() -> Command {
    Command::new(Taskfile::new(opcode::ID_ATA), Protocol::PioIn)
}

/// IDENTIFY PACKET DEVICE for an ATAPI device.
#[must_use]
pub const fn identify_packet_device() -> Command {
    Command::new(Taskfile::new(opcode::ID_ATAPI), Protocol::PioIn)
}

/// Read or write with the LBA28/LBA48 DMA commands (`ata_build_rw_tf()`
/// non-NCQ branch with `ATA_PROT_DMA`, `ata_rw_cmds[16 + fua + lba48 +
/// write]`). `lba48_capable` is the device's `ATA_DFLAG_LBA48`.
///
/// LBA28 is used when the range fits and FUA is not requested, as Linux
/// does; FUA forces WRITE DMA FUA EXT.
pub const fn read_write_dma(
    block: u64,
    n_block: u32,
    write: bool,
    fua: bool,
    lba48_capable: bool,
) -> Result<Command, Invalid> {
    let tf = Taskfile::new(0);
    if !fua && lba28_ok(block, n_block) {
        let cmd = if write { opcode::WRITE } else { opcode::READ };
        let tf = Taskfile { command: cmd, ..tf }.with_lba28(block, n_block);
        return Ok(Command::new(
            tf,
            if write {
                Protocol::DmaOut
            } else {
                Protocol::DmaIn
            },
        ));
    }
    if !lba48_ok(block, n_block) {
        return Err(Invalid::Range { block, n_block });
    }
    if !lba48_capable {
        return Err(Invalid::NoLba48);
    }
    if fua && !write {
        return Err(Invalid::FuaRead);
    }
    let cmd = match (write, fua) {
        (false, _) => opcode::READ_EXT,
        (true, false) => opcode::WRITE_EXT,
        (true, true) => opcode::WRITE_FUA_EXT,
    };
    let tf = Taskfile { command: cmd, ..tf }.with_lba48(block, n_block);
    Ok(Command::new(
        tf,
        if write {
            Protocol::DmaOut
        } else {
            Protocol::DmaIn
        },
    ))
}

/// READ DMA (EXT) of `n_block` sectors at `block`.
pub const fn read_dma(block: u64, n_block: u32, lba48: bool) -> Result<Command, Invalid> {
    read_write_dma(block, n_block, false, false, lba48)
}

/// WRITE DMA (EXT) of `n_block` sectors at `block`.
pub const fn write_dma(block: u64, n_block: u32, lba48: bool) -> Result<Command, Invalid> {
    read_write_dma(block, n_block, true, false, lba48)
}

/// READ/WRITE FPDMA QUEUED (`ata_build_rw_tf()` NCQ branch). The tag is
/// a placeholder until the port assigns a slot ([`Command::with_tag`]).
pub const fn read_write_fpdma(
    block: u64,
    n_block: u32,
    write: bool,
    fua: bool,
    prio: NcqPrio,
) -> Result<Command, Invalid> {
    if !lba48_ok(block, n_block) {
        return Err(Invalid::Range { block, n_block });
    }
    if fua && !write {
        return Err(Invalid::FuaRead);
    }
    let cmd = if write {
        opcode::FPDMA_WRITE
    } else {
        opcode::FPDMA_READ
    };
    let tf = Taskfile {
        command: cmd,
        ..Taskfile::ZERO
    }
    .with_ncq(0, block, n_block)
    .with_fua(fua)
    .with_ncq_prio(prio);
    Ok(Command::new(
        tf,
        if write {
            Protocol::NcqOut
        } else {
            Protocol::Ncq
        },
    ))
}

/// READ FPDMA QUEUED.
pub const fn read_fpdma(block: u64, n_block: u32) -> Result<Command, Invalid> {
    read_write_fpdma(block, n_block, false, false, NcqPrio::None)
}

/// WRITE FPDMA QUEUED, optionally FUA.
pub const fn write_fpdma(block: u64, n_block: u32, fua: bool) -> Result<Command, Invalid> {
    read_write_fpdma(block, n_block, true, fua, NcqPrio::None)
}

/// FLUSH CACHE EXT or FLUSH CACHE (`ata_scsi_flush_xlat()`: EXT when the
/// device has `ATA_DFLAG_FLUSH_EXT`).
#[must_use]
pub const fn flush_cache(ext: bool) -> Command {
    let op = if ext {
        opcode::FLUSH_EXT
    } else {
        opcode::FLUSH
    };
    Command::new(Taskfile::new(op), Protocol::NoData)
}

/// SET FEATURES `subcmd` with `nsect = action` (`ata_dev_set_feature()`).
#[must_use]
pub const fn set_features(subcmd: u8, action: u8) -> Command {
    let mut tf = Taskfile::new(opcode::SET_FEATURES);
    tf.feature = subcmd;
    tf.nsect = action;
    Command::new(tf, Protocol::NoData)
}

/// SET FEATURES - transfer mode (`ata_dev_set_xfermode()`); `mode` is an
/// `xfer::*` code. Linux uses `XFER_UDMA_6` for every SATA device
/// (`ahci_port_info[].udma_mask = ATA_UDMA6`).
#[must_use]
pub const fn set_xfer_mode(mode: u8) -> Command {
    set_features(features::XFER, mode)
}

/// SET FEATURES - enable/disable a SATA feature (`sata::*`).
#[must_use]
pub const fn set_sata_feature(feature: u8, enable: bool) -> Command {
    set_features(
        if enable {
            features::SATA_ENABLE
        } else {
            features::SATA_DISABLE
        },
        feature,
    )
}

/// READ LOG EXT (`ata_read_log_page()`, PIO flavour): `log` in `lbal`,
/// `page` in `lbam`, sector count in `nsect`/`hob_nsect`.
pub const fn read_log_ext(log: u8, page: u16, sectors: u16) -> Result<Command, Invalid> {
    if sectors == 0 {
        return Err(Invalid::EmptyTransfer);
    }
    let mut tf = Taskfile::new(opcode::READ_LOG_EXT);
    tf.lbal = log;
    tf.lbam = page as u8;
    tf.lbah = (page >> 8) as u8;
    tf.nsect = sectors as u8;
    tf.hob_nsect = (sectors >> 8) as u8;
    tf.lba48 = true;
    Ok(Command::new(tf, Protocol::PioIn))
}

/// READ LOG DMA EXT, the DMA flavour Linux prefers when
/// `ata_id_has_read_log_dma_ext()` and not `ATA_QUIRK_NO_DMA_LOG`.
pub const fn read_log_dma_ext(log: u8, page: u16, sectors: u16) -> Result<Command, Invalid> {
    match read_log_ext(log, page, sectors) {
        Ok(mut c) => {
            c.tf.command = opcode::READ_LOG_DMA_EXT;
            c.protocol = Protocol::DmaIn;
            Ok(c)
        }
        Err(e) => Err(e),
    }
}

/// DATA SET MANAGEMENT / TRIM of `pages` 512-byte pages of LBA range
/// entries (`ata_scsi_write_same_xlat()` non-NCQ branch): feature
/// `ATA_DSM_TRIM`, count = pages, DMA data-out, LBA48.
pub const fn dsm_trim(pages: u16) -> Result<Command, Invalid> {
    if pages == 0 {
        return Err(Invalid::EmptyTransfer);
    }
    let mut tf = Taskfile::new(opcode::DSM);
    tf.feature = dsm::TRIM;
    tf.hob_feature = 0;
    tf.nsect = pages as u8;
    tf.hob_nsect = (pages >> 8) as u8;
    tf.device = super::taskfile::device::LBA;
    tf.lba48 = true;
    Ok(Command::new(tf, Protocol::DmaOut))
}

/// SMART READ DATA: 512 bytes of attribute data, PIO data-in.
#[must_use]
pub const fn smart_read_data() -> Command {
    let mut tf = Taskfile::new(opcode::SMART);
    tf.feature = smart::READ_DATA;
    tf.lbam = smart::LBAM_KEY;
    tf.lbah = smart::LBAH_KEY;
    Command::new(tf, Protocol::PioIn)
}

/// SMART RETURN STATUS: threshold exceeded is reported in the result
/// `lbam`/`lbah` (0xf4/0x2c), otherwise the key is echoed.
#[must_use]
pub const fn smart_return_status() -> Command {
    let mut tf = Taskfile::new(opcode::SMART);
    tf.feature = smart::RETURN_STATUS;
    tf.lbam = smart::LBAM_KEY;
    tf.lbah = smart::LBAH_KEY;
    Command::new(tf, Protocol::NoData)
}

/// STANDBY IMMEDIATE (spin down).
#[must_use]
pub const fn standby_immediate() -> Command {
    Command::new(Taskfile::new(opcode::STANDBYNOW1), Protocol::NoData)
}

/// CHECK POWER MODE; the result `nsect` is the power mode.
#[must_use]
pub const fn check_power_mode() -> Command {
    Command::new(Taskfile::new(opcode::CHK_POWER), Protocol::NoData)
}

/// Largest sector count a single read/write command can carry for the
/// addressing mode (`ATA_MAX_SECTORS` / `ATA_MAX_SECTORS_LBA48`).
#[must_use]
pub const fn max_sectors(lba48: bool) -> u32 {
    if lba48 {
        MAX_SECTORS_LBA48
    } else {
        MAX_SECTORS_LBA28
    }
}

// ---------------------------------------------------------------------------
// TRIM payload
// ---------------------------------------------------------------------------

/// LBA range entries per 512-byte TRIM page (`ATA_MAX_TRIM_RNUM`).
pub const TRIM_RANGES_PER_PAGE: usize = 64;
/// Largest range one entry can describe (16-bit range length).
pub const TRIM_MAX_RANGE: u32 = 0xffff;

/// One TRIM LBA range entry: `63:48` range length, `47:0` LBA
/// (`ata_format_dsm_trim_descr()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct TrimRange {
    /// First LBA.
    pub lba: u64,
    /// Number of sectors, 0 means "ignore this entry".
    pub count: u16,
}

impl TrimRange {
    /// Encode to the 8-byte little-endian entry.
    #[must_use]
    pub const fn encode(self) -> u64 {
        (self.lba & ((1 << 48) - 1)) | (self.count as u64) << 48
    }
    /// Decode from an entry.
    #[must_use]
    pub const fn decode(v: u64) -> Self {
        Self {
            lba: v & ((1 << 48) - 1),
            count: (v >> 48) as u16,
        }
    }
}

/// Fill `buf` (a whole number of 512-byte pages) with range entries
/// covering `count` sectors from `lba`, as `ata_format_dsm_trim_descr()`
/// does: 0xffff-sector chunks, zero entries after the last. Returns the
/// number of entries used, or `None` if `buf` is too small or not a
/// multiple of 512 bytes.
pub fn encode_trim_ranges(buf: &mut [u8], mut lba: u64, mut count: u64) -> Option<usize> {
    if buf.is_empty() || !buf.len().is_multiple_of(SECTOR_SIZE) {
        return None;
    }
    let mut used = 0;
    for entry in buf.as_chunks_mut::<8>().0 {
        let e = if count > 0 {
            let n = if count > u64::from(TRIM_MAX_RANGE) {
                TRIM_MAX_RANGE
            } else {
                count as u32
            } as u16;
            let r = TrimRange { lba, count: n };
            lba += u64::from(n);
            count -= u64::from(n);
            used += 1;
            r.encode()
        } else {
            0
        };
        *entry = e.to_le_bytes();
    }
    if count > 0 {
        return None;
    }
    Some(used)
}

/// Pages needed to describe `count` sectors
/// (`DIV_ROUND_UP(DIV_ROUND_UP(n_block, U16_MAX), ATA_MAX_TRIM_RNUM)`).
#[must_use]
pub const fn trim_pages_for(count: u64) -> u64 {
    trim_pages_of(count.div_ceil(TRIM_MAX_RANGE as u64))
}

/// Pages that hold `ranges` range entries, at least one.
pub(crate) const fn trim_pages_of(ranges: u64) -> u64 {
    let pages = ranges.div_ceil(TRIM_RANGES_PER_PAGE as u64);
    if pages == 0 { 1 } else { pages }
}

/// Decode the range entries in a TRIM payload (model side).
pub fn decode_trim_ranges(buf: &[u8]) -> impl Iterator<Item = TrimRange> + '_ {
    buf.as_chunks::<8>()
        .0
        .iter()
        .map(|c| TrimRange::decode(u64::from_le_bytes(*c)))
        .filter(|r| r.count != 0)
}

// ---------------------------------------------------------------------------
// NCQ Command Error log (log 10h)
// ---------------------------------------------------------------------------

/// What log page 10h says about the failed NCQ command
/// (`ata_eh_read_log_10h()`; ACS-3 §9.12 "NCQ Command Error log").
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NcqErrorLog {
    /// The tag of the command the device aborted.
    pub tag: u8,
    /// Its result task file (status in `command`, error in `feature`).
    pub tf: Taskfile,
    /// Bytes 14..17: sense key / code / qualifier if the device supports
    /// NCQ autosense and `ATA_SENSE` is set, else zero.
    pub sense: u32,
    /// Did the page checksum (byte 511) verify? Linux only warns.
    pub checksum_ok: bool,
}

/// The sum of all bytes: zero for a log page that arrived whole.
pub(crate) fn checksum(page: &[u8]) -> u8 {
    page.iter().fold(0, |a, b| a.wrapping_add(*b))
}

/// Set the last byte so that the [`checksum`] is zero.
pub(crate) fn seal(page: &mut [u8]) {
    if let Some((last, rest)) = page.split_last_mut() {
        *last = checksum(rest).wrapping_neg();
    }
}

impl NcqErrorLog {
    /// The bytes in use at the start of the page.
    pub(crate) const HEAD: usize = 17;

    /// Parse a 512-byte page. `None` when byte 0 bit 7 ("NQ": the error
    /// was not for a queued command) is set, which Linux reports as
    /// `-ENOENT`.
    #[must_use]
    pub fn parse(page: &[u8; SECTOR_SIZE]) -> Option<Self> {
        let (head, _) = page.split_first_chunk()?;
        Some(Self {
            checksum_ok: checksum(page) == 0,
            ..Self::from_head(head)?
        })
    }

    /// Everything but the checksum, which stays `false`.
    pub(crate) fn from_head(page: &[u8; Self::HEAD]) -> Option<Self> {
        if page[0] & 0x80 != 0 {
            return None;
        }
        let tf = Taskfile {
            command: page[2],
            feature: page[3],
            lbal: page[4],
            lbam: page[5],
            lbah: page[6],
            device: page[7],
            hob_lbal: page[8],
            hob_lbam: page[9],
            hob_lbah: page[10],
            nsect: page[12],
            hob_nsect: page[13],
            lba48: true,
            ..Taskfile::ZERO
        };
        let sense = if Status(page[2]).0 & Status::SENSE != 0 {
            u32::from(page[14]) << 16 | u32::from(page[15]) << 8 | u32::from(page[16])
        } else {
            0
        };
        Some(Self {
            tag: page[0] & 0x1f,
            tf,
            sense,
            checksum_ok: false,
        })
    }

    /// Build a page (model side) for `tag` with result `tf`; the checksum
    /// byte is computed.
    #[must_use]
    pub fn encode(tag: u8, tf: &Taskfile, not_queued: bool) -> [u8; SECTOR_SIZE] {
        let mut page = [0u8; SECTOR_SIZE];
        page[..Self::HEAD].copy_from_slice(&Self::to_head(tag, tf, not_queued));
        seal(&mut page);
        page
    }

    /// The bytes that are in use, but for the checksum.
    pub(crate) fn to_head(tag: u8, tf: &Taskfile, not_queued: bool) -> [u8; Self::HEAD] {
        let mut p = [0u8; Self::HEAD];
        p[0] = tag & 0x1f;
        if not_queued {
            p[0] |= 0x80;
        }
        p[2] = tf.command;
        p[3] = tf.feature;
        p[4] = tf.lbal;
        p[5] = tf.lbam;
        p[6] = tf.lbah;
        p[7] = tf.device;
        p[8] = tf.hob_lbal;
        p[9] = tf.hob_lbam;
        p[10] = tf.hob_lbah;
        p[12] = tf.nsect;
        p[13] = tf.hob_nsect;
        p
    }

    /// The error register of the failed command.
    #[must_use]
    pub const fn error(&self) -> AtaError {
        self.tf.error()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    #[test]
    fn rw_picks_lba28_when_it_fits() {
        let c = read_dma(0x000a_bcde, 8, true).unwrap();
        assert_eq!(c.opcode(), opcode::READ);
        assert_eq!(c.protocol, Protocol::DmaIn);
        assert!(!c.tf.lba48);
        assert_eq!(c.tf.lba(), 0x000a_bcde);
        assert_eq!(c.tf.count(), 8);
        let c = write_dma(1 << 28, 8, true).unwrap();
        assert_eq!(c.opcode(), opcode::WRITE_EXT);
        assert!(c.tf.lba48);
        assert_eq!(c.tf.lba(), 1 << 28);
        assert!(matches!(
            write_dma(1 << 28, 8, false),
            Err(Invalid::NoLba48)
        ));
        assert!(matches!(
            read_dma(0, 0x1_0000, true),
            Err(Invalid::Range { .. })
        ));
        let c = read_write_dma(0, 8, true, true, true).unwrap();
        assert_eq!(c.opcode(), opcode::WRITE_FUA_EXT);
        assert!(matches!(
            read_write_dma(0, 8, false, true, true),
            Err(Invalid::FuaRead)
        ));
        // 256 sectors is the LBA28 maximum and encodes as 0
        let c = read_dma(0, 256, true).unwrap();
        assert_eq!(c.tf.nsect, 0);
        assert_eq!(c.tf.count(), 256);
        assert_eq!(read_dma(0, 257, true).unwrap().opcode(), opcode::READ_EXT);
    }

    #[test]
    fn ncq_builders() {
        let c = read_fpdma(0x1234, 16).unwrap().with_tag(9);
        assert_eq!(c.opcode(), opcode::FPDMA_READ);
        assert_eq!(c.protocol, Protocol::Ncq);
        assert_eq!(c.tf.ncq_tag(), 9);
        assert_eq!(c.tf.ncq_count(), 16);
        assert_eq!(c.tf.lba(), 0x1234);
        let w = write_fpdma(0, 1, true).unwrap();
        assert_eq!(w.opcode(), opcode::FPDMA_WRITE);
        assert!(w.protocol.is_write());
        assert!(w.tf.device & 0x80 != 0);
        // with_tag is a no-op on non-NCQ commands
        let f = flush_cache(true).with_tag(3);
        assert_eq!(f.tf.nsect, 0);
    }

    #[test]
    fn misc_builders_match_linux() {
        let f = set_xfer_mode(xfer::UDMA_6);
        assert_eq!((f.tf.command, f.tf.feature, f.tf.nsect), (0xef, 0x03, 0x46));
        let aa = set_sata_feature(sata::FPDMA_AA, true);
        assert_eq!((aa.tf.feature, aa.tf.nsect), (0x10, 0x02));
        let r = read_log_ext(log::SATA_NCQ, 0, 1).unwrap();
        assert_eq!(
            (r.tf.command, r.tf.lbal, r.tf.lbam, r.tf.nsect),
            (0x2f, 0x10, 0, 1)
        );
        assert_eq!(r.protocol, Protocol::PioIn);
        let r = read_log_dma_ext(log::IDENTIFY_DEVICE, log::PAGE_SATA_SETTINGS as u16, 1).unwrap();
        assert_eq!((r.tf.command, r.tf.lbal, r.tf.lbam), (0x47, 0x30, 0x08));
        assert_eq!(r.protocol, Protocol::DmaIn);
        let t = dsm_trim(1).unwrap();
        assert_eq!((t.tf.command, t.tf.feature, t.tf.nsect), (0x06, 0x01, 1));
        assert_eq!(t.protocol, Protocol::DmaOut);
        assert_eq!(flush_cache(false).opcode(), 0xe7);
        assert_eq!(identify_device().opcode(), 0xec);
        assert_eq!(identify_packet_device().opcode(), 0xa1);
        let s = smart_read_data();
        assert_eq!((s.tf.feature, s.tf.lbam, s.tf.lbah), (0xd0, 0x4f, 0xc2));
        assert_eq!(opcode_name(0x60), "READ FPDMA QUEUED");
        assert_eq!(max_sectors(true), 65535);
        assert_eq!(max_sectors(false), 256);
    }

    #[test]
    fn trim_payload() {
        let mut page = [0u8; 512];
        let used = encode_trim_ranges(&mut page, 1000, 0x1_0005).unwrap();
        assert_eq!(used, 2);
        let ranges: Vec<_> = decode_trim_ranges(&page).collect();
        assert_eq!(
            ranges,
            [
                TrimRange {
                    lba: 1000,
                    count: 0xffff
                },
                TrimRange {
                    lba: 1000 + 0xffff,
                    count: 6
                }
            ]
        );
        assert_eq!(trim_pages_for(0), 1);
        assert_eq!(trim_pages_for(64 * 0xffff), 1);
        assert_eq!(trim_pages_for(64 * 0xffff + 1), 2);
        // too many ranges for one page
        assert_eq!(encode_trim_ranges(&mut page, 0, 65 * 0xffff), None);
        assert_eq!(encode_trim_ranges(&mut page[..100], 0, 1), None);
    }

    #[test]
    fn ncq_error_log_roundtrip() {
        let tf = Taskfile {
            command: 0x51,
            feature: 0x04,
            lbal: 1,
            lbam: 2,
            lbah: 3,
            hob_lbal: 4,
            hob_lbam: 5,
            hob_lbah: 6,
            nsect: 7,
            hob_nsect: 8,
            device: 0x40,
            lba48: true,
            ..Taskfile::ZERO
        };
        let page = NcqErrorLog::encode(17, &tf, false);
        let log = NcqErrorLog::parse(&page).unwrap();
        assert_eq!(log.tag, 17);
        assert_eq!(log.tf, tf);
        assert!(log.checksum_ok);
        assert!(log.error().is_aborted());
        assert_eq!(log.sense, 0);
        assert!(NcqErrorLog::parse(&NcqErrorLog::encode(0, &tf, true)).is_none());
        let mut bad = page;
        bad[100] ^= 1;
        assert!(!NcqErrorLog::parse(&bad).unwrap().checksum_ok);
    }

    proptest! {
        #[test]
        fn trim_ranges_cover_exactly(lba in 0u64..(1 << 47), count in 0u64..(4 * 64 * 0xffff)) {
            let pages = trim_pages_for(count) as usize;
            let mut buf = vec![0u8; pages * 512];
            let used = encode_trim_ranges(&mut buf, lba, count).unwrap();
            let ranges: Vec<_> = decode_trim_ranges(&buf).collect();
            prop_assert_eq!(ranges.len(), used);
            let mut next = lba;
            let mut total = 0u64;
            for r in &ranges {
                prop_assert_eq!(r.lba, next);
                next += u64::from(r.count);
                total += u64::from(r.count);
            }
            prop_assert_eq!(total, count);
        }

        #[test]
        fn trim_range_roundtrip(lba in 0u64..(1 << 48), count: u16) {
            let r = TrimRange { lba, count };
            prop_assert_eq!(TrimRange::decode(r.encode()), r);
        }

        #[test]
        fn rw_dma_roundtrip(block in 0u64..(1 << 48), n in 1u32..=65535, write: bool) {
            let c = read_write_dma(block, n, write, false, true).unwrap();
            prop_assert_eq!(c.tf.lba(), block);
            prop_assert_eq!(c.tf.count(), n);
            prop_assert_eq!(c.protocol.is_write(), write);
        }
    }
}
