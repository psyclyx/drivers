//! Discovery through the controller's own LUN: CISS REPORT LOGICAL /
//! PHYSICAL LUNS and the BMIC commands (`pqi_build_raid_path_request()`),
//! the lists and structures they return, and the CISS 8-byte addressing
//! (`scsi3addr`) with Linux's bus/target/LUN assignment
//! (`pqi_assign_bus_target_lun()`, `pqi_update_scsi_devices()`).

use hw::ByteSource;
use scsi::{Cdb, opcode};

use crate::wire::iu::{Direction, PQI_DRIVER_NONBLOCKABLE_REQUEST, RaidRequest};

/// `CISS_READ`.
pub const CISS_READ: u8 = 0xc0;
/// `CISS_REPORT_LOG`.
pub const CISS_REPORT_LOG: u8 = 0xc2;
/// `CISS_REPORT_PHYS`.
pub const CISS_REPORT_PHYS: u8 = 0xc3;
/// `CISS_GET_RAID_MAP`.
pub const CISS_GET_RAID_MAP: u8 = 0xc8;
/// `BMIC_IDENTIFY_CONTROLLER`.
pub const BMIC_IDENTIFY_CONTROLLER: u8 = 0x11;
/// `BMIC_IDENTIFY_PHYSICAL_DEVICE`.
pub const BMIC_IDENTIFY_PHYSICAL_DEVICE: u8 = 0x15;
/// `BMIC_READ`.
pub const BMIC_READ: u8 = 0x26;
/// `BMIC_WRITE`.
pub const BMIC_WRITE: u8 = 0x27;
/// `BMIC_SENSE_FEATURE`.
pub const BMIC_SENSE_FEATURE: u8 = 0x61;
/// `BMIC_SENSE_SUBSYSTEM_INFORMATION`.
pub const BMIC_SENSE_SUBSYSTEM_INFORMATION: u8 = 0x66;
/// `BMIC_WRITE_HOST_WELLNESS`.
pub const BMIC_WRITE_HOST_WELLNESS: u8 = 0xa5;
/// `BMIC_FLUSH_CACHE`.
pub const BMIC_FLUSH_CACHE: u8 = 0xc2;
/// `BMIC_SET_DIAG_OPTIONS`.
pub const BMIC_SET_DIAG_OPTIONS: u8 = 0xf4;
/// `BMIC_SENSE_DIAG_OPTIONS`.
pub const BMIC_SENSE_DIAG_OPTIONS: u8 = 0xf5;
/// `PQI_FETCH_PTRAID_DATA` (`pqi_set_diag_rescan()`).
pub const PQI_FETCH_PTRAID_DATA: u32 = 1 << 31;

/// `CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_2`.
pub const CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_2: u8 = 0x2;
/// `CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_4`.
pub const CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_4: u8 = 0x4;
/// `CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_MASK`.
pub const CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_MASK: u8 = 0xf;
/// `CISS_REPORT_LOG_FLAG_DRIVE_TYPE_MIX`.
pub const CISS_REPORT_LOG_FLAG_DRIVE_TYPE_MIX: u8 = 1 << 6;
/// `CISS_REPORT_PHYS_DEV_FLAG_AIO_ENABLED`.
pub const CISS_REPORT_PHYS_DEV_FLAG_AIO_ENABLED: u8 = 0x8;

/// `SA_DEVICE_TYPE_SATA`.
pub const SA_DEVICE_TYPE_SATA: u8 = 0x1;
/// `SA_DEVICE_TYPE_SAS`.
pub const SA_DEVICE_TYPE_SAS: u8 = 0x2;
/// `SA_DEVICE_TYPE_EXPANDER_SMP`.
pub const SA_DEVICE_TYPE_EXPANDER_SMP: u8 = 0x5;
/// `SA_DEVICE_TYPE_SES`.
pub const SA_DEVICE_TYPE_SES: u8 = 0x6;
/// `SA_DEVICE_TYPE_CONTROLLER`.
pub const SA_DEVICE_TYPE_CONTROLLER: u8 = 0x7;
/// `SA_DEVICE_TYPE_NVME`.
pub const SA_DEVICE_TYPE_NVME: u8 = 0x9;

/// `PQI_PHYSICAL_DEVICE_BUS`.
pub const PQI_PHYSICAL_DEVICE_BUS: u8 = 0;
/// `PQI_RAID_VOLUME_BUS`.
pub const PQI_RAID_VOLUME_BUS: u8 = 1;
/// `PQI_HBA_BUS`.
pub const PQI_HBA_BUS: u8 = 2;
/// `PQI_EXTERNAL_RAID_VOLUME_BUS`.
pub const PQI_EXTERNAL_RAID_VOLUME_BUS: u8 = 3;
/// `PQI_PHYSICAL_DISK_DEFAULT_MAX_QUEUE_DEPTH`.
pub const PQI_PHYSICAL_DISK_DEFAULT_MAX_QUEUE_DEPTH: u16 = 27;

/// A device's 8-byte CISS address (`scsi3addr`, `lun_number` of a RAID
/// path IU).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct LunAddr(pub [u8; 8]);

impl LunAddr {
    /// `RAID_CTLR_LUNID`: the controller itself.
    pub const CONTROLLER: Self = Self([0; 8]);

    /// `pqi_is_hba_lunid()`.
    #[inline]
    #[must_use]
    pub const fn is_controller(&self) -> bool {
        u64::from_le_bytes(self.0) == 0
    }
    /// `pqi_is_external_raid_addr()`.
    #[inline]
    #[must_use]
    pub const fn is_external_raid(&self) -> bool {
        self.0[2] != 0
    }
    /// `MASKED_DEVICE()`: hidden from the host.
    #[inline]
    #[must_use]
    pub const fn is_masked(&self) -> bool {
        self.0[3] & 0xc0 != 0
    }
    /// `CISS_GET_DRIVE_NUMBER()`: the BMIC device index of a physical
    /// device (`((bus - 1) << 8) + target`, in 16 bits as the CDB takes it).
    #[inline]
    #[must_use]
    pub const fn drive_number(&self) -> u16 {
        (((self.0[7] & 0x3f) as u16).wrapping_sub(1) << 8).wrapping_add(self.0[6] as u16)
    }
    /// `get_unaligned_le32(scsi3addr)`.
    #[inline]
    #[must_use]
    pub const fn lunid(&self) -> u32 {
        u32::from_le_bytes([self.0[0], self.0[1], self.0[2], self.0[3]])
    }
    /// The address as one integer (for tables keyed on it).
    #[inline]
    #[must_use]
    pub const fn as_u64(&self) -> u64 {
        u64::from_le_bytes(self.0)
    }
}

/// A command to the controller's own LUN or a discovery INQUIRY, as
/// `pqi_build_raid_path_request()` builds it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControlCmd {
    /// INQUIRY, standard or a VPD page.
    Inquiry {
        /// The VPD page, if any.
        vpd: Option<u8>,
    },
    /// CISS REPORT LOGICAL LUNS with `flags` (`ciss_report_log_flags`).
    ReportLogical {
        /// CDB byte 1.
        flags: u8,
    },
    /// CISS REPORT PHYSICAL LUNS in an extended format
    /// ([`CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_2`] or `_4`).
    ReportPhysical {
        /// CDB byte 1.
        format: u8,
    },
    /// CISS GET RAID MAP.
    GetRaidMap,
    /// BMIC FLUSH CACHE (`SA_FLUSH_CACHE`): non-blockable, data out.
    FlushCache,
    /// A BMIC read (`BMIC_IDENTIFY_CONTROLLER`, `BMIC_SENSE_SUBSYSTEM_INFORMATION`,
    /// `BMIC_SENSE_FEATURE`, `BMIC_SENSE_DIAG_OPTIONS`) or
    /// `BMIC_IDENTIFY_PHYSICAL_DEVICE` of drive `index`.
    BmicRead {
        /// The BMIC command.
        cmd: u8,
        /// `bmic_device_index` (identify physical device), else 0.
        index: u16,
    },
    /// A BMIC write (`BMIC_WRITE_HOST_WELLNESS`, `BMIC_SET_DIAG_OPTIONS`).
    BmicWrite {
        /// The BMIC command.
        cmd: u8,
    },
}

impl ControlCmd {
    /// The RAID path request to `lun` for a buffer of `len` bytes.
    #[must_use]
    pub fn request(&self, lun: LunAddr, len: u32) -> RaidRequest {
        let mut cdb = [0u8; 16];
        let mut cdb_len = len;
        let mut flags = 0;
        let dir = match *self {
            Self::Inquiry { vpd } => {
                cdb[0] = opcode::INQUIRY;
                if let Some(p) = vpd {
                    cdb[1] = 1;
                    cdb[2] = p;
                }
                cdb[4] = cdb_len as u8;
                Direction::Read
            }
            Self::ReportLogical { flags: f } => {
                cdb[0] = CISS_REPORT_LOG;
                cdb[1] = f;
                cdb[6..10].copy_from_slice(&cdb_len.to_be_bytes());
                Direction::Read
            }
            Self::ReportPhysical { format } => {
                cdb[0] = CISS_REPORT_PHYS;
                cdb[1] = format;
                cdb[6..10].copy_from_slice(&cdb_len.to_be_bytes());
                Direction::Read
            }
            Self::GetRaidMap => {
                cdb[0] = CISS_READ;
                cdb[1] = CISS_GET_RAID_MAP;
                cdb[6..10].copy_from_slice(&cdb_len.to_be_bytes());
                Direction::Read
            }
            Self::FlushCache => {
                flags = PQI_DRIVER_NONBLOCKABLE_REQUEST;
                cdb[0] = BMIC_WRITE;
                cdb[6] = BMIC_FLUSH_CACHE;
                cdb[7..9].copy_from_slice(&(cdb_len as u16).to_be_bytes());
                Direction::Write
            }
            Self::BmicRead { cmd, index } => {
                if cmd == BMIC_SENSE_DIAG_OPTIONS {
                    cdb_len = 0;
                }
                cdb[0] = BMIC_READ;
                cdb[6] = cmd;
                cdb[7..9].copy_from_slice(&(cdb_len as u16).to_be_bytes());
                if cmd == BMIC_IDENTIFY_PHYSICAL_DEVICE {
                    cdb[2] = index as u8;
                    cdb[9] = (index >> 8) as u8;
                }
                Direction::Read
            }
            Self::BmicWrite { cmd } => {
                if cmd == BMIC_SET_DIAG_OPTIONS {
                    cdb_len = 0;
                }
                cdb[0] = BMIC_WRITE;
                cdb[6] = cmd;
                cdb[7..9].copy_from_slice(&(cdb_len as u16).to_be_bytes());
                Direction::Write
            }
        };
        RaidRequest {
            lun,
            ml_lun: 0,
            cdb: Cdb {
                bytes: cdb,
                len: 16,
            },
            direction: dir,
            buffer_length: len,
            high_priority: false,
            timeout: 0,
            driver_flags: flags,
        }
    }
}

/// `sizeof(struct report_lun_header)`.
pub const REPORT_LUN_HEADER_BYTES: usize = 8;

/// Which list a REPORT LUNS answer is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReportFormat {
    /// `struct report_log_lun`: 24-byte entries.
    Logical,
    /// `struct report_phys_lun_8byte_wwid` (extended format 2): 24 bytes.
    Physical8,
    /// `struct report_phys_lun_16byte_wwid` (extended format 4): 32 bytes.
    Physical16,
}

impl ReportFormat {
    /// Bytes per entry.
    #[must_use]
    pub const fn entry_bytes(self) -> usize {
        match self {
            Self::Logical | Self::Physical8 => 24,
            Self::Physical16 => 32,
        }
    }
}

/// One entry of a REPORT LUNS list.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LunEntry {
    /// `lunid`.
    pub addr: LunAddr,
    /// What the list says about it.
    pub kind: DeviceKind,
}

/// A device as the lists describe it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeviceKind {
    /// A logical volume (or the controller, address all zeros, which
    /// Linux appends to the logical list).
    Logical {
        /// `volume_id`.
        volume_id: [u8; 16],
    },
    /// A physical device.
    Physical {
        /// The WWID (8-byte format: the first 8 bytes, the rest zero).
        wwid: [u8; 16],
        /// `device_type` (`SA_DEVICE_TYPE_*`).
        device_type: u8,
        /// `device_flags`.
        device_flags: u8,
        /// `lun_count`.
        lun_count: u8,
        /// `aio_handle`.
        aio_handle: u32,
    },
}

/// A REPORT LUNS answer in a caller buffer.
#[derive(Debug, Clone, Copy)]
pub struct LunList<'a, B: ?Sized> {
    buf: &'a B,
    format: ReportFormat,
}

impl<'a, B: ByteSource + ?Sized> LunList<'a, B> {
    /// A list in `buf` (header included).
    #[must_use]
    pub const fn new(buf: &'a B, format: ReportFormat) -> Self {
        Self { buf, format }
    }
    /// `header.list_length`: bytes of entries the controller has.
    #[must_use]
    pub fn list_length(&self) -> u32 {
        if self.buf.len() < REPORT_LUN_HEADER_BYTES {
            return 0;
        }
        u32::from_be_bytes(self.buf.array_at(0))
    }
    /// `header.flags`.
    #[must_use]
    pub fn flags(&self) -> u8 {
        if self.buf.len() < REPORT_LUN_HEADER_BYTES {
            return 0;
        }
        self.buf.u8_at(4)
    }
    /// Entries the controller reported.
    #[must_use]
    pub fn reported(&self) -> usize {
        self.list_length() as usize / self.format.entry_bytes()
    }
    /// Entries present in the buffer (the reported ones that fit).
    #[must_use]
    pub fn len(&self) -> usize {
        let room =
            self.buf.len().saturating_sub(REPORT_LUN_HEADER_BYTES) / self.format.entry_bytes();
        self.reported().min(room)
    }
    /// No entries?
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// The controller had more than the buffer holds (Linux re-issues with
    /// a larger allocation; the caller may).
    #[must_use]
    pub fn truncated(&self) -> bool {
        self.len() < self.reported()
    }
    /// Entry `i` (`i < len()`).
    #[must_use]
    pub fn get(&self, i: usize) -> LunEntry {
        let at = REPORT_LUN_HEADER_BYTES + i * self.format.entry_bytes();
        let b = self.buf;
        let addr = LunAddr(b.array_at(at));
        let kind = match self.format {
            ReportFormat::Logical => DeviceKind::Logical {
                volume_id: b.array_at(at + 8),
            },
            ReportFormat::Physical8 => {
                let mut wwid = [0u8; 16];
                b.read_into(at + 8, &mut wwid[..8]);
                DeviceKind::Physical {
                    wwid,
                    device_type: b.u8_at(at + 16),
                    device_flags: b.u8_at(at + 17),
                    lun_count: b.u8_at(at + 18),
                    aio_handle: b.u32_at(at + 20),
                }
            }
            ReportFormat::Physical16 => DeviceKind::Physical {
                wwid: b.array_at(at + 8),
                device_type: b.u8_at(at + 24),
                device_flags: b.u8_at(at + 25),
                lun_count: b.u8_at(at + 26),
                aio_handle: b.u32_at(at + 28),
            },
        };
        LunEntry { addr, kind }
    }
    /// The entries.
    pub fn iter(&self) -> impl Iterator<Item = LunEntry> + '_ {
        (0..self.len()).map(|i| self.get(i))
    }
}

/// The format a physical list came back in (`pqi_report_phys_luns()`):
/// with RPL extended formats 4/5 enabled the firmware may still answer in
/// format 2; anything else is refused.
#[must_use]
pub const fn physical_format(flags: u8, asked_4: bool) -> Option<ReportFormat> {
    if !asked_4 {
        return Some(ReportFormat::Physical8);
    }
    match flags & CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_MASK {
        CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_4 => Some(ReportFormat::Physical16),
        CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_2 => Some(ReportFormat::Physical8),
        _ => None,
    }
}

/// A device Linux would expose, with the address the mid-layer sees.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Device {
    /// The CISS address (`lun_number` of its RAID path IUs).
    pub addr: LunAddr,
    /// From the list.
    pub kind: DeviceKind,
    /// `PQI_*_BUS`.
    pub bus: u8,
    /// Target (physical devices: 0, the SAS transport assigns it).
    pub target: u32,
    /// LUN.
    pub lun: u32,
}

impl Device {
    /// `pqi_update_scsi_devices()`'s filter and `pqi_assign_bus_target_lun()`:
    /// `None` for a masked physical device or a RAID controller other than
    /// this one.
    #[must_use]
    pub const fn from_entry(e: LunEntry) -> Option<Self> {
        let lunid = e.addr.lunid();
        match e.kind {
            DeviceKind::Physical { device_type, .. } => {
                if e.addr.is_masked()
                    || (device_type == SA_DEVICE_TYPE_CONTROLLER && !e.addr.is_controller())
                {
                    return None;
                }
                if e.addr.is_controller() {
                    return Some(Self {
                        addr: e.addr,
                        kind: e.kind,
                        bus: PQI_HBA_BUS,
                        target: 0,
                        lun: lunid & 0x3fff,
                    });
                }
                Some(Self {
                    addr: e.addr,
                    kind: e.kind,
                    bus: PQI_PHYSICAL_DEVICE_BUS,
                    target: 0,
                    lun: 0,
                })
            }
            DeviceKind::Logical { .. } => {
                let (bus, target, lun) = if e.addr.is_controller() {
                    (PQI_HBA_BUS, 0, lunid & 0x3fff)
                } else if e.addr.is_external_raid() {
                    (
                        PQI_EXTERNAL_RAID_VOLUME_BUS,
                        (lunid >> 16) & 0x3fff,
                        lunid & 0xff,
                    )
                } else {
                    (PQI_RAID_VOLUME_BUS, 0, lunid & 0x3fff)
                };
                Some(Self {
                    addr: e.addr,
                    kind: e.kind,
                    bus,
                    target,
                    lun,
                })
            }
        }
    }
    /// Is this the controller itself?
    #[must_use]
    pub const fn is_controller(&self) -> bool {
        self.addr.is_controller()
    }
    /// A logical volume (or the controller)?
    #[must_use]
    pub const fn is_logical(&self) -> bool {
        matches!(self.kind, DeviceKind::Logical { .. })
    }
    /// The drive's AIO handle, when the list marks it AIO-enabled
    /// (`CISS_REPORT_PHYS_DEV_FLAG_AIO_ENABLED` and a non-zero handle).
    #[must_use]
    pub const fn aio_handle(&self) -> Option<u32> {
        match self.kind {
            DeviceKind::Physical {
                device_flags,
                aio_handle,
                ..
            } if device_flags & CISS_REPORT_PHYS_DEV_FLAG_AIO_ENABLED != 0 && aio_handle != 0 => {
                Some(aio_handle)
            }
            _ => None,
        }
    }
    /// `sas_address = get_unaligned_be64(&wwid[0])` (physical devices).
    #[must_use]
    pub fn sas_address(&self) -> u64 {
        match self.kind {
            DeviceKind::Physical { wwid, .. } => u64::from_be_bytes([
                wwid[0], wwid[1], wwid[2], wwid[3], wwid[4], wwid[5], wwid[6], wwid[7],
            ]),
            DeviceKind::Logical { .. } => 0,
        }
    }
}

/// `sizeof(struct bmic_identify_controller)`.
pub const IDENTIFY_CONTROLLER_BYTES: usize = 357;
/// `BMIC_IDENTIFY_EXTRA_FLAGS_LONG_FW_VERSION_SUPPORTED`.
pub const BMIC_IDENTIFY_EXTRA_FLAGS_LONG_FW_VERSION_SUPPORTED: u32 = 0x2000_0000;

/// `struct bmic_identify_controller`: what `pqi_get_ctrl_product_details()`
/// keeps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IdentifyController {
    /// `configured_logical_drive_count`.
    pub logical_drives: u8,
    /// `firmware_version_short`.
    pub firmware_short: [u8; 4],
    /// `firmware_build_number`.
    pub build: u16,
    /// `vendor_id`.
    pub vendor: [u8; 8],
    /// `product_id`.
    pub product: [u8; 16],
    /// `extra_controller_flags`.
    pub extra_flags: u32,
    /// `controller_mode`.
    pub mode: u8,
    /// `firmware_version_long`.
    pub firmware_long: [u8; 32],
}

impl IdentifyController {
    /// Decode.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            logical_drives: b.u8_at(0),
            firmware_short: b.array_at(5),
            build: b.u16_at(190),
            vendor: b.array_at(200),
            product: b.array_at(208),
            extra_flags: b.u32_at(286),
            mode: b.u8_at(292),
            firmware_long: b.array_at(325),
        }
    }
    /// Encode (for the model).
    #[must_use]
    pub fn encode(&self) -> [u8; IDENTIFY_CONTROLLER_BYTES] {
        let mut b = [0u8; IDENTIFY_CONTROLLER_BYTES];
        b[0] = self.logical_drives;
        b[5..9].copy_from_slice(&self.firmware_short);
        b[190..192].copy_from_slice(&self.build.to_le_bytes());
        b[200..208].copy_from_slice(&self.vendor);
        b[208..224].copy_from_slice(&self.product);
        b[286..290].copy_from_slice(&self.extra_flags.to_le_bytes());
        b[292] = self.mode;
        b[325..357].copy_from_slice(&self.firmware_long);
        b
    }
    /// The long firmware version is valid
    /// (`BMIC_IDENTIFY_EXTRA_FLAGS_LONG_FW_VERSION_SUPPORTED`).
    #[must_use]
    pub const fn long_version(&self) -> bool {
        self.extra_flags & BMIC_IDENTIFY_EXTRA_FLAGS_LONG_FW_VERSION_SUPPORTED != 0
    }
}

/// `sizeof(struct bmic_sense_subsystem_info)`.
pub const SENSE_SUBSYSTEM_BYTES: usize = 60;
/// Where `ctrl_serial_number` is in it.
pub const SUBSYSTEM_SERIAL_OFFSET: usize = 44;

/// `sizeof(struct bmic_identify_physical_device)`.
pub const IDENTIFY_PHYSICAL_BYTES: usize = 2560;

/// `struct bmic_identify_physical_device`: what
/// `pqi_get_physical_device_info()` keeps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IdentifyPhysical {
    /// `block_size`.
    pub block_size: u16,
    /// `total_blocks`.
    pub total_blocks: u32,
    /// `model` (vendor in bytes 0..8, model in 8..24).
    pub model: [u8; 40],
    /// `phys_box_on_bus`.
    pub box_on_bus: u8,
    /// `phys_bay_in_box`.
    pub bay: u8,
    /// `device_type`.
    pub device_type: u8,
    /// `big_total_block_count`.
    pub big_total_blocks: u64,
    /// `box_index`.
    pub box_index: u8,
    /// `extra_physical_drive_flags`.
    pub extra_flags: u16,
    /// `active_path_number`.
    pub active_path: u8,
    /// `redundant_path_present_map`.
    pub path_map: u8,
    /// `multi_lun_device_lun_count`.
    pub lun_count: u8,
    /// `current_queue_depth_limit`.
    pub queue_depth_limit: u16,
    /// `misc_drive_flags`.
    pub misc_flags: u32,
}

/// `PQI_DEVICE_ERASE_IN_PROGRESS`.
pub const PQI_DEVICE_ERASE_IN_PROGRESS: u16 = 0x10;
/// `PQI_DEVICE_NCQ_PRIO_SUPPORTED`.
pub const PQI_DEVICE_NCQ_PRIO_SUPPORTED: u32 = 0x01;

impl IdentifyPhysical {
    /// Decode.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            block_size: b.u16_at(2),
            total_blocks: b.u32_at(4),
            model: b.array_at(12),
            box_on_bus: b.u8_at(114),
            bay: b.u8_at(115),
            device_type: b.u8_at(120),
            big_total_blocks: b.u64_at(122),
            box_index: b.u8_at(1220),
            extra_flags: b.u16_at(1222),
            active_path: b.u8_at(1738),
            path_map: b.u8_at(1736),
            lun_count: b.u8_at(1763),
            queue_depth_limit: b.u16_at(1796),
            misc_flags: b.u32_at(1932),
        }
    }
    /// Encode into a 2560-byte buffer (for the model).
    pub fn encode_into(&self, b: &mut [u8]) {
        b[2..4].copy_from_slice(&self.block_size.to_le_bytes());
        b[4..8].copy_from_slice(&self.total_blocks.to_le_bytes());
        b[12..52].copy_from_slice(&self.model);
        b[114] = self.box_on_bus;
        b[115] = self.bay;
        b[120] = self.device_type;
        b[122..130].copy_from_slice(&self.big_total_blocks.to_le_bytes());
        b[1220] = self.box_index;
        b[1222..1224].copy_from_slice(&self.extra_flags.to_le_bytes());
        b[1736] = self.path_map;
        b[1738] = self.active_path;
        b[1763] = self.lun_count;
        b[1796..1798].copy_from_slice(&self.queue_depth_limit.to_le_bytes());
        b[1932..1936].copy_from_slice(&self.misc_flags.to_le_bytes());
    }
    /// `pqi_keep_device_offline()`: a sanitize is running.
    #[must_use]
    pub const fn erase_in_progress(&self) -> bool {
        self.extra_flags & PQI_DEVICE_ERASE_IN_PROGRESS != 0
    }
    /// `ncq_prio_support`.
    #[must_use]
    pub const fn ncq_prio(&self) -> bool {
        (self.misc_flags >> 16) & PQI_DEVICE_NCQ_PRIO_SUPPORTED != 0
    }
    /// `device->lun_count` (`pqi_get_device_info()`: at least 1).
    #[must_use]
    pub const fn luns(&self) -> u8 {
        if self.lun_count == 0 {
            1
        } else {
            self.lun_count
        }
    }
}

#[cfg(test)]
#[allow(clippy::many_single_char_names)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn cdbs_are_linuxs() {
        let r = ControlCmd::ReportPhysical {
            format: CISS_REPORT_PHYS_FLAG_EXTENDED_FORMAT_2,
        }
        .request(LunAddr::CONTROLLER, 0x1008);
        assert_eq!(r.cdb.bytes[..10], [0xc3, 2, 0, 0, 0, 0, 0, 0, 0x10, 0x08]);
        assert_eq!(r.direction, Direction::Read);
        let f = ControlCmd::FlushCache.request(LunAddr::CONTROLLER, 32);
        assert_eq!(f.cdb.bytes[..9], [0x27, 0, 0, 0, 0, 0, 0xc2, 0, 32]);
        assert_eq!(f.driver_flags, PQI_DRIVER_NONBLOCKABLE_REQUEST);
        let i = ControlCmd::BmicRead {
            cmd: BMIC_IDENTIFY_PHYSICAL_DEVICE,
            index: 0x0102,
        }
        .request(LunAddr::CONTROLLER, 2560);
        assert_eq!(i.cdb.bytes[..10], [0x26, 0, 2, 0, 0, 0, 0x15, 0x0a, 0, 1]);
        let d = ControlCmd::BmicRead {
            cmd: BMIC_SENSE_DIAG_OPTIONS,
            index: 0,
        }
        .request(LunAddr::CONTROLLER, 4);
        assert_eq!(d.cdb.bytes[7..9], [0, 0]);
        assert_eq!(d.buffer_length, 4);
        let q = ControlCmd::Inquiry { vpd: Some(0x83) }.request(LunAddr([1; 8]), 64);
        assert_eq!(q.cdb.bytes[..5], [0x12, 1, 0x83, 0, 64]);
    }

    #[test]
    fn identify_layouts() {
        let c = IdentifyController {
            logical_drives: 2,
            firmware_short: *b"1.00",
            build: 77,
            vendor: *b"Adaptec ",
            product: *b"SmartRAID 3154  ",
            extra_flags: BMIC_IDENTIFY_EXTRA_FLAGS_LONG_FW_VERSION_SUPPORTED,
            mode: 0,
            firmware_long: [b'x'; 32],
        };
        assert_eq!(IdentifyController::parse(&c.encode()[..]), c);
        assert!(c.long_version());
        let p = IdentifyPhysical {
            block_size: 512,
            total_blocks: 1000,
            model: [b'm'; 40],
            box_on_bus: 1,
            bay: 3,
            device_type: SA_DEVICE_TYPE_SAS,
            big_total_blocks: 1 << 40,
            box_index: 4,
            extra_flags: PQI_DEVICE_ERASE_IN_PROGRESS,
            active_path: 0,
            path_map: 1,
            lun_count: 0,
            queue_depth_limit: 64,
            misc_flags: 1 << 16,
        };
        let mut b = std::vec![0u8; IDENTIFY_PHYSICAL_BYTES];
        p.encode_into(&mut b);
        assert_eq!(IdentifyPhysical::parse(&b[..]), p);
        assert!(p.erase_in_progress() && p.ncq_prio());
        assert_eq!(p.luns(), 1);
    }

    fn list(format: ReportFormat, entries: &[[u8; 32]], flags: u8) -> Vec<u8> {
        let e = format.entry_bytes();
        let mut b = std::vec![0u8; 8];
        b[..4].copy_from_slice(&((entries.len() * e) as u32).to_be_bytes());
        b[4] = flags;
        for x in entries {
            b.extend_from_slice(&x[..e]);
        }
        b
    }

    #[test]
    fn lists_and_bus_target_lun() {
        // A logical volume (lunid 0x4000_0001), the controller, an
        // external volume.
        let mut lv = [0u8; 32];
        lv[..4].copy_from_slice(&0x4000_0001u32.to_le_bytes());
        lv[8] = 0xaa;
        let ctl = [0u8; 32];
        let mut ext = [0u8; 32];
        ext[..4].copy_from_slice(&0x0005_0103u32.to_le_bytes());
        let b = list(ReportFormat::Logical, &[lv, ctl, ext], 0);
        let l = LunList::new(&b[..], ReportFormat::Logical);
        assert_eq!(l.len(), 3);
        let d: Vec<_> = l.iter().map(|e| Device::from_entry(e).unwrap()).collect();
        assert_eq!(
            (d[0].bus, d[0].target, d[0].lun),
            (PQI_RAID_VOLUME_BUS, 0, 1)
        );
        assert_eq!((d[1].bus, d[1].lun), (PQI_HBA_BUS, 0));
        assert!(d[1].is_controller());
        assert_eq!(
            (d[2].bus, d[2].target, d[2].lun),
            (PQI_EXTERNAL_RAID_VOLUME_BUS, 5, 3)
        );
        // Physical: an AIO drive, a masked one, a foreign controller.
        let mut p = [0u8; 32];
        p[6] = 4;
        p[7] = 1;
        p[8..16].copy_from_slice(&0x5000_c500_1234_5678u64.to_be_bytes());
        p[16] = SA_DEVICE_TYPE_SAS;
        p[17] = CISS_REPORT_PHYS_DEV_FLAG_AIO_ENABLED;
        p[20..24].copy_from_slice(&0x55u32.to_le_bytes());
        let mut masked = p;
        masked[3] = 0xc0;
        let mut ctl2 = p;
        ctl2[16] = SA_DEVICE_TYPE_CONTROLLER;
        let b = list(ReportFormat::Physical8, &[p, masked, ctl2], 2);
        let l = LunList::new(&b[..], ReportFormat::Physical8);
        let d: Vec<_> = l.iter().filter_map(Device::from_entry).collect();
        assert_eq!(d.len(), 1);
        assert_eq!(d[0].aio_handle(), Some(0x55));
        assert_eq!(d[0].sas_address(), 0x5000_c500_1234_5678);
        assert_eq!(d[0].addr.drive_number(), 4);
        assert_eq!(physical_format(4, true), Some(ReportFormat::Physical16));
        assert_eq!(physical_format(2, true), Some(ReportFormat::Physical8));
        assert_eq!(physical_format(3, true), None);
    }

    proptest! {
        /// A list never yields more entries than the buffer holds, whatever
        /// length the header claims.
        #[test]
        fn lists_are_bounded(len: u32, extra in 0usize..200) {
            let mut b = std::vec![0u8; 8 + extra];
            b[..4].copy_from_slice(&len.to_be_bytes());
            for f in [ReportFormat::Logical, ReportFormat::Physical8, ReportFormat::Physical16] {
                let l = LunList::new(&b[..], f);
                prop_assert!(8 + l.len() * f.entry_bytes() <= b.len());
                prop_assert_eq!(l.iter().count(), l.len());
                prop_assert_eq!(l.truncated(), l.len() < (len as usize / f.entry_bytes()));
            }
        }
    }
}
