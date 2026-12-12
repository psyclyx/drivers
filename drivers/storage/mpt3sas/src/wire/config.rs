//! Configuration requests and the pages this driver reads
//! (`mpi2_cnfg.h`, `mpt3sas_config.c`): IOC Page 8, SAS IO Unit Page 0
//! and SAS Device Page 0.
//!
//! A page is read in two steps, as `_config_request()` does: a
//! `PAGE_HEADER` action (no buffer) whose reply gives the page's length,
//! then `PAGE_READ_CURRENT` with that header and one MPI simple element
//! for the buffer.

use hw::{ByteSource, Segment};

use mpi2::function;
use mpi2::sge::{MPI_SGE_BYTES, mpi, mpi_simple};

use super::{IocStatus, get8, get16, get32, get64, put16, put32, put64};

/// Bytes of `MPI2_CONFIG_REQUEST`.
pub const CONFIG_REQUEST_BYTES: usize = 0x1c + MPI_SGE_BYTES;
/// Bytes of `MPI2_CONFIG_REPLY`.
pub const CONFIG_REPLY_BYTES: usize = 0x18;
/// Offset of `PageBufferSGE`.
pub const PAGE_BUFFER_SGE: usize = 0x1c;

/// `MPI2_CONFIG_ACTION_*`.
pub mod action {
    /// `MPI2_CONFIG_ACTION_PAGE_HEADER`.
    pub const PAGE_HEADER: u8 = 0x00;
    /// `MPI2_CONFIG_ACTION_PAGE_READ_CURRENT`.
    pub const PAGE_READ_CURRENT: u8 = 0x01;
}

/// `MPI2_CONFIG_PAGETYPE_IOC`.
pub const PAGETYPE_IOC: u8 = 0x01;
/// `MPI2_CONFIG_PAGETYPE_EXTENDED`.
pub const PAGETYPE_EXTENDED: u8 = 0x0f;
/// `MPI2_CONFIG_PAGETYPE_MASK`.
pub const PAGETYPE_MASK: u8 = 0x0f;
/// `MPI2_CONFIG_EXTPAGETYPE_SAS_IO_UNIT`.
pub const EXTPAGETYPE_SAS_IO_UNIT: u8 = 0x10;
/// `MPI2_CONFIG_EXTPAGETYPE_SAS_DEVICE`.
pub const EXTPAGETYPE_SAS_DEVICE: u8 = 0x12;
/// `MPI2_SAS_DEVICE_PGAD_FORM_GET_NEXT_HANDLE`.
pub const SAS_DEVICE_PGAD_FORM_GET_NEXT_HANDLE: u32 = 0x0000_0000;
/// `MPI2_SAS_DEVICE_PGAD_FORM_HANDLE`.
pub const SAS_DEVICE_PGAD_FORM_HANDLE: u32 = 0x2000_0000;

/// A page this driver reads, with the header fields its request carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Page {
    /// IOC Page 8 (`mpt3sas_config_get_ioc_pg8()`).
    Ioc8,
    /// SAS IO Unit Page 0 (`mpt3sas_config_get_sas_iounit_pg0()`).
    SasIoUnit0,
    /// SAS Device Page 0 (`mpt3sas_config_get_sas_device_pg0()`).
    SasDevice0,
}

impl Page {
    /// `(PageType, PageNumber, PageVersion, ExtPageType)`.
    #[inline]
    #[must_use]
    pub const fn id(self) -> (u8, u8, u8, u8) {
        match self {
            // linux: MPI2_IOCPAGE8_PAGEVERSION
            Self::Ioc8 => (PAGETYPE_IOC, 8, 0x00, 0),
            // linux: MPI2_SASIOUNITPAGE0_PAGEVERSION
            Self::SasIoUnit0 => (PAGETYPE_EXTENDED, 0, 0x05, EXTPAGETYPE_SAS_IO_UNIT),
            // linux: MPI2_SASDEVICE0_PAGEVERSION
            Self::SasDevice0 => (PAGETYPE_EXTENDED, 0, 0x09, EXTPAGETYPE_SAS_DEVICE),
        }
    }
    /// Is it an extended page?
    #[inline]
    #[must_use]
    pub const fn is_extended(self) -> bool {
        self.id().0 == PAGETYPE_EXTENDED
    }
}

/// `MPI2_CONFIG_PAGE_HEADER` plus the extended header's two fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PageHeader {
    /// `PageVersion`.
    pub version: u8,
    /// `PageLength`, in dwords (zero for extended pages).
    pub length: u8,
    /// `PageNumber`.
    pub number: u8,
    /// `PageType`.
    pub page_type: u8,
    /// `ExtPageLength`, in dwords.
    pub ext_length: u16,
    /// `ExtPageType`.
    pub ext_type: u8,
}

impl PageHeader {
    /// The header a `PAGE_HEADER` request asks about.
    #[inline]
    #[must_use]
    pub const fn of(page: Page) -> Self {
        let (page_type, number, version, ext_type) = page.id();
        Self {
            version,
            length: 0,
            number,
            page_type,
            ext_length: 0,
            ext_type,
        }
    }
    /// Bytes of the page (`mem.sz`).
    #[inline]
    #[must_use]
    pub const fn page_bytes(&self) -> usize {
        if self.length != 0 {
            self.length as usize * 4
        } else {
            self.ext_length as usize * 4
        }
    }
}

/// A configuration request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConfigRequest {
    /// `Action`.
    pub action: u8,
    /// The page header (from the `PAGE_HEADER` reply for a read).
    pub header: PageHeader,
    /// `PageAddress` (the device handle form for SAS Device Page 0).
    pub page_address: u32,
    /// The page buffer, for a read.
    pub buffer: Option<Segment>,
}

impl ConfigRequest {
    /// Encode the request. Without a buffer the SGE is the zero-length
    /// element; with one it is `MPT3_CONFIG_COMMON_SGLFLAGS | len`.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; CONFIG_REQUEST_BYTES] {
        let mut b = [0u8; CONFIG_REQUEST_BYTES];
        b[0x00] = self.action;
        b[0x03] = function::CONFIG;
        put16(&mut b, 0x04, self.header.ext_length);
        b[0x06] = self.header.ext_type;
        b[0x14] = self.header.version;
        b[0x15] = self.header.length;
        b[0x16] = self.header.number;
        b[0x17] = self.header.page_type;
        put32(&mut b, 0x18, self.page_address);
        let sge = match self.buffer {
            Some(s) => mpi_simple(
                mpi::SIMPLE_ELEMENT | mpi::LAST_ELEMENT | mpi::END_OF_BUFFER | mpi::END_OF_LIST,
                s.len,
                s.addr.0,
            ),
            None => mpi_simple(
                mpi::SIMPLE_ELEMENT | mpi::LAST_ELEMENT | mpi::END_OF_BUFFER | mpi::END_OF_LIST,
                0,
                u64::MAX,
            ),
        };
        b[PAGE_BUFFER_SGE..].copy_from_slice(&sge);
        b
    }

    /// Decode a request (for models).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        let fl = get32(b, PAGE_BUFFER_SGE);
        let len = fl & mpi::LENGTH_MASK;
        let addr = get64(b, PAGE_BUFFER_SGE + 4);
        Self {
            action: get8(b, 0x00),
            header: PageHeader {
                version: get8(b, 0x14),
                length: get8(b, 0x15),
                number: get8(b, 0x16),
                page_type: get8(b, 0x17),
                ext_length: get16(b, 0x04),
                ext_type: get8(b, 0x06),
            },
            page_address: get32(b, 0x18),
            buffer: (len != 0).then(|| Segment::new(hw::BusAddr(addr), len)),
        }
    }
}

/// `MPI2_CONFIG_REPLY`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ConfigReply {
    /// `Action`.
    pub action: u8,
    /// `IOCStatus`.
    pub ioc_status: IocStatus,
    /// `IOCLogInfo`.
    pub log_info: u32,
    /// The page header.
    pub header: PageHeader,
}

impl ConfigReply {
    /// Decode a reply.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            action: get8(b, 0x00),
            ioc_status: IocStatus(get16(b, 0x0e)),
            log_info: get32(b, 0x10),
            header: PageHeader {
                version: get8(b, 0x14),
                length: get8(b, 0x15),
                number: get8(b, 0x16),
                page_type: get8(b, 0x17),
                ext_length: get16(b, 0x04),
                ext_type: get8(b, 0x06),
            },
        }
    }

    /// Encode as an IOC would.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; CONFIG_REPLY_BYTES] {
        let mut b = [0u8; CONFIG_REPLY_BYTES];
        b[0x00] = self.action;
        b[0x02] = (CONFIG_REPLY_BYTES / 4) as u8;
        b[0x03] = function::CONFIG;
        put16(&mut b, 0x04, self.header.ext_length);
        b[0x06] = self.header.ext_type;
        put16(&mut b, 0x0e, self.ioc_status.0);
        put32(&mut b, 0x10, self.log_info);
        b[0x14] = self.header.version;
        b[0x15] = self.header.length;
        b[0x16] = self.header.number;
        b[0x17] = self.header.page_type;
        b
    }

    /// `_config_request()`'s sanity check: the reply is for the page
    /// requested (Linux panics on a mismatch; this driver reports it).
    #[inline]
    #[must_use]
    pub const fn matches(&self, page: Page) -> bool {
        let (ty, _, _, ext) = page.id();
        self.header.page_type & PAGETYPE_MASK == ty
            && (ty != PAGETYPE_EXTENDED || self.header.ext_type == ext)
    }
}

/// Does a page's own header (its first bytes) name `page`
/// (`_config_request()`'s second sanity check)?
#[must_use]
pub fn page_matches<B: ByteSource + ?Sized>(b: &B, page: Page) -> bool {
    let (ty, _, _, ext) = page.id();
    get8(b, 3) & PAGETYPE_MASK == ty && (ty != PAGETYPE_EXTENDED || get8(b, 6) == ext)
}

/// Write `page`'s own header into the first bytes of a page buffer (for
/// models).
pub fn put_page_header(b: &mut [u8], page: Page, page_bytes: usize) {
    let (ty, number, version, ext) = page.id();
    b[0] = version;
    b[2] = number;
    b[3] = ty;
    if ty == PAGETYPE_EXTENDED {
        b[1] = 0;
        put16(b, 4, (page_bytes / 4) as u16);
        b[6] = ext;
    } else {
        b[1] = (page_bytes / 4) as u8;
    }
}

/// `MPI2_CONFIG_PAGE_IOC_8`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IocPage8 {
    /// `NumDevsPerEnclosure`.
    pub num_devs_per_enclosure: u8,
    /// `MaxPersistentEntries`.
    pub max_persistent_entries: u16,
    /// `MaxNumPhysicalMappedIDs`.
    pub max_num_physical_mapped_ids: u16,
    /// `Flags` (`MPI2_IOCPAGE8_FLAGS_*`).
    pub flags: u16,
    /// `IRVolumeMappingFlags`.
    pub ir_volume_mapping_flags: u16,
}

/// Bytes of IOC Page 8.
pub const IOC_PAGE8_BYTES: usize = 0x18;
/// `MPI2_IOCPAGE8_FLAGS_RESERVED_TARGETID_0`.
pub const IOCPAGE8_FLAGS_RESERVED_TARGETID_0: u16 = 0x0010;
/// `MPI2_IOCPAGE8_FLAGS_DA_START_SLOT_1`.
pub const IOCPAGE8_FLAGS_DA_START_SLOT_1: u16 = 0x0020;
/// `MPI2_IOCPAGE8_FLAGS_MASK_MAPPING_MODE`.
pub const IOCPAGE8_FLAGS_MASK_MAPPING_MODE: u16 = 0x000e;
/// `MPI2_IOCPAGE8_FLAGS_ENCLOSURE_SLOT_MAPPING`.
pub const IOCPAGE8_FLAGS_ENCLOSURE_SLOT_MAPPING: u16 = 0x0002;

impl IocPage8 {
    /// Decode the page.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            num_devs_per_enclosure: get8(b, 0x04),
            max_persistent_entries: get16(b, 0x08),
            max_num_physical_mapped_ids: get16(b, 0x0a),
            flags: get16(b, 0x0c),
            ir_volume_mapping_flags: get16(b, 0x10),
        }
    }
    /// Encode the page (header included).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; IOC_PAGE8_BYTES] {
        let mut b = [0u8; IOC_PAGE8_BYTES];
        put_page_header(&mut b, Page::Ioc8, IOC_PAGE8_BYTES);
        b[0x04] = self.num_devs_per_enclosure;
        put16(&mut b, 0x08, self.max_persistent_entries);
        put16(&mut b, 0x0a, self.max_num_physical_mapped_ids);
        put16(&mut b, 0x0c, self.flags);
        put16(&mut b, 0x10, self.ir_volume_mapping_flags);
        b
    }
    /// Target id 0 is reserved (`MPI2_IOCPAGE8_FLAGS_RESERVED_TARGETID_0`):
    /// Linux starts the volume/device id space at 1.
    #[inline]
    #[must_use]
    pub const fn reserved_target_id_0(&self) -> bool {
        self.flags & IOCPAGE8_FLAGS_RESERVED_TARGETID_0 != 0
    }
}

/// Offset of SAS IO Unit Page 0's `NumPhys`.
pub const SAS_IOUNIT0_NUM_PHYS: usize = 0x0c;
/// Offset of its `PhyData[]`.
pub const SAS_IOUNIT0_PHY_DATA: usize = 0x10;
/// Bytes of one `MPI2_SAS_IO_UNIT0_PHY_DATA`.
pub const SAS_IOUNIT0_PHY_BYTES: usize = 0x14;

/// Bytes of SAS IO Unit Page 0 with `num_phys` phys
/// (`offsetof(Mpi2SasIOUnitPage0_t, PhyData) + num_phys * sizeof(..)`).
#[inline]
#[must_use]
pub const fn sas_iounit0_bytes(num_phys: u8) -> usize {
    SAS_IOUNIT0_PHY_DATA + num_phys as usize * SAS_IOUNIT0_PHY_BYTES
}

/// `MPI2_SAS_IO_UNIT0_PHY_DATA`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SasIoUnit0Phy {
    /// `Port`.
    pub port: u8,
    /// `PortFlags`.
    pub port_flags: u8,
    /// `PhyFlags` (`MPI2_SASIOUNIT0_PHYFLAGS_PHY_DISABLED` 0x08).
    pub phy_flags: u8,
    /// `NegotiatedLinkRate`.
    pub negotiated_link_rate: u8,
    /// `ControllerPhyDeviceInfo`.
    pub controller_phy_device_info: u32,
    /// `AttachedDevHandle`: what the phy is attached to (zero: nothing).
    pub attached_dev_handle: u16,
    /// `ControllerDevHandle`: the HBA phy's own handle.
    pub controller_dev_handle: u16,
    /// `DiscoveryStatus`.
    pub discovery_status: u32,
}

/// `MPI2_SASIOUNIT0_PHYFLAGS_PHY_DISABLED`.
pub const SASIOUNIT0_PHYFLAGS_PHY_DISABLED: u8 = 0x08;

impl SasIoUnit0Phy {
    /// `NumPhys` of a SAS IO Unit Page 0.
    #[must_use]
    pub fn num_phys<B: ByteSource + ?Sized>(page: &B) -> u8 {
        get8(page, SAS_IOUNIT0_NUM_PHYS)
    }

    /// Phy `i` of a SAS IO Unit Page 0 (`None` past `NumPhys` or the
    /// buffer: "Host code ... should check the value returned for NumPhys
    /// at runtime before using PhyData[]").
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(page: &B, i: u8) -> Option<Self> {
        let at = SAS_IOUNIT0_PHY_DATA + usize::from(i) * SAS_IOUNIT0_PHY_BYTES;
        if i >= Self::num_phys(page) || at + SAS_IOUNIT0_PHY_BYTES > page.len() {
            return None;
        }
        Some(Self {
            port: get8(page, at),
            port_flags: get8(page, at + 1),
            phy_flags: get8(page, at + 2),
            negotiated_link_rate: get8(page, at + 3),
            controller_phy_device_info: get32(page, at + 4),
            attached_dev_handle: get16(page, at + 8),
            controller_dev_handle: get16(page, at + 0x0a),
            discovery_status: get32(page, at + 0x0c),
        })
    }

    /// Write phy `i` into a page buffer (for models).
    pub fn encode(&self, page: &mut [u8], i: u8) {
        let at = SAS_IOUNIT0_PHY_DATA + usize::from(i) * SAS_IOUNIT0_PHY_BYTES;
        page[at] = self.port;
        page[at + 1] = self.port_flags;
        page[at + 2] = self.phy_flags;
        page[at + 3] = self.negotiated_link_rate;
        put32(page, at + 4, self.controller_phy_device_info);
        put16(page, at + 8, self.attached_dev_handle);
        put16(page, at + 0x0a, self.controller_dev_handle);
        put32(page, at + 0x0c, self.discovery_status);
    }
}

/// `MPI2_SAS_DEVICE_INFO_*` this driver tests.
pub mod device_info {
    /// `MPI2_SAS_DEVICE_INFO_MASK_DEVICE_TYPE`.
    pub const MASK_DEVICE_TYPE: u32 = 0x0000_0007;
    /// `MPI2_SAS_DEVICE_INFO_END_DEVICE`.
    pub const END_DEVICE: u32 = 0x0000_0001;
    /// `MPI2_SAS_DEVICE_INFO_SATA_DEVICE`.
    pub const SATA_DEVICE: u32 = 0x0000_0080;
    /// `MPI2_SAS_DEVICE_INFO_SSP_TARGET`.
    pub const SSP_TARGET: u32 = 0x0000_0400;
    /// `MPI2_SAS_DEVICE_INFO_STP_TARGET`.
    pub const STP_TARGET: u32 = 0x0000_0200;
    /// `MPI2_SAS_DEVICE_INFO_SSP_INITIATOR`.
    pub const SSP_INITIATOR: u32 = 0x0000_0040;
    /// `MPI2_SAS_DEVICE_INFO_DIRECT_ATTACH`.
    pub const DIRECT_ATTACH: u32 = 0x0000_0800;
}

/// `_scsih_is_end_device()`: an end device that is an SSP, STP or SATA
/// target.
#[inline]
#[must_use]
pub const fn is_end_device(info: u32) -> bool {
    info & device_info::END_DEVICE != 0
        && info & (device_info::SSP_TARGET | device_info::STP_TARGET | device_info::SATA_DEVICE)
            != 0
}

/// `MPI2_SAS_DEVICE0_FLAGS_DEVICE_PRESENT`.
pub const SAS_DEVICE0_FLAGS_DEVICE_PRESENT: u16 = 0x0001;
/// Bytes of SAS Device Page 0 this driver reads and a model writes.
pub const SAS_DEVICE0_BYTES: usize = 0x38;

/// `MPI2_CONFIG_PAGE_SAS_DEV_0`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SasDevicePage0 {
    /// `Slot`.
    pub slot: u16,
    /// `EnclosureHandle`.
    pub enclosure_handle: u16,
    /// `SASAddress`.
    pub sas_address: u64,
    /// `ParentDevHandle`.
    pub parent_dev_handle: u16,
    /// `PhyNum`.
    pub phy_num: u8,
    /// `AccessStatus` (`MPI2_SAS_DEVICE0_ASTATUS_*`; zero: no errors).
    pub access_status: u8,
    /// `DevHandle`.
    pub dev_handle: u16,
    /// `DeviceInfo` ([`device_info`]).
    pub device_info: u32,
    /// `Flags`.
    pub flags: u16,
    /// `PhysicalPort`.
    pub physical_port: u8,
    /// `DeviceName`.
    pub device_name: u64,
}

impl SasDevicePage0 {
    /// Decode the page.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            slot: get16(b, 0x08),
            enclosure_handle: get16(b, 0x0a),
            sas_address: get64(b, 0x0c),
            parent_dev_handle: get16(b, 0x14),
            phy_num: get8(b, 0x16),
            access_status: get8(b, 0x17),
            dev_handle: get16(b, 0x18),
            device_info: get32(b, 0x1c),
            flags: get16(b, 0x20),
            physical_port: get8(b, 0x22),
            device_name: get64(b, 0x24),
        }
    }
    /// Encode the page (header included).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; SAS_DEVICE0_BYTES] {
        let mut b = [0u8; SAS_DEVICE0_BYTES];
        put_page_header(&mut b, Page::SasDevice0, SAS_DEVICE0_BYTES);
        put16(&mut b, 0x08, self.slot);
        put16(&mut b, 0x0a, self.enclosure_handle);
        put64(&mut b, 0x0c, self.sas_address);
        put16(&mut b, 0x14, self.parent_dev_handle);
        b[0x16] = self.phy_num;
        b[0x17] = self.access_status;
        put16(&mut b, 0x18, self.dev_handle);
        put32(&mut b, 0x1c, self.device_info);
        put16(&mut b, 0x20, self.flags);
        b[0x22] = self.physical_port;
        put64(&mut b, 0x24, self.device_name);
        b
    }
    /// `_scsih_add_device()`'s checks: an end device, present, and
    /// discovered without error.
    #[inline]
    #[must_use]
    pub const fn usable(&self) -> bool {
        is_end_device(self.device_info)
            && self.flags & SAS_DEVICE0_FLAGS_DEVICE_PRESENT != 0
            && self.access_status == 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use proptest::prelude::*;

    #[test]
    fn request_layout() {
        let r = ConfigRequest {
            action: action::PAGE_READ_CURRENT,
            header: PageHeader {
                version: 5,
                length: 0,
                number: 0,
                page_type: PAGETYPE_EXTENDED,
                ext_length: 0x20,
                ext_type: EXTPAGETYPE_SAS_IO_UNIT,
            },
            page_address: 0,
            buffer: Some(Segment::new(BusAddr(0x1234_5000), 0x80)),
        };
        let b = r.to_bytes();
        assert_eq!(b.len(), 0x28);
        assert_eq!(b[0], 1);
        assert_eq!(b[3], function::CONFIG);
        assert_eq!(&b[4..7], &[0x20, 0, 0x10]);
        assert_eq!(&b[0x14..0x18], &[5, 0, 0, 0x0f]);
        // MPT3_CONFIG_COMMON_SGLFLAGS | 64-bit | 0x80.
        assert_eq!(&b[0x1c..0x20], &0xd300_0080u32.to_le_bytes());
        assert_eq!(ConfigRequest::parse(&b[..]), r);
        assert_eq!(r.header.page_bytes(), 0x80);
    }

    #[test]
    fn pages_round_trip() {
        let p = IocPage8 {
            flags: IOCPAGE8_FLAGS_RESERVED_TARGETID_0,
            max_persistent_entries: 128,
            ..IocPage8::default()
        };
        let b = p.to_bytes();
        assert!(page_matches(&b[..], Page::Ioc8));
        assert!(!page_matches(&b[..], Page::SasDevice0));
        assert_eq!(IocPage8::parse(&b[..]), p);
        assert!(p.reserved_target_id_0());
        let d = SasDevicePage0 {
            sas_address: 0x5000_c500_1234_5678,
            dev_handle: 9,
            device_info: device_info::END_DEVICE | device_info::SSP_TARGET,
            flags: SAS_DEVICE0_FLAGS_DEVICE_PRESENT,
            phy_num: 3,
            ..SasDevicePage0::default()
        };
        let b = d.to_bytes();
        assert!(page_matches(&b[..], Page::SasDevice0));
        assert_eq!(SasDevicePage0::parse(&b[..]), d);
        assert!(d.usable());
        assert!(
            !SasDevicePage0 {
                access_status: 1,
                ..d
            }
            .usable()
        );
        assert!(!is_end_device(device_info::END_DEVICE));
    }

    #[test]
    fn iounit0_phys() {
        let mut page = [0u8; 0x10 + 2 * 0x14];
        let len = page.len();
        put_page_header(&mut page, Page::SasIoUnit0, len);
        page[SAS_IOUNIT0_NUM_PHYS] = 2;
        let p = SasIoUnit0Phy {
            attached_dev_handle: 9,
            controller_dev_handle: 1,
            negotiated_link_rate: 0x0a,
            ..SasIoUnit0Phy::default()
        };
        p.encode(&mut page, 1);
        assert_eq!(SasIoUnit0Phy::parse(&page[..], 1), Some(p));
        assert_eq!(SasIoUnit0Phy::parse(&page[..], 2), None);
        assert_eq!(SasIoUnit0Phy::parse(&page[..30], 1), None);
        assert_eq!(sas_iounit0_bytes(2), page.len());
        assert!(page_matches(&page[..], Page::SasIoUnit0));
    }

    proptest! {
        #[test]
        fn reply_round_trips(a in any::<u8>(), st in any::<u16>(), li in any::<u32>(), v in any::<u8>(),
                             l in any::<u8>(), n in any::<u8>(), t in any::<u8>(), el in any::<u16>(), et in any::<u8>()) {
            let r = ConfigReply { action: a, ioc_status: IocStatus(st), log_info: li,
                header: PageHeader { version: v, length: l, number: n, page_type: t, ext_length: el, ext_type: et } };
            prop_assert_eq!(ConfigReply::parse(&r.to_bytes()[..]), r);
        }

        #[test]
        fn page_parsers_are_total(b in prop::collection::vec(any::<u8>(), 0..128), i in any::<u8>()) {
            let _ = IocPage8::parse(&b[..]);
            let _ = SasDevicePage0::parse(&b[..]);
            let _ = SasIoUnit0Phy::parse(&b[..], i);
        }
    }
}
