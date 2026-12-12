//! Identify data structures (NVMe base spec §5.17.2; Linux `struct
//! nvme_id_ctrl`, `struct nvme_id_ns`, `struct nvme_lbaf`).
//!
//! The structures are 4 KiB. The accessors here read individual fields from
//! any [`ByteSource`] so the driver never copies the page; it extracts the
//! handful of fields it needs into a [`ControllerIdentity`] or
//! [`NamespaceIdentity`] and the caller keeps (or discards) the buffer.
//!
//! Field offsets are the byte offsets of the corresponding members of the
//! Linux structs, which are the spec's.

use crate::Invalid;
use hw::bytes::ByteSource;

/// Size of every Identify data structure (`NVME_IDENTIFY_DATA_SIZE`).
pub const IDENTIFY_SIZE: usize = 4096;

/// Controller or Namespace Structure values for Identify CDW10.CNS
/// (`NVME_ID_CNS_*`).
pub mod cns {
    /// Identify Namespace.
    pub const NS: u8 = 0x00;
    /// Identify Controller.
    pub const CTRL: u8 = 0x01;
    /// Active Namespace ID list.
    pub const NS_ACTIVE_LIST: u8 = 0x02;
    /// Namespace Identification Descriptor list.
    pub const NS_DESC_LIST: u8 = 0x03;
    /// I/O Command Set specific Identify Namespace.
    pub const CS_NS: u8 = 0x05;
    /// I/O Command Set specific Identify Controller.
    pub const CS_CTRL: u8 = 0x06;
    /// Active Namespace ID list, command set specific.
    pub const NS_ACTIVE_LIST_CS: u8 = 0x07;
    /// I/O Command Set Independent Identify Namespace.
    pub const NS_CS_INDEP: u8 = 0x08;
    /// Allocated Namespace ID list.
    pub const NS_PRESENT_LIST: u8 = 0x10;
    /// Identify Namespace for an allocated namespace.
    pub const NS_PRESENT: u8 = 0x11;
    /// Controller list attached to a namespace.
    pub const CTRL_NS_LIST: u8 = 0x12;
    /// Controller list in the subsystem.
    pub const CTRL_LIST: u8 = 0x13;
}

/// Bits of Identify Controller `ONCS` (`NVME_CTRL_ONCS_*`).
pub mod oncs {
    /// Compare command.
    pub const COMPARE: u16 = 1 << 0;
    /// Write Uncorrectable command.
    pub const WRITE_UNCORRECTABLE: u16 = 1 << 1;
    /// Dataset Management command.
    pub const DSM: u16 = 1 << 2;
    /// Write Zeroes command.
    pub const WRITE_ZEROES: u16 = 1 << 3;
    /// Save/Select fields in Set/Get Features.
    pub const SAVE_FEATURES: u16 = 1 << 4;
    /// Reservations.
    pub const RESERVATIONS: u16 = 1 << 5;
    /// Timestamp feature.
    pub const TIMESTAMP: u16 = 1 << 6;
    /// Verify command.
    pub const VERIFY: u16 = 1 << 7;
}

/// Bits of Identify Controller `OACS` (`NVME_CTRL_OACS_*`).
pub mod oacs {
    /// Security Send/Receive.
    pub const SECURITY: u16 = 1 << 0;
    /// Format NVM.
    pub const FORMAT: u16 = 1 << 1;
    /// Firmware Commit/Download.
    pub const FIRMWARE: u16 = 1 << 2;
    /// Namespace Management.
    pub const NS_MGMT: u16 = 1 << 3;
    /// Device Self-test.
    pub const SELF_TEST: u16 = 1 << 4;
    /// Directives.
    pub const DIRECTIVES: u16 = 1 << 5;
    /// NVMe-MI Send/Receive.
    pub const MI: u16 = 1 << 6;
    /// Virtualization Management.
    pub const VIRT_MGMT: u16 = 1 << 7;
    /// Doorbell Buffer Config.
    pub const DBBUF: u16 = 1 << 8;
    /// Get LBA Status.
    pub const GET_LBA_STATUS: u16 = 1 << 9;
}

/// Bits of Identify Controller `SGLS` (`NVME_CTRL_SGLS_*`).
pub mod sgls {
    /// Bits 1:0 = 01b: SGLs supported, no alignment requirement.
    pub const BYTE_ALIGNED: u32 = 1;
    /// Bits 1:0 = 10b: SGLs supported, dword alignment required.
    pub const DWORD_ALIGNED: u32 = 2;
    /// Mask of the support field.
    pub const SUPPORT_MASK: u32 = 3;
    /// Keyed SGL Data Block descriptor supported.
    pub const KSDBDS: u32 = 1 << 2;
    /// SGL Bit Bucket descriptor supported.
    pub const BIT_BUCKET: u32 = 1 << 16;
    /// Byte-aligned contiguous metadata buffer with SGLs.
    pub const MPTR_BYTE_ALIGNED: u32 = 1 << 17;
    /// SGL length larger than data transferred allowed.
    pub const OVERSIZED: u32 = 1 << 18;
    /// MPTR may contain an SGL Segment (`NVME_CTRL_SGLS_MSDS`).
    pub const MSDS: u32 = 1 << 19;
    /// SGL Address field may specify an offset (`NVME_CTRL_SGLS_SAOS`).
    pub const SAOS: u32 = 1 << 20;
}

/// Bits of Identify Controller `CTRATT` (`NVME_CTRL_ATTR_*`).
pub mod ctratt {
    /// 128-bit Host Identifier supported (`NVME_CTRL_ATTR_HID_128_BIT`).
    pub const HID_128_BIT: u32 = 1 << 0;
    /// Traffic Based Keep Alive support (`NVME_CTRL_ATTR_TBKAS`): any
    /// completed command restarts the Keep Alive timer.
    pub const TBKAS: u32 = 1 << 6;
}

/// Bits of Identify Controller `OAES` (asynchronous events supported),
/// matching the bit numbers of the Asynchronous Event Configuration feature
/// (`NVME_AEN_BIT_*`).
pub mod oaes {
    /// Namespace Attribute Notices.
    pub const NS_ATTR: u32 = 1 << 8;
    /// Firmware Activation Notices.
    pub const FW_ACT: u32 = 1 << 9;
    /// Asymmetric Namespace Access Change Notices.
    pub const ANA_CHANGE: u32 = 1 << 11;
    /// Discovery Log Page Change (fabrics).
    pub const DISC_CHANGE: u32 = 1 << 31;
}

/// Bits of Identify Controller `VWC`.
pub mod vwc {
    /// A volatile write cache is present (`NVME_CTRL_VWC_PRESENT`).
    pub const PRESENT: u8 = 1 << 0;
}

/// Byte offsets within Identify Controller (Linux `struct nvme_id_ctrl`).
pub mod ctrl_offset {
    #![allow(missing_docs)]
    pub const VID: usize = 0;
    pub const SSVID: usize = 2;
    pub const SN: usize = 4;
    pub const MN: usize = 24;
    pub const FR: usize = 64;
    pub const RAB: usize = 72;
    pub const IEEE: usize = 73;
    pub const CMIC: usize = 76;
    pub const MDTS: usize = 77;
    pub const CNTLID: usize = 78;
    pub const VER: usize = 80;
    pub const RTD3R: usize = 84;
    pub const RTD3E: usize = 88;
    pub const OAES: usize = 92;
    pub const CTRATT: usize = 96;
    pub const CNTRLTYPE: usize = 111;
    pub const FGUID: usize = 112;
    pub const CRDT1: usize = 128;
    pub const CRDT2: usize = 130;
    pub const CRDT3: usize = 132;
    pub const OACS: usize = 256;
    pub const ACL: usize = 258;
    pub const AERL: usize = 259;
    pub const FRMW: usize = 260;
    pub const LPA: usize = 261;
    pub const ELPE: usize = 262;
    pub const NPSS: usize = 263;
    pub const AVSCC: usize = 264;
    pub const APSTA: usize = 265;
    pub const WCTEMP: usize = 266;
    pub const CCTEMP: usize = 268;
    pub const MTFA: usize = 270;
    pub const HMPRE: usize = 272;
    pub const HMMIN: usize = 276;
    pub const TNVMCAP: usize = 280;
    pub const UNVMCAP: usize = 296;
    pub const RPMBS: usize = 312;
    pub const EDSTT: usize = 316;
    pub const DSTO: usize = 318;
    pub const FWUG: usize = 319;
    pub const KAS: usize = 320;
    pub const HCTMA: usize = 322;
    pub const MNTMT: usize = 324;
    pub const MXTMT: usize = 326;
    pub const SANICAP: usize = 328;
    pub const HMMINDS: usize = 332;
    pub const HMMAXD: usize = 336;
    pub const NVMSETIDMAX: usize = 338;
    pub const ENDGIDMAX: usize = 340;
    pub const ANATT: usize = 342;
    pub const ANACAP: usize = 343;
    pub const ANAGRPMAX: usize = 344;
    pub const NANAGRPID: usize = 348;
    pub const SQES: usize = 512;
    pub const CQES: usize = 513;
    pub const MAXCMD: usize = 514;
    pub const NN: usize = 516;
    pub const ONCS: usize = 520;
    pub const FUSES: usize = 522;
    pub const FNA: usize = 524;
    pub const VWC: usize = 525;
    pub const AWUN: usize = 526;
    pub const AWUPF: usize = 528;
    pub const NVSCC: usize = 530;
    pub const NWPC: usize = 531;
    pub const ACWU: usize = 532;
    pub const SGLS: usize = 536;
    pub const MNAN: usize = 540;
    pub const SUBNQN: usize = 768;
    pub const IOCCSZ: usize = 1792;
    pub const IORCSZ: usize = 1796;
    pub const ICDOFF: usize = 1800;
    pub const CTRATTR: usize = 1802;
    pub const MSDBD: usize = 1803;
    pub const DCTYPE: usize = 1806;
    pub const PSD: usize = 2048;
    pub const VS: usize = 3072;
}

/// Identify Controller data (CNS 01h) over any byte container.
#[derive(Debug, Clone, Copy)]
pub struct IdCtrl<B>(B);

macro_rules! field {
    ($(#[$m:meta])* $name:ident, u8, $off:expr) => {
        $(#[$m])* #[inline] #[must_use] pub fn $name(&self) -> u8 { self.0.u8_at($off) }
    };
    ($(#[$m:meta])* $name:ident, u16, $off:expr) => {
        $(#[$m])* #[inline] #[must_use] pub fn $name(&self) -> u16 { self.0.u16_at($off) }
    };
    ($(#[$m:meta])* $name:ident, u32, $off:expr) => {
        $(#[$m])* #[inline] #[must_use] pub fn $name(&self) -> u32 { self.0.u32_at($off) }
    };
    ($(#[$m:meta])* $name:ident, u64, $off:expr) => {
        $(#[$m])* #[inline] #[must_use] pub fn $name(&self) -> u64 { self.0.u64_at($off) }
    };
    ($(#[$m:meta])* $name:ident, [u8; $n:expr], $off:expr) => {
        $(#[$m])* #[inline] #[must_use] pub fn $name(&self) -> [u8; $n] { self.0.array_at::<$n>($off) }
    };
}

impl<B: ByteSource> IdCtrl<B> {
    /// Wrap a buffer; it must hold at least [`IDENTIFY_SIZE`] bytes.
    pub fn new(bytes: B) -> Result<Self, Invalid> {
        if bytes.len() < IDENTIFY_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: IDENTIFY_SIZE,
                have: bytes.len(),
            });
        }
        Ok(Self(bytes))
    }
    /// The underlying bytes.
    pub fn into_inner(self) -> B {
        self.0
    }

    field!(
        /// PCI Vendor ID.
        vid,
        u16,
        ctrl_offset::VID
    );
    field!(
        /// PCI Subsystem Vendor ID.
        ssvid,
        u16,
        ctrl_offset::SSVID
    );
    field!(
        /// Serial Number, ASCII, space padded.
        sn,
        [u8; 20],
        ctrl_offset::SN
    );
    field!(
        /// Model Number, ASCII, space padded.
        mn,
        [u8; 40],
        ctrl_offset::MN
    );
    field!(
        /// Firmware Revision, ASCII, space padded.
        fr,
        [u8; 8],
        ctrl_offset::FR
    );
    field!(
        /// Recommended Arbitration Burst.
        rab,
        u8,
        ctrl_offset::RAB
    );
    field!(
        /// IEEE OUI Identifier.
        ieee,
        [u8; 3],
        ctrl_offset::IEEE
    );
    field!(
        /// Controller Multi-Path I/O and Namespace Sharing Capabilities.
        cmic,
        u8,
        ctrl_offset::CMIC
    );
    field!(
        /// Maximum Data Transfer Size as a power of two of the minimum
        /// memory page size; 0 means no limit.
        mdts,
        u8,
        ctrl_offset::MDTS
    );
    field!(
        /// Controller ID.
        cntlid,
        u16,
        ctrl_offset::CNTLID
    );
    field!(
        /// Version, same encoding as the VS register.
        ver,
        u32,
        ctrl_offset::VER
    );
    field!(
        /// RTD3 Resume Latency, microseconds.
        rtd3r,
        u32,
        ctrl_offset::RTD3R
    );
    field!(
        /// RTD3 Entry Latency, microseconds. Linux derives the shutdown
        /// timeout from it.
        rtd3e,
        u32,
        ctrl_offset::RTD3E
    );
    field!(
        /// Optional Asynchronous Events Supported.
        oaes,
        u32,
        ctrl_offset::OAES
    );
    field!(
        /// Controller Attributes.
        ctratt,
        u32,
        ctrl_offset::CTRATT
    );
    field!(
        /// Controller Type: 1 I/O, 2 discovery, 3 administrative.
        cntrltype,
        u8,
        ctrl_offset::CNTRLTYPE
    );
    field!(
        /// FRU Globally Unique Identifier.
        fguid,
        [u8; 16],
        ctrl_offset::FGUID
    );
    field!(
        /// Command Retry Delay Time 1, 100 ms units.
        crdt1,
        u16,
        ctrl_offset::CRDT1
    );
    field!(
        /// Command Retry Delay Time 2.
        crdt2,
        u16,
        ctrl_offset::CRDT2
    );
    field!(
        /// Command Retry Delay Time 3.
        crdt3,
        u16,
        ctrl_offset::CRDT3
    );
    field!(
        /// Optional Admin Command Support.
        oacs,
        u16,
        ctrl_offset::OACS
    );
    field!(
        /// Abort Command Limit, 0's based.
        acl,
        u8,
        ctrl_offset::ACL
    );
    field!(
        /// Asynchronous Event Request Limit, 0's based.
        aerl,
        u8,
        ctrl_offset::AERL
    );
    field!(
        /// Firmware Updates.
        frmw,
        u8,
        ctrl_offset::FRMW
    );
    field!(
        /// Log Page Attributes.
        lpa,
        u8,
        ctrl_offset::LPA
    );
    field!(
        /// Error Log Page Entries, 0's based.
        elpe,
        u8,
        ctrl_offset::ELPE
    );
    field!(
        /// Number of Power States Support, 0's based.
        npss,
        u8,
        ctrl_offset::NPSS
    );
    field!(
        /// Admin Vendor Specific Command Configuration.
        avscc,
        u8,
        ctrl_offset::AVSCC
    );
    field!(
        /// Autonomous Power State Transition Attributes.
        apsta,
        u8,
        ctrl_offset::APSTA
    );
    field!(
        /// Warning Composite Temperature Threshold, kelvin.
        wctemp,
        u16,
        ctrl_offset::WCTEMP
    );
    field!(
        /// Critical Composite Temperature Threshold, kelvin.
        cctemp,
        u16,
        ctrl_offset::CCTEMP
    );
    field!(
        /// Maximum Time for Firmware Activation, 100 ms units.
        mtfa,
        u16,
        ctrl_offset::MTFA
    );
    field!(
        /// Host Memory Buffer Preferred Size, 4 KiB units.
        hmpre,
        u32,
        ctrl_offset::HMPRE
    );
    field!(
        /// Host Memory Buffer Minimum Size, 4 KiB units.
        hmmin,
        u32,
        ctrl_offset::HMMIN
    );
    field!(
        /// Total NVM Capacity, bytes, 128-bit.
        tnvmcap,
        [u8; 16],
        ctrl_offset::TNVMCAP
    );
    field!(
        /// Unallocated NVM Capacity, bytes, 128-bit.
        unvmcap,
        [u8; 16],
        ctrl_offset::UNVMCAP
    );
    field!(
        /// Keep Alive Support, 100 ms units.
        kas,
        u16,
        ctrl_offset::KAS
    );
    field!(
        /// Host Memory Buffer Minimum Descriptor Entry Size.
        hmminds,
        u32,
        ctrl_offset::HMMINDS
    );
    field!(
        /// Host Memory Maximum Descriptors Entries.
        hmmaxd,
        u16,
        ctrl_offset::HMMAXD
    );
    field!(
        /// Submission Queue Entry Size: minimum (low nibble) and maximum
        /// (high nibble) as powers of two.
        sqes,
        u8,
        ctrl_offset::SQES
    );
    field!(
        /// Completion Queue Entry Size, as `sqes`.
        cqes,
        u8,
        ctrl_offset::CQES
    );
    field!(
        /// Maximum Outstanding Commands (fabrics).
        maxcmd,
        u16,
        ctrl_offset::MAXCMD
    );
    field!(
        /// Number of Namespaces: the maximum valid NSID.
        nn,
        u32,
        ctrl_offset::NN
    );
    field!(
        /// Optional NVM Command Support; see [`oncs`].
        oncs,
        u16,
        ctrl_offset::ONCS
    );
    field!(
        /// Fused Operation Support.
        fuses,
        u16,
        ctrl_offset::FUSES
    );
    field!(
        /// Format NVM Attributes.
        fna,
        u8,
        ctrl_offset::FNA
    );
    field!(
        /// Volatile Write Cache; see [`vwc`].
        vwc,
        u8,
        ctrl_offset::VWC
    );
    field!(
        /// Atomic Write Unit Normal, 0's based blocks.
        awun,
        u16,
        ctrl_offset::AWUN
    );
    field!(
        /// Atomic Write Unit Power Fail, 0's based blocks.
        awupf,
        u16,
        ctrl_offset::AWUPF
    );
    field!(
        /// NVM Vendor Specific Command Configuration.
        nvscc,
        u8,
        ctrl_offset::NVSCC
    );
    field!(
        /// Namespace Write Protection Capabilities.
        nwpc,
        u8,
        ctrl_offset::NWPC
    );
    field!(
        /// Atomic Compare & Write Unit.
        acwu,
        u16,
        ctrl_offset::ACWU
    );
    field!(
        /// SGL Support; see [`sgls`].
        sgls,
        u32,
        ctrl_offset::SGLS
    );
    field!(
        /// Maximum Number of Allowed Namespaces.
        mnan,
        u32,
        ctrl_offset::MNAN
    );
    field!(
        /// NVM Subsystem NVMe Qualified Name, UTF-8, NUL padded.
        subnqn,
        [u8; 256],
        ctrl_offset::SUBNQN
    );
    field!(
        /// I/O Queue Command Capsule Supported Size, 16-byte units (fabrics).
        ioccsz,
        u32,
        ctrl_offset::IOCCSZ
    );
    field!(
        /// I/O Queue Response Capsule Supported Size, 16-byte units (fabrics).
        iorcsz,
        u32,
        ctrl_offset::IORCSZ
    );
    field!(
        /// In Capsule Data Offset, 16-byte units (fabrics).
        icdoff,
        u16,
        ctrl_offset::ICDOFF
    );
    field!(
        /// Maximum SGL Data Block Descriptors (fabrics; 0 = no limit).
        msdbd,
        u8,
        ctrl_offset::MSDBD
    );

    /// Power State Descriptor `i` (0..=31), 32 raw bytes.
    #[must_use]
    pub fn psd(&self, i: usize) -> [u8; 32] {
        assert!(i < 32);
        self.0.array_at::<32>(ctrl_offset::PSD + i * 32)
    }

    /// Copy out the fields the driver and its caller act on.
    #[must_use]
    pub fn summarize(&self) -> ControllerIdentity {
        ControllerIdentity {
            vid: self.vid(),
            ssvid: self.ssvid(),
            sn: self.sn(),
            mn: self.mn(),
            fr: self.fr(),
            mdts: self.mdts(),
            cntlid: self.cntlid(),
            ver: self.ver(),
            rtd3e: self.rtd3e(),
            oaes: self.oaes(),
            ctratt: self.ctratt(),
            cntrltype: self.cntrltype(),
            crdt: [self.crdt1(), self.crdt2(), self.crdt3()],
            oacs: self.oacs(),
            acl: self.acl(),
            aerl: self.aerl(),
            frmw: self.frmw(),
            lpa: self.lpa(),
            npss: self.npss(),
            apsta: self.apsta(),
            hmpre: self.hmpre(),
            hmmin: self.hmmin(),
            kas: self.kas(),
            sqes: self.sqes(),
            cqes: self.cqes(),
            nn: self.nn(),
            oncs: self.oncs(),
            fuses: self.fuses(),
            fna: self.fna(),
            vwc: self.vwc(),
            awun: self.awun(),
            awupf: self.awupf(),
            sgls: self.sgls(),
            mnan: self.mnan(),
            maxcmd: self.maxcmd(),
            ioccsz: self.ioccsz(),
            iorcsz: self.iorcsz(),
            icdoff: self.icdoff(),
            msdbd: self.msdbd(),
        }
    }
}

/// The Identify Controller fields the driver keeps (Linux copies the same
/// ones into `struct nvme_ctrl` in `nvme_init_identify()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControllerIdentity {
    /// PCI Vendor ID.
    pub vid: u16,
    /// PCI Subsystem Vendor ID.
    pub ssvid: u16,
    /// Serial number, space padded.
    pub sn: [u8; 20],
    /// Model number, space padded.
    pub mn: [u8; 40],
    /// Firmware revision, space padded.
    pub fr: [u8; 8],
    /// Maximum Data Transfer Size exponent (0 = unlimited).
    pub mdts: u8,
    /// Controller ID.
    pub cntlid: u16,
    /// Version.
    pub ver: u32,
    /// RTD3 Entry Latency, microseconds.
    pub rtd3e: u32,
    /// Optional Asynchronous Events Supported.
    pub oaes: u32,
    /// Controller Attributes.
    pub ctratt: u32,
    /// Controller Type.
    pub cntrltype: u8,
    /// Command Retry Delay Times 1..3, 100 ms units.
    pub crdt: [u16; 3],
    /// Optional Admin Command Support.
    pub oacs: u16,
    /// Abort Command Limit, 0's based.
    pub acl: u8,
    /// Asynchronous Event Request Limit, 0's based.
    pub aerl: u8,
    /// Firmware Updates.
    pub frmw: u8,
    /// Log Page Attributes.
    pub lpa: u8,
    /// Number of Power States Support, 0's based.
    pub npss: u8,
    /// Autonomous Power State Transition Attributes.
    pub apsta: u8,
    /// Host Memory Buffer Preferred Size, 4 KiB units.
    pub hmpre: u32,
    /// Host Memory Buffer Minimum Size, 4 KiB units.
    pub hmmin: u32,
    /// Keep Alive Support.
    pub kas: u16,
    /// SQ entry size min/max nibbles.
    pub sqes: u8,
    /// CQ entry size min/max nibbles.
    pub cqes: u8,
    /// Number of Namespaces.
    pub nn: u32,
    /// Optional NVM Command Support.
    pub oncs: u16,
    /// Fused Operation Support.
    pub fuses: u16,
    /// Format NVM Attributes.
    pub fna: u8,
    /// Volatile Write Cache.
    pub vwc: u8,
    /// Atomic Write Unit Normal.
    pub awun: u16,
    /// Atomic Write Unit Power Fail.
    pub awupf: u16,
    /// SGL Support.
    pub sgls: u32,
    /// Maximum Number of Allowed Namespaces.
    pub mnan: u32,
    /// Maximum Outstanding Commands (fabrics; 0 on PCIe).
    pub maxcmd: u16,
    /// I/O Queue Command Capsule Supported Size, 16-byte units (fabrics).
    pub ioccsz: u32,
    /// I/O Queue Response Capsule Supported Size, 16-byte units (fabrics).
    pub iorcsz: u32,
    /// In Capsule Data Offset, 16-byte units (fabrics).
    pub icdoff: u16,
    /// Maximum SGL Data Block Descriptors (fabrics; 0 = no limit).
    pub msdbd: u8,
}

impl ControllerIdentity {
    /// Bytes of data an I/O command capsule can carry after its 64-byte
    /// SQE: `IOCCSZ * 16 - 64` (Linux `nvme_tcp_inline_data_size()` over
    /// `cmnd_capsule_len = ioccsz * 16`), zero for a PCIe controller.
    #[must_use]
    pub const fn in_capsule_data_bytes(&self) -> u32 {
        self.ioccsz.saturating_mul(16).saturating_sub(64)
    }
    /// Does the controller accept SGLs for data transfers?
    /// Linux `nvme_ctrl_sgl_supported()`.
    #[must_use]
    pub const fn sgl_supported(&self) -> bool {
        self.sgls & sgls::SUPPORT_MASK != 0
    }
    /// Can MPTR carry an SGL segment? Linux `nvme_ctrl_meta_sgl_supported()`.
    #[must_use]
    pub const fn meta_sgl_supported(&self) -> bool {
        self.sgls & sgls::MSDS != 0
    }
    /// Does the NVM command set support `flag` (an [`oncs`] bit)?
    #[must_use]
    pub const fn supports(&self, flag: u16) -> bool {
        self.oncs & flag != 0
    }
    /// Is a volatile write cache present (so Flush is meaningful)?
    #[must_use]
    pub const fn has_volatile_write_cache(&self) -> bool {
        self.vwc & vwc::PRESENT != 0
    }
    /// Can the controller use 64-byte SQEs and 16-byte CQEs
    /// (`CC.IOSQES = 6`, `CC.IOCQES = 4`)? Required: each min/max nibble
    /// range must include the standard value.
    #[must_use]
    pub const fn supports_standard_entry_sizes(&self) -> bool {
        let sq_ok = (self.sqes & 0xf) <= 6 && (self.sqes >> 4) >= 6;
        let cq_ok = (self.cqes & 0xf) <= 4 && (self.cqes >> 4) >= 4;
        sq_ok && cq_ok
    }
    /// Largest transfer in bytes given the controller's minimum page shift
    /// (`CAP.MPSMIN + 12`), or `None` for unlimited. Linux
    /// `nvme_mps_to_sectors()`: `1 << (mdts + page_shift)`.
    #[must_use]
    pub const fn max_transfer_bytes(&self, mps_min_shift: u8) -> Option<u64> {
        if self.mdts == 0 {
            None
        } else {
            let shift = self.mdts as u32 + mps_min_shift as u32;
            if shift >= 64 {
                None
            } else {
                Some(1u64 << shift)
            }
        }
    }
    /// Abort commands the controller accepts concurrently (`ACL + 1`).
    #[must_use]
    pub const fn abort_limit(&self) -> u32 {
        self.acl as u32 + 1
    }
    /// Asynchronous Event Requests the controller accepts concurrently
    /// (`AERL + 1`).
    #[must_use]
    pub const fn aer_limit(&self) -> u32 {
        self.aerl as u32 + 1
    }
}

/// Byte offsets within Identify Namespace (Linux `struct nvme_id_ns`).
pub mod ns_offset {
    #![allow(missing_docs)]
    pub const NSZE: usize = 0;
    pub const NCAP: usize = 8;
    pub const NUSE: usize = 16;
    pub const NSFEAT: usize = 24;
    pub const NLBAF: usize = 25;
    pub const FLBAS: usize = 26;
    pub const MC: usize = 27;
    pub const DPC: usize = 28;
    pub const DPS: usize = 29;
    pub const NMIC: usize = 30;
    pub const RESCAP: usize = 31;
    pub const FPI: usize = 32;
    pub const DLFEAT: usize = 33;
    pub const NAWUN: usize = 34;
    pub const NAWUPF: usize = 36;
    pub const NACWU: usize = 38;
    pub const NABSN: usize = 40;
    pub const NABO: usize = 42;
    pub const NABSPF: usize = 44;
    pub const NOIOB: usize = 46;
    pub const NVMCAP: usize = 48;
    pub const NPWG: usize = 64;
    pub const NPWA: usize = 66;
    pub const NPDG: usize = 68;
    pub const NPDA: usize = 70;
    pub const NOWS: usize = 72;
    pub const ANAGRPID: usize = 92;
    pub const NSATTR: usize = 99;
    pub const NVMSETID: usize = 100;
    pub const ENDGID: usize = 102;
    pub const NGUID: usize = 104;
    pub const EUI64: usize = 120;
    pub const LBAF: usize = 128;
    pub const VS: usize = 384;
}

/// Bits of Identify Namespace `FLBAS` (`NVME_NS_FLBAS_*`).
pub mod flbas {
    /// Low 4 bits of the format index.
    pub const LBA_MASK: u8 = 0xf;
    /// Bits 6:5: upper 2 bits of the format index (NVMe 2.0, when NLBAF > 16).
    pub const LBA_UMASK: u8 = 0x60;
    /// Metadata is transferred at the end of the LBA (extended LBA).
    pub const META_EXT: u8 = 0x10;
}

/// Bits of Identify Namespace `NSFEAT`, `NSATTR`, `DPS`, `NMIC`.
pub mod ns_flags {
    /// `NSFEAT`: thin provisioning.
    pub const FEAT_THIN: u8 = 1 << 0;
    /// `NSFEAT`: NAWUN/NAWUPF/NACWU valid.
    pub const FEAT_ATOMICS: u8 = 1 << 1;
    /// `NSFEAT`: deallocated blocks read as the DLFEAT value.
    pub const FEAT_DAE: u8 = 1 << 2;
    /// `NSFEAT`: NPWG/NPWA/NPDG/NPDA/NOWS valid (`NVME_NS_FEAT_OPTPERF`).
    pub const FEAT_OPTPERF: u8 = 1 << 4;
    /// `NSATTR`: namespace is write protected (`NVME_NS_ATTR_RO`).
    pub const ATTR_RO: u8 = 1 << 0;
    /// `DPS`: protection information type mask (`NVME_NS_DPS_PI_MASK`).
    pub const DPS_PI_MASK: u8 = 0x7;
    /// `DPS`: PI is in the first bytes of metadata (`NVME_NS_DPS_PI_FIRST`).
    pub const DPS_PI_FIRST: u8 = 1 << 3;
    /// `NMIC`: namespace may be shared by multiple controllers.
    pub const NMIC_SHARED: u8 = 1 << 0;
}

/// One LBA Format descriptor (Linux `struct nvme_lbaf`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Lbaf {
    /// Metadata Size in bytes.
    pub ms: u16,
    /// LBA Data Size as a power of two; 0 means the format is unsupported.
    pub ds: u8,
    /// Relative Performance, 0 best .. 3 degraded.
    pub rp: u8,
}

impl Lbaf {
    /// Decode from the 4 bytes of a descriptor.
    #[must_use]
    pub const fn from_bytes(b: [u8; 4]) -> Self {
        Self {
            ms: u16::from_le_bytes([b[0], b[1]]),
            ds: b[2],
            rp: b[3] & 3,
        }
    }
    /// Encode to 4 bytes.
    #[must_use]
    pub const fn to_bytes(self) -> [u8; 4] {
        let ms = self.ms.to_le_bytes();
        [ms[0], ms[1], self.ds, self.rp & 3]
    }
    /// Data block size in bytes, or `None` if `ds` is 0 (unsupported
    /// format) or absurd (Linux rejects `lba_shift > PAGE_SHIFT`;
    /// we reject anything the 64-bit arithmetic cannot carry).
    #[must_use]
    pub const fn block_size(self) -> Option<u64> {
        if self.ds == 0 || self.ds >= 32 {
            None
        } else {
            Some(1u64 << self.ds)
        }
    }
}

/// The index into the LBA format table selected by `FLBAS`
/// (Linux `nvme_lbaf_index()`).
#[must_use]
pub const fn lbaf_index(flbas: u8) -> u8 {
    (flbas & flbas::LBA_MASK) | ((flbas & flbas::LBA_UMASK) >> 1)
}

/// Identify Namespace data (CNS 00h) over any byte container.
#[derive(Debug, Clone, Copy)]
pub struct IdNs<B>(B);

impl<B: ByteSource> IdNs<B> {
    /// Wrap a buffer; it must hold at least [`IDENTIFY_SIZE`] bytes.
    pub fn new(bytes: B) -> Result<Self, Invalid> {
        if bytes.len() < IDENTIFY_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: IDENTIFY_SIZE,
                have: bytes.len(),
            });
        }
        Ok(Self(bytes))
    }
    /// The underlying bytes.
    pub fn into_inner(self) -> B {
        self.0
    }

    field!(
        /// Namespace Size in logical blocks.
        nsze,
        u64,
        ns_offset::NSZE
    );
    field!(
        /// Namespace Capacity in logical blocks; 0 means not allocated or
        /// not attached (Linux treats it as removed).
        ncap,
        u64,
        ns_offset::NCAP
    );
    field!(
        /// Namespace Utilization in logical blocks.
        nuse,
        u64,
        ns_offset::NUSE
    );
    field!(
        /// Namespace Features; see [`ns_flags`].
        nsfeat,
        u8,
        ns_offset::NSFEAT
    );
    field!(
        /// Number of LBA Formats, 0's based.
        nlbaf,
        u8,
        ns_offset::NLBAF
    );
    field!(
        /// Formatted LBA Size; see [`flbas`] and [`lbaf_index`].
        flbas,
        u8,
        ns_offset::FLBAS
    );
    field!(
        /// Metadata Capabilities.
        mc,
        u8,
        ns_offset::MC
    );
    field!(
        /// End-to-end Data Protection Capabilities.
        dpc,
        u8,
        ns_offset::DPC
    );
    field!(
        /// End-to-end Data Protection Type Settings.
        dps,
        u8,
        ns_offset::DPS
    );
    field!(
        /// Namespace Multi-path I/O and Namespace Sharing Capabilities.
        nmic,
        u8,
        ns_offset::NMIC
    );
    field!(
        /// Reservation Capabilities.
        rescap,
        u8,
        ns_offset::RESCAP
    );
    field!(
        /// Format Progress Indicator.
        fpi,
        u8,
        ns_offset::FPI
    );
    field!(
        /// Deallocate Logical Block Features.
        dlfeat,
        u8,
        ns_offset::DLFEAT
    );
    field!(
        /// Namespace Atomic Write Unit Normal.
        nawun,
        u16,
        ns_offset::NAWUN
    );
    field!(
        /// Namespace Atomic Write Unit Power Fail.
        nawupf,
        u16,
        ns_offset::NAWUPF
    );
    field!(
        /// Namespace Atomic Compare & Write Unit.
        nacwu,
        u16,
        ns_offset::NACWU
    );
    field!(
        /// Namespace Atomic Boundary Size Normal.
        nabsn,
        u16,
        ns_offset::NABSN
    );
    field!(
        /// Namespace Atomic Boundary Offset.
        nabo,
        u16,
        ns_offset::NABO
    );
    field!(
        /// Namespace Atomic Boundary Size Power Fail.
        nabspf,
        u16,
        ns_offset::NABSPF
    );
    field!(
        /// Namespace Optimal I/O Boundary.
        noiob,
        u16,
        ns_offset::NOIOB
    );
    field!(
        /// NVM Capacity, bytes, 128-bit.
        nvmcap,
        [u8; 16],
        ns_offset::NVMCAP
    );
    field!(
        /// Namespace Preferred Write Granularity.
        npwg,
        u16,
        ns_offset::NPWG
    );
    field!(
        /// Namespace Preferred Write Alignment.
        npwa,
        u16,
        ns_offset::NPWA
    );
    field!(
        /// Namespace Preferred Deallocate Granularity.
        npdg,
        u16,
        ns_offset::NPDG
    );
    field!(
        /// Namespace Preferred Deallocate Alignment.
        npda,
        u16,
        ns_offset::NPDA
    );
    field!(
        /// Namespace Optimal Write Size.
        nows,
        u16,
        ns_offset::NOWS
    );
    field!(
        /// ANA Group Identifier.
        anagrpid,
        u32,
        ns_offset::ANAGRPID
    );
    field!(
        /// Namespace Attributes; see [`ns_flags`].
        nsattr,
        u8,
        ns_offset::NSATTR
    );
    field!(
        /// NVM Set Identifier.
        nvmsetid,
        u16,
        ns_offset::NVMSETID
    );
    field!(
        /// Endurance Group Identifier.
        endgid,
        u16,
        ns_offset::ENDGID
    );
    field!(
        /// Namespace Globally Unique Identifier.
        nguid,
        [u8; 16],
        ns_offset::NGUID
    );
    field!(
        /// IEEE Extended Unique Identifier.
        eui64,
        [u8; 8],
        ns_offset::EUI64
    );

    /// LBA Format descriptor `i` (0..=63).
    #[must_use]
    pub fn lbaf(&self, i: u8) -> Lbaf {
        assert!(i < 64);
        Lbaf::from_bytes(self.0.array_at::<4>(ns_offset::LBAF + usize::from(i) * 4))
    }
    /// Index of the format the namespace is currently formatted with.
    #[must_use]
    pub fn current_lbaf_index(&self) -> u8 {
        lbaf_index(self.flbas())
    }
    /// The format the namespace is currently formatted with.
    #[must_use]
    pub fn current_lbaf(&self) -> Lbaf {
        self.lbaf(self.current_lbaf_index())
    }

    /// Copy out the fields the driver and its caller act on.
    #[must_use]
    pub fn summarize(&self) -> NamespaceIdentity {
        NamespaceIdentity {
            nsze: self.nsze(),
            ncap: self.ncap(),
            nuse: self.nuse(),
            nsfeat: self.nsfeat(),
            nlbaf: self.nlbaf(),
            flbas: self.flbas(),
            mc: self.mc(),
            dpc: self.dpc(),
            dps: self.dps(),
            nmic: self.nmic(),
            dlfeat: self.dlfeat(),
            noiob: self.noiob(),
            nsattr: self.nsattr(),
            nguid: self.nguid(),
            eui64: self.eui64(),
            lbaf: self.current_lbaf(),
        }
    }
}

/// The Identify Namespace fields the driver keeps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NamespaceIdentity {
    /// Namespace Size in blocks.
    pub nsze: u64,
    /// Namespace Capacity in blocks.
    pub ncap: u64,
    /// Namespace Utilization in blocks.
    pub nuse: u64,
    /// Namespace Features.
    pub nsfeat: u8,
    /// Number of LBA Formats, 0's based.
    pub nlbaf: u8,
    /// Formatted LBA Size.
    pub flbas: u8,
    /// Metadata Capabilities.
    pub mc: u8,
    /// End-to-end Data Protection Capabilities.
    pub dpc: u8,
    /// End-to-end Data Protection Type Settings.
    pub dps: u8,
    /// Multi-path and sharing capabilities.
    pub nmic: u8,
    /// Deallocate Logical Block Features.
    pub dlfeat: u8,
    /// Optimal I/O Boundary.
    pub noiob: u16,
    /// Namespace Attributes.
    pub nsattr: u8,
    /// Namespace Globally Unique Identifier.
    pub nguid: [u8; 16],
    /// IEEE Extended Unique Identifier.
    pub eui64: [u8; 8],
    /// The current LBA format.
    pub lbaf: Lbaf,
}

impl NamespaceIdentity {
    /// Is the namespace allocated and attached? Linux: `ncap == 0` means
    /// "namespace not allocated or attached" (`nvme_ns_info_from_identify`).
    #[must_use]
    pub const fn is_present(&self) -> bool {
        self.ncap != 0
    }
    /// Logical block size in bytes, if the format is usable.
    #[must_use]
    pub const fn block_size(&self) -> Option<u64> {
        self.lbaf.block_size()
    }
    /// Block size as a shift.
    #[must_use]
    pub const fn block_shift(&self) -> u8 {
        self.lbaf.ds
    }
    /// Is metadata stored inline with each block (extended LBA)?
    #[must_use]
    pub const fn extended_lba(&self) -> bool {
        self.flbas & flbas::META_EXT != 0 && self.lbaf.ms != 0
    }
    /// Is the namespace read-only?
    #[must_use]
    pub const fn read_only(&self) -> bool {
        self.nsattr & ns_flags::ATTR_RO != 0
    }
    /// Protection Information type (0 = none).
    #[must_use]
    pub const fn pi_type(&self) -> u8 {
        self.dps & ns_flags::DPS_PI_MASK
    }
    /// Capacity in bytes, saturating.
    #[must_use]
    pub const fn size_bytes(&self) -> u64 {
        match self.block_size() {
            Some(bs) => self.nsze.saturating_mul(bs),
            None => 0,
        }
    }
}

/// An Active Namespace ID list (CNS 02h): up to 1024 ascending NSIDs,
/// terminated by 0 when shorter.
#[derive(Debug, Clone, Copy)]
pub struct NsList<B>(B);

impl<B: ByteSource> NsList<B> {
    /// Maximum entries in one list.
    pub const CAPACITY: usize = 1024;

    /// Wrap a buffer; it must hold at least [`IDENTIFY_SIZE`] bytes.
    pub fn new(bytes: B) -> Result<Self, Invalid> {
        if bytes.len() < IDENTIFY_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: IDENTIFY_SIZE,
                have: bytes.len(),
            });
        }
        Ok(Self(bytes))
    }
    /// Entry `i` (0..1024); 0 means end of list.
    #[must_use]
    pub fn nsid(&self, i: usize) -> u32 {
        assert!(i < Self::CAPACITY);
        self.0.u32_at(i * 4)
    }
    /// Number of valid entries.
    #[must_use]
    pub fn len(&self) -> usize {
        (0..Self::CAPACITY)
            .take_while(|&i| self.nsid(i) != 0)
            .count()
    }
    /// Is the list empty?
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.nsid(0) == 0
    }
    /// Iterate the valid NSIDs.
    pub fn iter(&self) -> impl Iterator<Item = u32> + '_ {
        (0..Self::CAPACITY)
            .map(|i| self.nsid(i))
            .take_while(|&n| n != 0)
    }
}

/// Trim the space padding NVMe uses in ASCII identify strings (SN, MN, FR)
/// and the NUL padding of NQNs. Returns the bytes up to the last non-space,
/// non-NUL byte.
#[must_use]
pub fn trim_ascii(field: &[u8]) -> &[u8] {
    let mut end = field.len();
    while end > 0 && matches!(field[end - 1], b' ' | 0) {
        end -= 1;
    }
    &field[..end]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trim() {
        assert_eq!(trim_ascii(b"ABC   "), b"ABC");
        assert_eq!(trim_ascii(b"ABC\0\0"), b"ABC");
        assert_eq!(trim_ascii(b"    "), b"");
        assert_eq!(trim_ascii(b"A B"), b"A B");
    }

    #[test]
    fn fabrics_fields_land_where_linux_puts_them() {
        let mut b = [0u8; IDENTIFY_SIZE];
        b[514..516].copy_from_slice(&128u16.to_le_bytes());
        b[1792..1796].copy_from_slice(&260u32.to_le_bytes());
        b[1796..1800].copy_from_slice(&1u32.to_le_bytes());
        b[1800..1802].copy_from_slice(&0u16.to_le_bytes());
        b[1803] = 1;
        let s = IdCtrl::new(&b[..]).unwrap().summarize();
        assert_eq!(
            (s.maxcmd, s.ioccsz, s.iorcsz, s.icdoff, s.msdbd),
            (128, 260, 1, 0, 1)
        );
        assert_eq!(s.in_capsule_data_bytes(), 260 * 16 - 64);
    }

    #[test]
    fn ctrl_offsets_land_where_linux_puts_them() {
        let mut b = [0u8; IDENTIFY_SIZE];
        b[0..2].copy_from_slice(&0x144du16.to_le_bytes());
        b[24..30].copy_from_slice(b"Model ");
        b[77] = 5;
        b[512] = 0x66;
        b[513] = 0x44;
        b[516..520].copy_from_slice(&7u32.to_le_bytes());
        b[520..522].copy_from_slice(&(oncs::DSM | oncs::WRITE_ZEROES).to_le_bytes());
        b[536..540].copy_from_slice(&1u32.to_le_bytes());
        let id = IdCtrl::new(&b[..]).unwrap();
        assert_eq!(id.vid(), 0x144d);
        assert_eq!(&id.mn()[..6], b"Model ");
        assert_eq!(id.mdts(), 5);
        assert_eq!(id.sqes(), 0x66);
        assert_eq!(id.nn(), 7);
        let s = id.summarize();
        assert!(s.supports_standard_entry_sizes());
        assert!(s.supports(oncs::DSM));
        assert!(!s.supports(oncs::COMPARE));
        assert!(s.sgl_supported());
        assert_eq!(s.max_transfer_bytes(12), Some(128 * 1024));
        assert!(IdCtrl::new(&b[..100]).is_err());
    }

    #[test]
    fn ns_format_decoding() {
        let mut b = [0u8; IDENTIFY_SIZE];
        b[0..8].copy_from_slice(&1000u64.to_le_bytes());
        b[8..16].copy_from_slice(&1000u64.to_le_bytes());
        b[25] = 1;
        b[26] = 0x01; // format 1
        b[128..132].copy_from_slice(
            &Lbaf {
                ms: 0,
                ds: 9,
                rp: 0,
            }
            .to_bytes(),
        );
        b[132..136].copy_from_slice(
            &Lbaf {
                ms: 8,
                ds: 12,
                rp: 1,
            }
            .to_bytes(),
        );
        let ns = IdNs::new(&b[..]).unwrap();
        assert_eq!(ns.current_lbaf_index(), 1);
        assert_eq!(
            ns.current_lbaf(),
            Lbaf {
                ms: 8,
                ds: 12,
                rp: 1
            }
        );
        let s = ns.summarize();
        assert_eq!(s.block_size(), Some(4096));
        assert!(s.is_present());
        assert_eq!(s.size_bytes(), 1000 * 4096);
        assert_eq!(lbaf_index(0x61), 0x31);
    }

    #[test]
    fn ns_list() {
        let mut b = [0u8; IDENTIFY_SIZE];
        b[0..4].copy_from_slice(&1u32.to_le_bytes());
        b[4..8].copy_from_slice(&3u32.to_le_bytes());
        let l = NsList::new(&b[..]).unwrap();
        assert_eq!(l.len(), 2);
        assert_eq!(l.iter().collect::<std::vec::Vec<_>>(), [1, 3]);
    }
}
