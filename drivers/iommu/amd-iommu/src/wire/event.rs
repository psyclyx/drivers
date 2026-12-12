//! Event log entries (AMD IOMMU specification §2.5 "Event Logging"; Linux
//! `iommu.c` `iommu_print_event()`, `amd_iommu_report_page_fault()`,
//! `amd_iommu_types.h` `EVENT_*`).
//!
//! An event is 128 bits, four little-endian dwords: the device id in dword
//! 0, the type and flags in dword 1, the address in dwords 2 and 3. Pure
//! decoding; [`Event`]'s `Display` is Linux's "Event logged [..]" line.

use core::fmt;

use super::ivrs::Bdf;

/// Bytes per event (`EVTLOG_ENTRY_SIZE`).
pub const EVENT_SIZE: usize = 16;

/// `EVENT_FLAG_RW`: the faulting access was a write.
pub const EVENT_FLAG_RW: u16 = 0x020;
/// `EVENT_FLAG_I`: an interrupt request, not a memory transaction.
pub const EVENT_FLAG_I: u16 = 0x008;
/// `PR`: the translation was present (a permission fault).
pub const EVENT_FLAG_PR: u16 = 0x010;
/// `US`: user-mode access.
pub const EVENT_FLAG_US: u16 = 0x004;
/// `NX`: an instruction fetch.
pub const EVENT_FLAG_NX: u16 = 0x002;
/// `GN`: the address is guest (PASID-tagged).
pub const EVENT_FLAG_GN: u16 = 0x001;
/// `PE`: permission bits of a present entry denied the access.
pub const EVENT_FLAG_PE: u16 = 0x040;
/// `RZ`: a reserved bit was set in a table entry.
pub const EVENT_FLAG_RZ: u16 = 0x080;
/// `TR`: a translation request (ATS).
pub const EVENT_FLAG_TR: u16 = 0x100;

/// The event type (`EVENT_TYPE_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EventKind {
    /// `ILLEGAL_DEV_TABLE_ENTRY`.
    IllegalDevTableEntry,
    /// `IO_PAGE_FAULT`.
    IoPageFault,
    /// `DEV_TAB_HARDWARE_ERROR`.
    DevTabHardwareError,
    /// `PAGE_TAB_HARDWARE_ERROR`.
    PageTabHardwareError,
    /// `ILLEGAL_COMMAND_ERROR`: the command at the address was refused and
    /// the command buffer stopped.
    IllegalCommand,
    /// `COMMAND_HARDWARE_ERROR`.
    CommandHardwareError,
    /// `IOTLB_INV_TIMEOUT`.
    IotlbInvTimeout,
    /// `INVALID_DEVICE_REQUEST`.
    InvalidDeviceRequest,
    /// `INVALID_PPR_REQUEST`.
    InvalidPprRequest,
    /// `RMP_PAGE_FAULT` (SEV-SNP).
    RmpFault,
    /// `RMP_HW_ERROR` (SEV-SNP).
    RmpHardwareError,
    /// Anything else (0 is "not written yet": AMD erratum 732).
    Other(u8),
}

impl EventKind {
    /// From the type nibble.
    #[must_use]
    pub const fn from_raw(t: u8) -> Self {
        match t {
            0x1 => Self::IllegalDevTableEntry,
            0x2 => Self::IoPageFault,
            0x3 => Self::DevTabHardwareError,
            0x4 => Self::PageTabHardwareError,
            0x5 => Self::IllegalCommand,
            0x6 => Self::CommandHardwareError,
            0x7 => Self::IotlbInvTimeout,
            0x8 => Self::InvalidDeviceRequest,
            0x9 => Self::InvalidPprRequest,
            0xd => Self::RmpFault,
            0xe => Self::RmpHardwareError,
            o => Self::Other(o),
        }
    }
    /// The type nibble.
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::IllegalDevTableEntry => 0x1,
            Self::IoPageFault => 0x2,
            Self::DevTabHardwareError => 0x3,
            Self::PageTabHardwareError => 0x4,
            Self::IllegalCommand => 0x5,
            Self::CommandHardwareError => 0x6,
            Self::IotlbInvTimeout => 0x7,
            Self::InvalidDeviceRequest => 0x8,
            Self::InvalidPprRequest => 0x9,
            Self::RmpFault => 0xd,
            Self::RmpHardwareError => 0xe,
            Self::Other(o) => o & 0xf,
        }
    }
    /// Linux's name for it.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::IllegalDevTableEntry => "ILLEGAL_DEV_TABLE_ENTRY",
            Self::IoPageFault => "IO_PAGE_FAULT",
            Self::DevTabHardwareError => "DEV_TAB_HARDWARE_ERROR",
            Self::PageTabHardwareError => "PAGE_TAB_HARDWARE_ERROR",
            Self::IllegalCommand => "ILLEGAL_COMMAND_ERROR",
            Self::CommandHardwareError => "COMMAND_HARDWARE_ERROR",
            Self::IotlbInvTimeout => "IOTLB_INV_TIMEOUT",
            Self::InvalidDeviceRequest => "INVALID_DEVICE_REQUEST",
            Self::InvalidPprRequest => "INVALID_PPR_REQUEST",
            Self::RmpFault => "RMP_PAGE_FAULT",
            Self::RmpHardwareError => "RMP_HW_ERROR",
            Self::Other(_) => "UNKNOWN",
        }
    }
}

/// One event log entry, decoded as `iommu_print_event()` does.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Event {
    /// The type.
    pub kind: EventKind,
    /// The requester id.
    pub devid: u16,
    /// The PASID or domain id (`EVENT_DOMID_MASK_HI | MASK_LO`).
    pub pasid: u32,
    /// The flags (`EVENT_FLAGS_MASK`).
    pub flags: u16,
    /// The address (the IOVA of a page fault, the command of an illegal
    /// command, the table entry of a hardware error).
    pub address: u64,
    /// The raw dwords.
    pub raw: [u32; 4],
}

impl Event {
    /// Decode dwords; `None` for an entry whose type is 0 (AMD erratum
    /// 732: the IOMMU moved the tail before the entry was written; Linux
    /// retries the read).
    #[must_use]
    pub const fn decode(d: [u32; 4]) -> Option<Self> {
        let t = (d[1] >> 28) as u8;
        if t == 0 {
            return None;
        }
        Some(Self {
            kind: EventKind::from_raw(t),
            devid: d[0] as u16,
            pasid: (d[0] & 0xf_0000) | (d[1] & 0xffff),
            flags: ((d[1] >> 16) & 0xfff) as u16,
            address: d[2] as u64 | ((d[3] as u64) << 32),
            raw: d,
        })
    }

    /// Encode (for models and tests): the inverse of [`decode`](Self::decode)
    /// for the fields it reads.
    #[must_use]
    pub const fn encode(
        kind: EventKind,
        devid: u16,
        pasid: u32,
        flags: u16,
        address: u64,
    ) -> [u32; 4] {
        [
            devid as u32 | (pasid & 0xf_0000),
            (pasid & 0xffff) | (((flags & 0xfff) as u32) << 16) | ((kind.raw() as u32) << 28),
            address as u32,
            (address >> 32) as u32,
        ]
    }

    /// From little-endian bytes.
    #[must_use]
    pub fn dwords(b: &[u8; EVENT_SIZE]) -> [u32; 4] {
        let mut d = [0u32; 4];
        for (i, v) in d.iter_mut().enumerate() {
            *v = u32::from_le_bytes([b[i * 4], b[i * 4 + 1], b[i * 4 + 2], b[i * 4 + 3]]);
        }
        d
    }

    /// A memory transaction, not an interrupt request
    /// (`IS_IOMMU_MEM_TRANSACTION`: `I` clear).
    #[must_use]
    pub const fn is_memory(&self) -> bool {
        self.flags & EVENT_FLAG_I == 0
    }
    /// A write (`IS_WRITE_REQUEST`).
    #[must_use]
    pub const fn is_write(&self) -> bool {
        self.flags & EVENT_FLAG_RW != 0
    }
}

impl fmt::Display for Event {
    /// Linux's `iommu_print_event()` / `amd_iommu_report_page_fault()` line.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let dev = Bdf(self.devid);
        let (name, a, fl) = (self.kind.name(), self.address, self.flags);
        match self.kind {
            EventKind::IoPageFault => write!(
                f,
                "Event logged [IO_PAGE_FAULT device={dev} domain={:#06x} address={a:#x} flags={fl:#06x}]",
                self.pasid
            ),
            EventKind::IllegalDevTableEntry | EventKind::InvalidDeviceRequest => write!(
                f,
                "Event logged [{name} device={dev} pasid={:#07x} address={a:#x} flags={fl:#06x}]",
                self.pasid
            ),
            EventKind::DevTabHardwareError => {
                write!(
                    f,
                    "Event logged [{name} device={dev} address={a:#x} flags={fl:#06x}]"
                )
            }
            EventKind::PageTabHardwareError => write!(
                f,
                "Event logged [{name} device={dev} pasid={:#06x} address={a:#x} flags={fl:#06x}]",
                self.pasid
            ),
            EventKind::IllegalCommand => write!(f, "Event logged [{name} address={a:#x}]"),
            EventKind::CommandHardwareError => {
                write!(f, "Event logged [{name} address={a:#x} flags={fl:#06x}]")
            }
            EventKind::IotlbInvTimeout => {
                write!(f, "Event logged [{name} device={dev} address={a:#x}]")
            }
            _ => write!(
                f,
                "Event logged [{name} event[0]={:#010x} event[1]={:#010x} event[2]={:#010x} event[3]={:#010x}]",
                self.raw[0], self.raw[1], self.raw[2], self.raw[3]
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::format;

    #[test]
    fn page_fault_line() {
        let d = Event::encode(
            EventKind::IoPageFault,
            0x18,
            2,
            EVENT_FLAG_RW,
            0x20_0000_0000,
        );
        let e = Event::decode(d).unwrap();
        assert_eq!(
            (e.devid, e.pasid, e.flags, e.address),
            (0x18, 2, EVENT_FLAG_RW, 0x20_0000_0000)
        );
        assert!(e.is_memory() && e.is_write());
        assert_eq!(
            format!("{e}"),
            "Event logged [IO_PAGE_FAULT device=00:03.0 domain=0x0002 address=0x2000000000 flags=0x0020]"
        );
        assert_eq!(Event::decode([0; 4]), None);
        let c = Event::decode(Event::encode(EventKind::IllegalCommand, 0, 0, 0, 0x1000)).unwrap();
        assert_eq!(
            format!("{c}"),
            "Event logged [ILLEGAL_COMMAND_ERROR address=0x1000]"
        );
        // QEMU's layout: info (type << 12 | flags) at bits 63:48 of quadword 0.
        let qemu_info: u64 = (0x2 << 12) | 0x8 | 0x2;
        let q0 = 0x18u64 | (qemu_info << 48);
        let e = Event::decode([q0 as u32, (q0 >> 32) as u32, 0x1000, 0]).unwrap();
        assert_eq!(
            (e.kind, e.flags, e.devid),
            (EventKind::IoPageFault, 0xa, 0x18)
        );
    }
}
