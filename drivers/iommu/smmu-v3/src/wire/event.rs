//! Event queue records (IHI 0070 §7.3 "Event records"; Linux
//! `arm_smmu_decode_event()`, `event_str[]`, `event_class_str[]`,
//! `arm_smmu_dump_event()`).

use core::fmt;

use hw::bits::Field;

use super::get;

/// `EVTQ_ENT_SZ_SHIFT`: 32-byte records.
pub const EVTQ_ENT_SZ_SHIFT: u8 = 5;
/// `EVTQ_ENT_DWORDS`.
pub const EVTQ_ENT_DWORDS: usize = 4;

/// `EVTQ_0_ID`.
pub const EVTQ_0_ID: Field<u64> = Field::range(0, 8);
/// `EVTQ_0_SSV`.
pub const EVTQ_0_SSV: Field<u64> = Field::bit(11);
/// `EVTQ_0_SSID`.
pub const EVTQ_0_SSID: Field<u64> = Field::range(12, 32);
/// `EVTQ_0_SID`.
pub const EVTQ_0_SID: Field<u64> = Field::range(32, 64);
/// `EVTQ_1_STAG`.
pub const EVTQ_1_STAG: Field<u64> = Field::range(0, 16);
/// `EVTQ_1_STALL`.
pub const EVTQ_1_STALL: Field<u64> = Field::bit(31);
/// `EVTQ_1_PnU`.
pub const EVTQ_1_PNU: Field<u64> = Field::bit(33);
/// `EVTQ_1_InD`.
pub const EVTQ_1_IND: Field<u64> = Field::bit(34);
/// `EVTQ_1_RnW`.
pub const EVTQ_1_RNW: Field<u64> = Field::bit(35);
/// `EVTQ_1_S2`.
pub const EVTQ_1_S2: Field<u64> = Field::bit(39);
/// `EVTQ_1_CLASS`.
pub const EVTQ_1_CLASS: Field<u64> = Field::range(40, 42);
/// `EVTQ_1_CLASS_TT`.
pub const EVTQ_1_CLASS_TT: u8 = 1;
/// `EVTQ_1_TT_READ`.
pub const EVTQ_1_TT_READ: Field<u64> = Field::bit(44);
/// `EVTQ_3_IPA` (bits 51:12).
pub const EVTQ_3_IPA: u64 = 0x000f_ffff_ffff_f000;
/// `EVTQ_3_FETCH_ADDR` (bits 51:3).
pub const EVTQ_3_FETCH_ADDR: u64 = 0x000f_ffff_ffff_fff8;

/// The event types Linux names (`EVT_ID_*`), plus any other code.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EventId {
    /// `C_BAD_STREAMID` (0x02): a StreamID outside the stream table.
    BadStreamId,
    /// `F_STE_FETCH` (0x03): fetching an STE aborted.
    SteFetch,
    /// `C_BAD_STE` (0x04): an invalid or malformed STE.
    BadSte,
    /// `F_STREAM_DISABLED` (0x06): `S1DSS = terminate` met a transaction
    /// without a substream id.
    StreamDisabled,
    /// `C_BAD_SUBSTREAMID` (0x08).
    BadSubstreamId,
    /// `F_CD_FETCH` (0x09): fetching a CD aborted.
    CdFetch,
    /// `C_BAD_CD` (0x0a): an invalid or malformed CD.
    BadCd,
    /// `F_TRANSLATION` (0x10): no valid translation.
    Translation,
    /// `F_ADDR_SIZE` (0x11): an address out of range.
    AddrSize,
    /// `F_ACCESS` (0x12): access flag clear.
    Access,
    /// `F_PERMISSION` (0x13).
    Permission,
    /// `F_VMS_FETCH` (0x25).
    VmsFetch,
    /// Any other event code.
    Other(u8),
}

impl EventId {
    /// Decode `EVTQ_0_ID`.
    #[must_use]
    pub const fn from_code(code: u8) -> Self {
        match code {
            0x02 => Self::BadStreamId,
            0x03 => Self::SteFetch,
            0x04 => Self::BadSte,
            0x06 => Self::StreamDisabled,
            0x08 => Self::BadSubstreamId,
            0x09 => Self::CdFetch,
            0x0a => Self::BadCd,
            0x10 => Self::Translation,
            0x11 => Self::AddrSize,
            0x12 => Self::Access,
            0x13 => Self::Permission,
            0x25 => Self::VmsFetch,
            c => Self::Other(c),
        }
    }

    /// The event code.
    #[must_use]
    pub const fn code(self) -> u8 {
        match self {
            Self::BadStreamId => 0x02,
            Self::SteFetch => 0x03,
            Self::BadSte => 0x04,
            Self::StreamDisabled => 0x06,
            Self::BadSubstreamId => 0x08,
            Self::CdFetch => 0x09,
            Self::BadCd => 0x0a,
            Self::Translation => 0x10,
            Self::AddrSize => 0x11,
            Self::Access => 0x12,
            Self::Permission => 0x13,
            Self::VmsFetch => 0x25,
            Self::Other(c) => c,
        }
    }

    /// Linux's `event_str[]` name, `"UNKNOWN"` for others.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::BadStreamId => "C_BAD_STREAMID",
            Self::SteFetch => "F_STE_FETCH",
            Self::BadSte => "C_BAD_STE",
            Self::StreamDisabled => "F_STREAM_DISABLED",
            Self::BadSubstreamId => "C_BAD_SUBSTREAMID",
            Self::CdFetch => "F_CD_FETCH",
            Self::BadCd => "C_BAD_CD",
            Self::Translation => "F_TRANSLATION",
            Self::AddrSize => "F_ADDR_SIZE",
            Self::Access => "F_ACCESS",
            Self::Permission => "F_PERMISSION",
            Self::VmsFetch => "F_VMS_FETCH",
            Self::Other(_) => "UNKNOWN",
        }
    }

    /// A translation-stage fault that carries an input address and IPA
    /// (Linux prints `iova`/`ipa` for these).
    #[must_use]
    pub const fn is_translation_fault(self) -> bool {
        matches!(
            self,
            Self::Translation | Self::AddrSize | Self::Access | Self::Permission
        )
    }

    /// A fetch abort that carries the fetch address.
    #[must_use]
    pub const fn is_fetch_fault(self) -> bool {
        matches!(self, Self::SteFetch | Self::CdFetch | Self::VmsFetch)
    }
}

/// A decoded event record (`struct arm_smmu_event`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Event {
    /// What happened.
    pub id: EventId,
    /// The StreamID of the transaction.
    pub sid: u32,
    /// Its SubstreamID, when it had one (`SSV`).
    pub ssid: Option<u32>,
    /// `PnU`: privileged.
    pub privileged: bool,
    /// `InD`: an instruction fetch.
    pub instruction: bool,
    /// `S2`: the fault was in stage 2.
    pub s2: bool,
    /// `RnW`: a read.
    pub read: bool,
    /// `STALL`: the transaction is stalled awaiting `CMD_RESUME`.
    pub stall: bool,
    /// `STAG`: the stall tag.
    pub stag: u16,
    /// `CLASS` (`event_class_str[]`).
    pub class: u8,
    /// `TT_READ`: the table walk that faulted was a read (with `class_tt`).
    pub ttrnw: bool,
    /// A permission fault on a translation-table access
    /// (`EVT_ID_PERMISSION_FAULT` with `CLASS = TT`).
    pub class_tt: bool,
    /// The input address (`EVTQ_2_ADDR`).
    pub iova: u64,
    /// The intermediate physical address (`EVTQ_3_IPA`).
    pub ipa: u64,
    /// The address whose fetch aborted (`EVTQ_3_FETCH_ADDR`).
    pub fetch_addr: u64,
}

impl Event {
    /// `arm_smmu_decode_event()`.
    #[must_use]
    pub const fn decode(raw: &[u64; EVTQ_ENT_DWORDS]) -> Self {
        let id = EventId::from_code(get(EVTQ_0_ID, raw[0]) as u8);
        let class = get(EVTQ_1_CLASS, raw[1]) as u8;
        Self {
            id,
            sid: get(EVTQ_0_SID, raw[0]) as u32,
            ssid: if get(EVTQ_0_SSV, raw[0]) != 0 {
                Some(get(EVTQ_0_SSID, raw[0]) as u32)
            } else {
                None
            },
            privileged: get(EVTQ_1_PNU, raw[1]) != 0,
            instruction: get(EVTQ_1_IND, raw[1]) != 0,
            s2: get(EVTQ_1_S2, raw[1]) != 0,
            read: get(EVTQ_1_RNW, raw[1]) != 0,
            stall: get(EVTQ_1_STALL, raw[1]) != 0,
            stag: get(EVTQ_1_STAG, raw[1]) as u16,
            class,
            ttrnw: get(EVTQ_1_TT_READ, raw[1]) != 0,
            class_tt: matches!(id, EventId::Permission) && class == EVTQ_1_CLASS_TT,
            iova: raw[2],
            ipa: raw[3] & EVTQ_3_IPA,
            fetch_addr: raw[3] & EVTQ_3_FETCH_ADDR,
        }
    }

    /// Read a record's four qwords from its 32 bytes.
    #[must_use]
    pub fn raw_from_bytes(b: &[u8; 32]) -> [u64; EVTQ_ENT_DWORDS] {
        let mut q = [0u64; EVTQ_ENT_DWORDS];
        for (i, w) in q.iter_mut().enumerate() {
            let mut x = [0u8; 8];
            x.copy_from_slice(&b[i * 8..i * 8 + 8]);
            *w = u64::from_le_bytes(x);
        }
        q
    }

    /// `event_class_str[]`.
    #[must_use]
    pub const fn class_name(&self) -> &'static str {
        match self.class {
            0 => "CD fetch",
            1 => "Stage 1 translation table fetch",
            2 => "Input address caused fault",
            _ => "Reserved",
        }
    }
}

/// The two lines `arm_smmu_dump_event()` prints for this record.
impl fmt::Display for Event {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let ssid = self.ssid.unwrap_or(0);
        write!(
            f,
            "event: {} sid: {:#x} ssid: {ssid:#x}",
            self.id.name(),
            self.sid
        )?;
        if self.id.is_translation_fault() {
            write!(
                f,
                " iova: {:#x} ipa: {:#x} {} {} {} {} \"{}\"{}{} stag: {:#x}",
                self.iova,
                self.ipa,
                if self.privileged { "priv" } else { "unpriv" },
                if self.instruction { "inst" } else { "data" },
                if self.read { "read" } else { "write" },
                if self.s2 { "s2" } else { "s1" },
                self.class_name(),
                if self.class_tt {
                    if self.ttrnw {
                        " ttd_read"
                    } else {
                        " ttd_write"
                    }
                } else {
                    ""
                },
                if self.stall { " stall" } else { "" },
                self.stag
            )?;
        } else if self.id.is_fetch_fault() {
            write!(f, " fetch_addr: {:#x}", self.fetch_addr)?;
        }
        Ok(())
    }
}

/// Encode a record the way an SMMU writes one (for models and tests).
#[must_use]
pub const fn encode(e: &Event) -> [u64; EVTQ_ENT_DWORDS] {
    use super::prep;
    let (ssv, ssid) = match e.ssid {
        Some(s) => (1, s),
        None => (0, 0),
    };
    [
        prep(EVTQ_0_ID, e.id.code() as u64)
            | prep(EVTQ_0_SSV, ssv)
            | prep(EVTQ_0_SSID, ssid as u64)
            | prep(EVTQ_0_SID, e.sid as u64),
        prep(EVTQ_1_STAG, e.stag as u64)
            | prep(EVTQ_1_STALL, e.stall as u64)
            | prep(EVTQ_1_PNU, e.privileged as u64)
            | prep(EVTQ_1_IND, e.instruction as u64)
            | prep(EVTQ_1_RNW, e.read as u64)
            | prep(EVTQ_1_S2, e.s2 as u64)
            | prep(EVTQ_1_CLASS, e.class as u64)
            | prep(EVTQ_1_TT_READ, e.ttrnw as u64),
        e.iova,
        (e.ipa & EVTQ_3_IPA) | (e.fetch_addr & EVTQ_3_FETCH_ADDR),
    ]
}

/// An event as the shared plain data (what Linux's event handler passes
/// to `iommu_report_device_fault()`: the StreamID's device, the address,
/// read or write).
impl From<Event> for iommu::Fault {
    fn from(e: Event) -> Self {
        use iommu::Reason;
        let reason = match e.id {
            EventId::Translation | EventId::AddrSize => Reason::Unmapped,
            EventId::Permission => Reason::Permission,
            EventId::BadStreamId
            | EventId::BadSte
            | EventId::StreamDisabled
            | EventId::BadSubstreamId
            | EventId::BadCd => Reason::Config,
            EventId::SteFetch | EventId::CdFetch | EventId::VmsFetch => Reason::Fetch,
            EventId::Access | EventId::Other(_) => Reason::Other,
        };
        Self {
            device: e.sid,
            iova: e.iova,
            access: if e.read {
                iommu::Access::Read
            } else {
                iommu::Access::Write
            },
            reason,
            pasid: e.ssid,
            code: e.id.code(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::format;

    #[test]
    fn decodes_a_translation_fault() {
        let raw = [
            0x10 | (0x18u64 << 32),
            (1 << 35) | (2 << 40),
            0xdead_0000,
            0,
        ];
        let e = Event::decode(&raw);
        assert_eq!(e.id, EventId::Translation);
        assert_eq!(
            (e.sid, e.ssid, e.read, e.iova),
            (0x18, None, true, 0xdead_0000)
        );
        let s = format!("{e}");
        assert!(s.starts_with("event: F_TRANSLATION sid: 0x18"), "{s}");
        assert!(
            s.contains("unpriv data read s1 \"Input address caused fault\""),
            "{s}"
        );
        assert_eq!(EventId::from_code(0x77).name(), "UNKNOWN");
        let f = Event::decode(&[0x3, 0, 0, 0x1234_5678]);
        assert_eq!(f.fetch_addr, 0x1234_5678);
        assert!(format!("{f}").contains("fetch_addr: 0x12345678"));
    }

    proptest! {
        /// Decoding inverts encoding for every field the record holds.
        #[test]
        fn decode_inverts_encode(code in any::<u8>(), sid in any::<u32>(), ssid in prop::option::of(0u32..(1 << 20)),
                                 flags in any::<u8>(), stag in any::<u16>(), class in 0u8..4,
                                 iova in any::<u64>(), ipa in any::<u64>()) {
            let id = EventId::from_code(code);
            prop_assert_eq!(id.code(), code);
            let e = Event {
                id, sid, ssid,
                privileged: flags & 1 != 0, instruction: flags & 2 != 0, s2: flags & 4 != 0,
                read: flags & 8 != 0, stall: flags & 16 != 0, stag, class, ttrnw: flags & 32 != 0,
                class_tt: matches!(id, EventId::Permission) && class == 1,
                iova, ipa: ipa & EVTQ_3_IPA, fetch_addr: ipa & EVTQ_3_IPA,
            };
            prop_assert_eq!(Event::decode(&encode(&e)), e);
        }
    }
}
