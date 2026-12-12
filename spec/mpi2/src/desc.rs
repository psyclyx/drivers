//! Request and reply descriptors (`MPI2_REQUEST_DESCRIPTOR_UNION`,
//! `MPI2_REPLY_DESCRIPTORS_UNION`): the 64-bit words that post a message
//! frame (`RequestDescriptorPost`) and that the IOC writes to a reply
//! descriptor post queue.
//!
//! [`RequestWord`] is the layout every request descriptor shares
//! (`RequestFlags`, `MSIxIndex`, `SMID`, `LMID`, `DescriptorTypeDependent`);
//! [`RequestDescriptor`] is the typed view of the MPI-defined types. A host
//! with its own types in `RequestFlags` (MegaRAID Fusion) posts
//! [`RequestWord`]s directly.

/// `MPI2_REQ_DESCRIPT_FLAGS_SCSI_IO`.
pub const REQ_FLAGS_SCSI_IO: u8 = 0x00;
/// `MPI2_REQ_DESCRIPT_FLAGS_HIGH_PRIORITY`.
pub const REQ_FLAGS_HIGH_PRIORITY: u8 = 0x06;
/// `MPI2_REQ_DESCRIPT_FLAGS_DEFAULT_TYPE`.
pub const REQ_FLAGS_DEFAULT_TYPE: u8 = 0x08;
/// `MPI25_REQ_DESCRIPT_FLAGS_FAST_PATH_SCSI_IO`.
pub const REQ_FLAGS_FAST_PATH_SCSI_IO: u8 = 0x0c;
/// `MPI2_REQ_DESCRIPT_FLAGS_TYPE_MASK`.
pub const REQ_FLAGS_TYPE_MASK: u8 = 0x1e;
/// `MPI2_REQ_DESCRIPT_FLAGS_TYPE_RSHIFT`.
pub const REQ_FLAGS_TYPE_RSHIFT: u8 = 1;

/// `MPI2_RPY_DESCRIPT_FLAGS_TYPE_MASK`.
pub const RPY_FLAGS_TYPE_MASK: u8 = 0x0f;
/// `MPI2_RPY_DESCRIPT_FLAGS_SCSI_IO_SUCCESS`.
pub const RPY_FLAGS_SCSI_IO_SUCCESS: u8 = 0x00;
/// `MPI2_RPY_DESCRIPT_FLAGS_ADDRESS_REPLY`.
pub const RPY_FLAGS_ADDRESS_REPLY: u8 = 0x01;
/// `MPI25_RPY_DESCRIPT_FLAGS_FAST_PATH_SCSI_IO_SUCCESS`.
pub const RPY_FLAGS_FAST_PATH_SCSI_IO_SUCCESS: u8 = 0x06;
/// `MPI26_RPY_DESCRIPT_FLAGS_PCIE_ENCAPSULATED_SUCCESS`.
pub const RPY_FLAGS_PCIE_ENCAPSULATED_SUCCESS: u8 = 0x08;
/// `MPI2_RPY_DESCRIPT_FLAGS_UNUSED`.
pub const RPY_FLAGS_UNUSED: u8 = 0x0f;
/// A reply descriptor slot the host has consumed
/// (`MPI2_RPY_DESCRIPT_UNUSED_WORD0_MARK` and `_WORD1_MARK`).
pub const UNUSED: u64 = u64::MAX;
/// Bytes of a descriptor.
pub const DESCRIPTOR_BYTES: usize = 8;

/// The 64-bit word every request descriptor is
/// (`MPI2_DEFAULT_REQUEST_DESCRIPTOR`): `RequestFlags` at byte 0,
/// `MSIxIndex` at 1, `SMID` at 2, `LMID` (zero) at 4 and
/// `DescriptorTypeDependent` (the `DevHandle` of the SCSI IO types) at 6.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct RequestWord {
    /// `RequestFlags`: the type, already shifted (`REQ_FLAGS_*`).
    pub flags: u8,
    /// `MSIxIndex`: the reply queue the completion goes to.
    pub msix: u8,
    /// `SMID`: the request frame.
    pub smid: u16,
    /// `DescriptorTypeDependent`: `DevHandle` for SCSI IO, else zero.
    pub dev_handle: u16,
}

impl RequestWord {
    /// The word `RequestDescriptorPost` takes.
    #[inline]
    #[must_use]
    pub const fn encode(self) -> u64 {
        self.flags as u64
            | (self.msix as u64) << 8
            | (self.smid as u64) << 16
            | (self.dev_handle as u64) << 48
    }
    /// The fields of a posted word (`LMID` ignored).
    #[inline]
    #[must_use]
    pub const fn decode(w: u64) -> Self {
        Self {
            flags: w as u8,
            msix: (w >> 8) as u8,
            smid: (w >> 16) as u16,
            dev_handle: (w >> 48) as u16,
        }
    }
    /// The low dword: what an atomic request descriptor carries
    /// (`MPI26_ATOMIC_REQUEST_DESCRIPTOR`).
    #[inline]
    #[must_use]
    pub const fn low(self) -> u32 {
        self.encode() as u32
    }
}

/// A request descriptor of an MPI-defined type (`_base_put_smid_*()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RequestDescriptor {
    /// `MPI2_SCSI_IO_REQUEST_DESCRIPTOR` (`_base_put_smid_scsi_io()`).
    ScsiIo {
        /// The reply post queue the completion goes to.
        msix: u8,
        /// The request frame.
        smid: u16,
        /// The target.
        dev_handle: u16,
    },
    /// `MPI25_FP_SCSI_IO_REQUEST_DESCRIPTOR` (`_base_put_smid_fast_path()`).
    FastPath {
        /// The reply post queue.
        msix: u8,
        /// The request frame.
        smid: u16,
        /// The target.
        dev_handle: u16,
    },
    /// `MPI2_HIGH_PRIORITY_REQUEST_DESCRIPTOR` (task management,
    /// `_base_put_smid_hi_priority()`).
    HighPriority {
        /// The reply post queue.
        msix: u8,
        /// The request frame.
        smid: u16,
    },
    /// `MPI2_DEFAULT_REQUEST_DESCRIPTOR` (config, events, port enable,
    /// `_base_put_smid_default()`).
    Default {
        /// The reply post queue.
        msix: u8,
        /// The request frame.
        smid: u16,
    },
}

impl RequestDescriptor {
    /// The raw word of this descriptor.
    #[inline]
    #[must_use]
    pub const fn word(self) -> RequestWord {
        let (flags, msix, smid, dev_handle) = match self {
            Self::ScsiIo {
                msix,
                smid,
                dev_handle,
            } => (REQ_FLAGS_SCSI_IO, msix, smid, dev_handle),
            Self::FastPath {
                msix,
                smid,
                dev_handle,
            } => (REQ_FLAGS_FAST_PATH_SCSI_IO, msix, smid, dev_handle),
            Self::HighPriority { msix, smid } => (REQ_FLAGS_HIGH_PRIORITY, msix, smid, 0),
            Self::Default { msix, smid } => (REQ_FLAGS_DEFAULT_TYPE, msix, smid, 0),
        };
        RequestWord {
            flags,
            msix,
            smid,
            dev_handle,
        }
    }

    /// The 64-bit word `RequestDescriptorPost` takes (`LMID` zero).
    #[inline]
    #[must_use]
    pub const fn encode(self) -> u64 {
        self.word().encode()
    }

    /// The descriptor a word encodes, if its type is one of these.
    #[inline]
    #[must_use]
    pub const fn decode(w: u64) -> Option<Self> {
        let RequestWord {
            flags,
            msix,
            smid,
            dev_handle: dep,
        } = RequestWord::decode(w);
        let flags = flags & REQ_FLAGS_TYPE_MASK;
        Some(match flags {
            REQ_FLAGS_SCSI_IO => Self::ScsiIo {
                msix,
                smid,
                dev_handle: dep,
            },
            REQ_FLAGS_FAST_PATH_SCSI_IO => Self::FastPath {
                msix,
                smid,
                dev_handle: dep,
            },
            REQ_FLAGS_HIGH_PRIORITY => Self::HighPriority { msix, smid },
            REQ_FLAGS_DEFAULT_TYPE => Self::Default { msix, smid },
            _ => return None,
        })
    }

    /// The request frame it posts.
    #[inline]
    #[must_use]
    pub const fn smid(self) -> u16 {
        match self {
            Self::ScsiIo { smid, .. }
            | Self::FastPath { smid, .. }
            | Self::HighPriority { smid, .. }
            | Self::Default { smid, .. } => smid,
        }
    }
    /// The reply post queue it names.
    #[inline]
    #[must_use]
    pub const fn msix(self) -> u8 {
        match self {
            Self::ScsiIo { msix, .. }
            | Self::FastPath { msix, .. }
            | Self::HighPriority { msix, .. }
            | Self::Default { msix, .. } => msix,
        }
    }
}

/// A reply descriptor as the IOC posted it (`_base_process_reply_queue()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ReplyDescriptor {
    /// Nothing posted here (`MPI2_RPY_DESCRIPT_FLAGS_UNUSED`, or either
    /// dword still all ones).
    Unused,
    /// A SCSI IO (or fast-path, or PCIe-encapsulated) request completed
    /// with no error and no reply frame.
    Success {
        /// The queue.
        msix: u8,
        /// The request.
        smid: u16,
    },
    /// `MPI2_ADDRESS_REPLY_DESCRIPTOR`: the reply is in a reply frame.
    /// `smid` zero is an unsolicited (event) reply.
    Address {
        /// The queue.
        msix: u8,
        /// The request, or zero.
        smid: u16,
        /// The reply frame's low 32 address bits.
        frame: u32,
    },
    /// A type this driver never requests (target mode, RAID accelerator).
    Other {
        /// `ReplyFlags`.
        flags: u8,
        /// The queue.
        msix: u8,
        /// `DescriptorTypeDependent1`.
        smid: u16,
    },
}

impl ReplyDescriptor {
    /// Decode a descriptor word.
    #[inline]
    #[must_use]
    pub const fn decode(w: u64) -> Self {
        let lo = w as u32;
        let hi = (w >> 32) as u32;
        let flags = lo as u8 & RPY_FLAGS_TYPE_MASK;
        if lo == u32::MAX || hi == u32::MAX || flags == RPY_FLAGS_UNUSED {
            return Self::Unused;
        }
        let msix = (lo >> 8) as u8;
        let smid = (lo >> 16) as u16;
        match flags {
            RPY_FLAGS_SCSI_IO_SUCCESS
            | RPY_FLAGS_FAST_PATH_SCSI_IO_SUCCESS
            | RPY_FLAGS_PCIE_ENCAPSULATED_SUCCESS => Self::Success { msix, smid },
            RPY_FLAGS_ADDRESS_REPLY => Self::Address {
                msix,
                smid,
                frame: hi,
            },
            _ => Self::Other { flags, msix, smid },
        }
    }

    /// The queue and request of a posted descriptor of any type
    /// (`MSIxIndex`, `SMID`); `None` for [`Self::Unused`].
    #[inline]
    #[must_use]
    pub const fn posted(self) -> Option<(u8, u16)> {
        match self {
            Self::Unused => None,
            Self::Success { msix, smid }
            | Self::Address { msix, smid, .. }
            | Self::Other { msix, smid, .. } => Some((msix, smid)),
        }
    }

    /// The word an IOC writes for this descriptor (for models and tests).
    #[inline]
    #[must_use]
    pub const fn encode(self) -> u64 {
        match self {
            Self::Unused => UNUSED,
            Self::Success { msix, smid } => {
                RPY_FLAGS_SCSI_IO_SUCCESS as u64 | (msix as u64) << 8 | (smid as u64) << 16
            }
            Self::Address { msix, smid, frame } => {
                RPY_FLAGS_ADDRESS_REPLY as u64
                    | (msix as u64) << 8
                    | (smid as u64) << 16
                    | (frame as u64) << 32
            }
            Self::Other { flags, msix, smid } => {
                (flags & RPY_FLAGS_TYPE_MASK) as u64 | (msix as u64) << 8 | (smid as u64) << 16
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layouts_match_mpi2_h() {
        // RequestFlags 0x00, MSIxIndex 0x01, SMID 0x02, LMID 0x04, DevHandle 0x06.
        let w = RequestDescriptor::ScsiIo {
            msix: 3,
            smid: 0x1234,
            dev_handle: 0xabcd,
        }
        .encode();
        assert_eq!(w.to_le_bytes(), [0x00, 3, 0x34, 0x12, 0, 0, 0xcd, 0xab]);
        let w = RequestDescriptor::Default { msix: 0, smid: 7 }.encode();
        assert_eq!(w.to_le_bytes(), [0x08, 0, 7, 0, 0, 0, 0, 0]);
        let w = RequestDescriptor::HighPriority { msix: 1, smid: 9 }.encode();
        assert_eq!(w.to_le_bytes(), [0x06, 1, 9, 0, 0, 0, 0, 0]);
        // ReplyFlags 0x00, MSIxIndex 0x01, SMID 0x02, ReplyFrameAddress 0x04.
        let r = ReplyDescriptor::decode(u64::from_le_bytes([1, 2, 5, 0, 0x00, 0x10, 0, 0]));
        assert_eq!(
            r,
            ReplyDescriptor::Address {
                msix: 2,
                smid: 5,
                frame: 0x1000
            }
        );
        assert_eq!(ReplyDescriptor::decode(UNUSED), ReplyDescriptor::Unused);
        assert_eq!(
            ReplyDescriptor::decode(0xffff_ffff_0000_0000),
            ReplyDescriptor::Unused
        );
        assert_eq!(
            ReplyDescriptor::decode(0x0000_0000_ffff_ffff),
            ReplyDescriptor::Unused
        );
        assert_eq!(ReplyDescriptor::decode(0x0f), ReplyDescriptor::Unused);
        assert_eq!(
            ReplyDescriptor::decode(0x0006_0306),
            ReplyDescriptor::Success { msix: 3, smid: 6 }
        );
    }

    fn any_request() -> impl Strategy<Value = RequestDescriptor> {
        (0u8..4, any::<u8>(), any::<u16>(), any::<u16>()).prop_map(|(k, msix, smid, h)| match k {
            0 => RequestDescriptor::ScsiIo {
                msix,
                smid,
                dev_handle: h,
            },
            1 => RequestDescriptor::FastPath {
                msix,
                smid,
                dev_handle: h,
            },
            2 => RequestDescriptor::HighPriority { msix, smid },
            _ => RequestDescriptor::Default { msix, smid },
        })
    }

    proptest! {
        /// Every raw word round-trips but its `LMID`.
        #[test]
        fn request_word_round_trips(w in any::<u64>()) {
            let r = RequestWord::decode(w);
            prop_assert_eq!(r.encode(), w & !0x0000_ffff_0000_0000);
            prop_assert_eq!(RequestWord::decode(r.encode()), r);
            prop_assert_eq!(r.low(), w as u32);
        }

        #[test]
        fn request_round_trips(d in any_request()) {
            prop_assert_eq!(RequestDescriptor::decode(d.encode()), Some(d));
            prop_assert_eq!(RequestDescriptor::decode(d.encode()).unwrap().smid(), d.smid());
        }

        #[test]
        fn reply_round_trips(msix in any::<u8>(), smid in any::<u16>(), frame in 0u32..u32::MAX, ok in any::<bool>()) {
            let d = if ok {
                ReplyDescriptor::Success { msix, smid }
            } else {
                ReplyDescriptor::Address { msix, smid, frame }
            };
            // A word whose low dword is all ones is unused whatever it says.
            if (d.encode() as u32) != u32::MAX {
                prop_assert_eq!(ReplyDescriptor::decode(d.encode()), d);
            }
        }

        #[test]
        fn decode_is_total(w in any::<u64>()) {
            let d = ReplyDescriptor::decode(w);
            if (w as u32) == u32::MAX || (w >> 32) as u32 == u32::MAX {
                prop_assert_eq!(d, ReplyDescriptor::Unused);
            }
            // Every posted type names the queue and request at the same place.
            if let Some((msix, smid)) = d.posted() {
                prop_assert_eq!((msix, smid), ((w >> 8) as u8, (w >> 16) as u16));
            } else {
                prop_assert_eq!(d, ReplyDescriptor::Unused);
            }
        }
    }
}
