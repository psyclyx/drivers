//! Extended user identity module operations and asynchronous results.
//! Wire reference: GobiConnectionMgmtAPIStructs.h, UIM section.
use super::{
    SERVICE, Session, Slot, Status,
    file::{Attributes, Refresh},
    pin::Remaining,
};
use crate::radio::{Empty, Long, Short, fields, methods, notices, structure};
fields! {
    /// Select a provisioning or application session.
    Target<'a> {
        required { 0x01 session: Session<'a> => "Active session." }
        optional {}
    }
}

fields! {
    /// Vote on a proposed refresh.
    Vote<'a> {
        required {
            0x01 session: Session<'a> => "Active session.",
            0x02 ok: bool => "Ready for refresh.",
        }
        optional {}
    }
}

structure! {
    /// Card authentication data.
    Challenge<'a> {
        context: u8 => "Security context.",
        data: Long<'a> => "Caller-supplied challenge.",
    }
}

fields! {
    /// Submit a challenge to the selected card application.
    Authentication<'a> {
        required {
            0x01 session: Session<'a> => "Active session.",
            0x02 data: Challenge<'a> => "Context and challenge.",
        }
        optional { 0x10 token: u32 => "Request a deferred response." }
    }
}

fields! {
    /// Card response or deferred response key.
    #[derive(Default)]
    Authenticated<'a> {
        required {}
        optional {
            0x10 status: Status => "Card status.",
            0x11 data: Long<'a> => "Card response.",
            0x12 token: u32 => "Deferred response identifier.",
        }
    }
}

fields! {
    /// Requested card services.
    Query<'a> {
        required {
            0x01 session: Session<'a> => "Active session.",
            0x02 mask: u32 => "Service bits.",
        }
        optional {}
    }
}

fields! {
    /// Card services.
    #[derive(Debug, Default)]
    Services {
        required {}
        optional {
            0x10 fdn: u8 => "Fixed dialing status.",
            0x11 hidden_key: u8 => "Hidden-key protection.",
            0x12 directory: u8 => "Directory index.",
            0x13 esn_changed: bool => "Serial number change.",
            0x14 acl: u8 => "Access control list status.",
        }
    }
}

fields! {
    /// Answer to reset.
    #[derive(Default)]
    Atr<'a> {
        required {}
        optional { 0x10 bytes: Short<'a> => "Card ATR." }
    }
}

fields! {
    /// Deferred transparent-file result.
    Content<'a> {
        required { 0x01 token: u32 => "Original request token." }
        optional {
            0x10 status: Status => "Card status.",
            0x11 bytes: Long<'a> => "File data.",
            0x12 encrypted: bool => "Encrypted content.",
            0x13 length: u16 => "Requested length.",
        }
    }
}

structure! {
    /// Packed fixed-width additional records.
    Records<'a> {
        width: u16 => "Bytes per record.",
        data: &'a [u8] => "Concatenated records.",
    }
}

impl<'a> Records<'a> {
    /// Borrow complete records. Reject a zero width or a partial last record.
    pub fn records(self) -> Option<core::slice::ChunksExact<'a, u8>> {
        let width = usize::from(self.width);
        (width != 0 && self.data.len().is_multiple_of(width)).then(|| self.data.chunks_exact(width))
    }
}
fields! {
    /// Deferred record result.
    Read<'a> {
        required { 0x01 token: u32 => "Original request token." }
        optional {
            0x10 status: Status => "Card status.",
            0x11 first: Long<'a> => "First record.",
            0x12 additional: Records<'a> => "Further records.",
        }
    }
}

fields! {
    /// Deferred write result.
    #[derive(Debug)]
    Written {
        required { 0x01 token: u32 => "Original request token." }
        optional { 0x10 status: Status => "Card status." }
    }
}

fields! {
    /// Deferred file attribute result.
    FileInfo<'a> {
        required { 0x01 token: u32 => "Original request token." }
        optional {
            0x10 status: Status => "Card status.",
            0x11 attributes: Attributes<'a> => "File attributes.",
        }
    }
}

fields! {
    /// Deferred PIN operation result.
    #[derive(Debug)]
    Pin {
        required { 0x01 token: u32 => "Original request token." }
        optional {
            0x10 remaining: Remaining => "Retries left.",
            0x12 status: Status => "Card status.",
        }
    }
}

fields! {
    /// Deferred authentication result.
    Auth<'a> {
        required { 0x01 token: u32 => "Original request token." }
        optional {
            0x10 status: Status => "Card status.",
            0x11 data: Long<'a> => "Card response.",
        }
    }
}

structure! {
    /// One segment of a deferred APDU response.
    Part<'a> {
        token: u32 => "Reassembly key.",
        size: u16 => "Total bytes.",
        offset: u16 => "Byte offset.",
        data: Long<'a> => "Fragment bytes.",
    }
}

impl Part<'_> {
    /// Validate against the advertised size, independently of reassembly order.
    pub fn range(self) -> Option<core::ops::Range<usize>> {
        let len = u16::try_from(self.data.0.len()).ok()?;
        let end = self.offset.checked_add(len)?;
        (len != 0 && end <= self.size).then(|| usize::from(self.offset)..usize::from(end))
    }
}
fields! {
    /// Long APDU response indication.
    Chunk<'a> {
        required { 0x01 part: Part<'a> => "Fragment and reassembly parameters." }
        optional {}
    }
}

fields! {
    /// Session deactivation.
    Closed<'a> {
        required { 0x01 slot: u8 => "Logical slot." }
        optional {
            0x10 aid: Short<'a> => "Application identifier.",
            0x11 channel: u8 => "Closed logical channel.",
        }
    }
}

methods! { SERVICE, 'a;
    /// Report readiness for a card refresh.
    RefreshOk 0x002b (Vote<'a> => Empty)
    /// Query the last refresh event.
    GetLastRefresh 0x002d (Target<'a> => Refresh<'a>)
    /// Submit an authentication challenge.
    Authenticate 0x0034 (Authentication<'a> => Authenticated<'a>)
    /// Close a non-provisioning session.
    CloseSession 0x0035 (Target<'a> => Empty)
    /// Read card feature status.
    GetServiceStatus 0x0036 (Query<'a> => Services)
    /// Read the answer to reset.
    GetAtr 0x0041 (Slot => Atr<'a>)
}

notices! { SERVICE, 'a;
    /// Deferred transparent file content.
    FileRead 0x0020 (Content<'a>)
    /// Deferred record content.
    RecordRead 0x0021 (Read<'a>)
    /// Deferred file write status.
    FileWritten 0x0022 (Written)
    /// Deferred record write status.
    RecordWritten 0x0023 (Written)
    /// Deferred attributes.
    FileAttributes 0x0024 (FileInfo<'a>)
    /// Deferred PIN protection result.
    ProtectionSet 0x0025 (Pin)
    /// Deferred PIN validation result.
    PinVerified 0x0026 (Pin)
    /// Deferred unblock result.
    PinUnblocked 0x0027 (Pin)
    /// Deferred replacement result.
    PinChanged 0x0028 (Pin)
    /// Deferred authentication response.
    AuthDone 0x0034 (Auth<'a>)
    /// One APDU fragment.
    ApduPart 0x003b (Chunk<'a>)
    /// Session closed by card or host.
    SessionClosed 0x0043 (Closed<'a>)
}
