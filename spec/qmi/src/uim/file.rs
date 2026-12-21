//! UICC files, security attributes and refresh events.
use super::{Session, Status};
use crate::radio::{Long, Octets, Short, Wide, fields, structure};

structure! {
    /// File selection relative to a card or application.
    #[derive(PartialEq, Eq)]
    File<'a> {
        id: u16 => "File identifier.",
        path: Short<'a> => "Little-endian identifiers of the parent directories.",
    }
}

impl<'a> File<'a> {
    /// Pack the directory identifiers, most distant ancestor first.
    /// The path length is an octet count with a one-byte prefix.
    pub fn new(id: u16, directories: &[u16], dst: &'a mut [u8]) -> Option<Self> {
        if directories.len() > 127 {
            return None;
        }
        let bytes = dst.get_mut(..directories.len() * 2)?;
        for (out, dir) in bytes.as_chunks_mut::<2>().0.iter_mut().zip(directories) {
            *out = dir.to_le_bytes();
        }
        Some(Self {
            id,
            path: Octets(bytes),
        })
    }
    /// Iterate over directory numbers. Reject a trailing partial identifier.
    pub fn directories(self) -> Option<impl Iterator<Item = u16> + 'a> {
        let (items, tail) = self.path.0.as_chunks::<2>();
        tail.is_empty()
            .then(|| items.iter().copied().map(u16::from_le_bytes))
    }
}
structure! {
    /// File range.
    #[derive(Debug, PartialEq, Eq)]
    Extent {
        offset: u16 => "Byte offset or record number.",
        length: u16 => "Bytes to read, zero requests the entire value.",
    }
}

structure! {
    /// File update.
    Data<'a> {
        offset: u16 => "Byte offset or record number.",
        bytes: Long<'a> => "Updated content.",
    }
}

fields! {
    /// Read a byte range.
    Read<'a> {
        required {
            0x01 session: Session<'a> => "Target application.",
            0x02 file: File<'a> => "File selection.",
            0x03 extent: Extent => "Requested byte range.",
        }
        optional {
            0x10 token: u32 => "Optional deferred response identifier.",
            0x11 encrypt: bool => "Request encrypted content.",
        }
    }
}

fields! {
    /// Read one or more records.
    ReadRecords<'a> {
        required {
            0x01 session: Session<'a> => "Target application.",
            0x02 file: File<'a> => "File selection.",
            0x03 extent: Extent => "First record and record length.",
        }
        optional {
            0x10 last: u16 => "Last record to read.",
            0x11 token: u32 => "Optional deferred response identifier.",
        }
    }
}

fields! {
    /// Update a byte range or a record.
    Write<'a> {
        required {
            0x01 session: Session<'a> => "Target application.",
            0x02 file: File<'a> => "File selection.",
            0x03 data: Data<'a> => "Updated content and destination.",
        }
        optional { 0x10 token: u32 => "Optional deferred response identifier." }
    }
}

fields! {
    /// Request file metadata.
    Query<'a> {
        required {
            0x01 session: Session<'a> => "Target application.",
            0x02 file: File<'a> => "File selection.",
        }
        optional { 0x10 token: u32 => "Optional deferred response identifier." }
    }
}

fields! {
    /// Transparent file response.
    #[derive(Default)]
    Content<'a> {
        required {}
        optional {
            0x10 status: Status => "Card status.",
            0x11 bytes: Long<'a> => "Returned bytes.",
            0x12 token: u32 => "Deferred response identifier.",
            0x13 encrypted: bool => "Returned content is encrypted.",
        }
    }
}

fields! {
    /// Record file response.
    #[derive(Default)]
    Records<'a> {
        required {}
        optional {
            0x10 status: Status => "Card status.",
            0x11 first: Long<'a> => "Returned record.",
            0x12 additional: Long<'a> => "Additional records.",
            0x13 token: u32 => "Deferred response identifier.",
        }
    }
}

fields! {
    /// File update response.
    #[derive(Debug, Default)]
    Written {
        required {}
        optional {
            0x10 status: Status => "Card status.",
            0x11 token: u32 => "Deferred response identifier.",
        }
    }
}

structure! {
    /// One operation access condition.
    #[derive(Debug)]
    Access {
        logic: u8 => "Combination of required credentials.",
        mask: u16 => "Credential mask.",
    }
}

structure! {
    /// File characteristics.
    Attributes<'a> {
        size: u16 => "Total size in bytes.",
        id: u16 => "File identifier.",
        kind: u8 => "File organization.",
        record_size: u16 => "Bytes in a record.",
        records: u16 => "Record count.",
        read: Access => "Read access requirements.",
        write: Access => "Update access requirements.",
        increase: Access => "Increase access requirements.",
        deactivate: Access => "Deactivate access requirements.",
        activate: Access => "Activate access requirements.",
        raw: Long<'a> => "Raw card response.",
    }
}

fields! {
    /// File metadata response.
    #[derive(Default)]
    Info<'a> {
        required {}
        optional {
            0x10 status: Status => "Card status.",
            0x11 attributes: Attributes<'a> => "File size, organization and access conditions.",
            0x12 token: u32 => "Deferred response identifier.",
        }
    }
}

structure! {
    /// Refresh registration.
    Selection<'a> {
        enabled: bool => "Subscribe to changes.",
        vote: bool => "Require a vote for initialization.",
        files: Wide<'a,File<'a>> => "Watched files.",
    }
}

fields! {
    /// Refresh events for selected files.
    Watch<'a> {
        required {
            0x01 session: Session<'a> => "Target application.",
            0x02 selection: Selection<'a> => "Registration details.",
        }
        optional {}
    }
}

fields! {
    /// Subscribe to all refresh events.
    All<'a> {
        required {
            0x01 session: Session<'a> => "Target application.",
            0x02 enabled: bool => "Enable registration.",
        }
        optional {}
    }
}

fields! {
    /// Refresh completion.
    Complete<'a> {
        required {
            0x01 session: Session<'a> => "Target application.",
            0x02 success: bool => "Host processed the update.",
        }
        optional {}
    }
}

structure! {
    /// Card refresh operation.
    Event<'a> {
        stage: u8 => "Refresh stage.",
        mode: u8 => "Requested refresh behavior.",
        session: Session<'a> => "Target application.",
        files: Wide<'a,File<'a>> => "Files to update.",
    }
}

fields! {
    /// Card refresh indication.
    #[derive(Default)]
    Refresh<'a> {
        required {}
        optional { 0x10 event: Event<'a> => "Pending change." }
    }
}
