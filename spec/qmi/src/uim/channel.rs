//! Card commands and logical channels.
use super::Status;
use crate::radio::{Long, Short, fields, structure};

fields! {
    /// Single APDU transfer.
    Transfer<'a> {
        required {
            0x01 slot: u8 => "Logical card slot.",
            0x02 command: Long<'a> => "Command bytes.",
        }
        optional {
            0x10 channel: u8 => "Logical channel.",
            0x11 procedure: u8 => "Procedure byte policy.",
        }
    }
}

structure! {
    /// Descriptor for a response split across indications.
    #[derive(Debug, PartialEq, Eq)]
    Pending {
        size: u16 => "Total response size.",
        token: u32 => "Reassembly key.",
    }
}

fields! {
    /// Card response bytes.
    #[derive(Default)]
    Response<'a> {
        required {}
        optional {
            0x10 data: Long<'a> => "Response APDU including card status bytes.",
            0x11 long: Pending => "Deferred response descriptor.",
        }
    }
}

impl<'a> Response<'a> {
    /// Separate the trailing SW1 and SW2 from a complete response APDU.
    pub fn split(self) -> Option<(&'a [u8], Status)> {
        let (data, &[sw1, sw2]) = self.data?.0.split_last_chunk()?;
        Some((data, Status { sw1, sw2 }))
    }
}
fields! {
    /// Open a logical channel.
    Open<'a> {
        required { 0x01 slot: u8 => "Logical card slot." }
        optional {
            0x10 aid: Short<'a> => "Application identifier.",
            0x11 fci: u8 => "Requested file control information.",
        }
    }
}

fields! {
    /// Logical channel operation.
    Change<'a> {
        required { 0x01 slot: u8 => "Logical card slot." }
        optional {
            0x10 aid: Short<'a> => "Identifier for opening a channel.",
            0x11 channel: u8 => "Existing channel to close.",
            0x12 fci: u8 => "Requested file control information.",
            0x13 terminate: bool => "Terminate the selected application.",
        }
    }
}

fields! {
    /// Result of a channel operation.
    #[derive(Default)]
    Opened<'a> {
        required {}
        optional {
            0x10 channel: u8 => "Assigned logical channel.",
            0x11 status: Status => "Card command status.",
            0x12 select: Short<'a> => "Data returned by application selection.",
        }
    }
}
