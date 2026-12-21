//! Single owner-authorized PIN operations. Values are borrowed. The
//! driver must not log, retain or automatically retry a submitted code.
use super::{Session, Status};
use crate::radio::{Short, fields, structure};

structure! {
    /// One submitted code.
    Code<'a> {
        id: u8 => "PIN selector.",
        value: Short<'a> => "Supplied code.",
    }
}

structure! {
    /// Code protection setting.
    Setting<'a> {
        id: u8 => "PIN selector.",
        enabled: bool => "Requested protection state.",
        value: Short<'a> => "Supplied code.",
    }
}

structure! {
    /// Credential change.
    Pair<'a> {
        id: u8 => "PIN selector.",
        current: Short<'a> => "Current PIN or PUK as required by this operation.",
        replacement: Short<'a> => "New code.",
    }
}

fields! {
    /// One PIN verification.
    Verify<'a> {
        required {
            0x01 session: Session<'a> => "Target application.",
            0x02 code: Code<'a> => "Code to present.",
        }
        optional { 0x12 token: u32 => "Optional deferred response identifier." }
    }
}

fields! {
    /// One protection setting change.
    Protect<'a> {
        required {
            0x01 session: Session<'a> => "Target application.",
            0x02 setting: Setting<'a> => "Requested state and code.",
        }
        optional { 0x11 token: u32 => "Optional deferred response identifier." }
    }
}

fields! {
    /// One PIN change or PUK-authorized replacement.
    Replace<'a> {
        required {
            0x01 session: Session<'a> => "Target application.",
            0x02 codes: Pair<'a> => "Credential and replacement.",
        }
        optional { 0x11 token: u32 => "Optional deferred response identifier." }
    }
}

structure! {
    /// Authentication attempts reported by the card.
    #[derive(Debug, PartialEq, Eq)]
    Remaining {
        verify: u8 => "Verification attempts remaining.",
        unblock: u8 => "Unblock attempts remaining.",
    }
}

fields! {
    /// PIN operation result, also available on service refusal.
    #[derive(Debug, Default, PartialEq, Eq)]
    Result {
        required {}
        optional {
            0x10 remaining: Remaining => "Card-reported counters.",
            0x12 token: u32 => "Deferred response identifier.",
            0x13 status: Status => "Card command status.",
        }
    }
}
