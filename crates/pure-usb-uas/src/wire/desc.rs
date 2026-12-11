//! The Pipe Usage class descriptor (UAS 1.0 5.3.3.1, Linux
//! `struct usb_pipe_usage_descriptor`): four bytes after each endpoint
//! descriptor of a UAS altsetting saying which of the four pipes it is.

use pure_hw::ByteSource;

/// `USB_DT_PIPE_USAGE`.
pub const DT_PIPE_USAGE: u8 = 0x24;

/// Which UAS pipe an endpoint is (`CMD_PIPE_ID` ..).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum PipeId {
    /// Command pipe (bulk OUT): Command and Task Management IUs.
    Command = 1,
    /// Status pipe (bulk IN): Sense, Response, Read/Write Ready IUs.
    Status = 2,
    /// Data-in pipe (bulk IN).
    DataIn = 3,
    /// Data-out pipe (bulk OUT).
    DataOut = 4,
}

impl PipeId {
    /// Every pipe, in id order.
    pub const ALL: [Self; 4] = [Self::Command, Self::Status, Self::DataIn, Self::DataOut];

    /// From `bPipeID`: `None` outside `1..=4` (Linux ignores those:
    /// `if (pipe_id > 0 && pipe_id < 5)`).
    #[inline]
    #[must_use]
    pub const fn from_raw(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::Command),
            2 => Some(Self::Status),
            3 => Some(Self::DataIn),
            4 => Some(Self::DataOut),
            _ => None,
        }
    }

    /// Index `0..4` (`pipe_id - 1`).
    #[inline]
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize - 1
    }

    /// Does the pipe carry data from the device (an IN endpoint)?
    #[inline]
    #[must_use]
    pub const fn is_in(self) -> bool {
        matches!(self, Self::Status | Self::DataIn)
    }
}

/// A Pipe Usage descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PipeUsage {
    /// `bPipeID`, raw (values outside `1..=4` are reserved).
    pub pipe_id: u8,
}

impl PipeUsage {
    /// `bLength`.
    pub const SIZE: usize = 4;

    /// Decode at the start of `b`; `None` if it is too short or not a Pipe
    /// Usage descriptor.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < Self::SIZE || b.u8_at(1) != DT_PIPE_USAGE {
            return None;
        }
        Some(Self {
            pipe_id: b.u8_at(2),
        })
    }

    /// Encode.
    #[must_use]
    pub const fn to_bytes(&self) -> [u8; Self::SIZE] {
        [Self::SIZE as u8, DT_PIPE_USAGE, self.pipe_id, 0]
    }

    /// The pipe, if `bPipeID` names one.
    #[must_use]
    pub const fn pipe(&self) -> Option<PipeId> {
        PipeId::from_raw(self.pipe_id)
    }
}

/// The inner loop of Linux `uas_find_endpoints` over one endpoint's
/// class-specific descriptors `extra` (`start..end` of `blob`): walk the
/// descriptors while at least three bytes remain and return the raw
/// `bPipeID` of the first one whose type is `USB_DT_PIPE_USAGE`.
///
/// Linux steps by `bLength` without checking it (the configuration parser
/// has already refused descriptors shorter than two bytes); here a
/// `bLength` below 2 ends the walk, so any input terminates.
#[must_use]
pub fn first_pipe_id<B: ByteSource + ?Sized>(blob: &B, start: usize, end: usize) -> Option<u8> {
    let end = end.min(blob.len());
    let mut at = start;
    while at < end && end - at >= 3 {
        if blob.u8_at(at + 1) == DT_PIPE_USAGE {
            return Some(blob.u8_at(at + 2));
        }
        let len = usize::from(blob.u8_at(at));
        if len < 2 {
            return None;
        }
        at += len;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn walk_finds_first_pipe_usage() {
        // An unrelated 5-byte descriptor, then a pipe usage for pipe 3.
        let b = [5u8, 0x30, 0, 0, 0, 4, 0x24, 3, 0];
        assert_eq!(first_pipe_id(&b[..], 0, b.len()), Some(3));
        // Fewer than three bytes left: nothing.
        assert_eq!(first_pipe_id(&b[..], 7, b.len()), None);
        // A zero bLength stops the walk instead of looping.
        let z = [0u8, 0x30, 0, 0, 4, 0x24, 1, 0];
        assert_eq!(first_pipe_id(&z[..], 0, z.len()), None);
        // Range clamps to the blob.
        assert_eq!(first_pipe_id(&b[..], 5, 100), Some(3));
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 512 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn pipe_usage_roundtrip(id: u8) {
            let d = PipeUsage { pipe_id: id };
            prop_assert_eq!(PipeUsage::parse(&d.to_bytes()), Some(d));
            prop_assert_eq!(d.pipe().is_some(), (1..=4).contains(&id));
            if let Some(p) = d.pipe() {
                prop_assert_eq!(p.index() + 1, usize::from(id));
            }
        }

        #[test]
        fn walk_is_total(blob in proptest::collection::vec(any::<u8>(), 0..64), s in 0usize..80, e in 0usize..80) {
            let r = first_pipe_id(&blob[..], s, e);
            // Whatever it returns is the third byte of a pipe usage header inside the range.
            if let Some(id) = r {
                prop_assert!(blob.windows(3).enumerate().any(|(i, w)| i >= s && i + 3 <= e.min(blob.len()) && w[1] == DT_PIPE_USAGE && w[2] == id));
            }
        }
    }
}
