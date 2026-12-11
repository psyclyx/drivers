//! Extended headers (`struct mei_ext_meta_hdr` and its TLVs, `hw.h`): the
//! slots between a message header with `extended` set and its payload.
//! Only the virtual tag (`MEI_EXT_HDR_VTAG`) is understood; a GSC header
//! is recognised and reported as such.

use super::hdr::MEI_SLOT_SIZE;

/// `MEI_EXT_HDR_NONE`.
pub const MEI_EXT_HDR_NONE: u8 = 0;
/// `MEI_EXT_HDR_VTAG`.
pub const MEI_EXT_HDR_VTAG: u8 = 1;
/// `MEI_EXT_HDR_GSC`.
pub const MEI_EXT_HDR_GSC: u8 = 2;

/// `sizeof(struct mei_ext_meta_hdr)`.
pub const META_SIZE: usize = 4;
/// The extended header the host sends with a virtual tag: the meta header
/// and one `struct mei_ext_hdr_vtag` (8 bytes).
pub const VTAG_EXT_SIZE: usize = META_SIZE + 4;

/// What an extended header said.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ext {
    /// Bytes the extended header takes (meta header included): what to
    /// skip before the payload.
    pub len: usize,
    /// The virtual tag, if a `MEI_EXT_HDR_VTAG` was present.
    pub vtag: Option<u8>,
    /// A `MEI_EXT_HDR_GSC` was present (not supported here).
    pub gsc: bool,
}

/// Why an extended header did not parse (`-EBADMSG`/`-EPROTO` in
/// `mei_irq_read_handler()` / `mei_cl_irq_read_msg()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExtError {
    /// The meta header, or the size it announces, runs past the message.
    TooLong,
    /// A TLV of unknown type, or one whose length runs past the list.
    BadTlv {
        /// Its type byte.
        kind: u8,
    },
    /// Neither a vtag nor a GSC header.
    Empty,
}

/// Parse the extended header at the start of `b` (the message after its
/// header; `b.len()` the header's `length`). `mei_ext_begin()` /
/// `mei_ext_next()` / `mei_ext_last()` with every bound checked.
pub fn parse(b: &[u8]) -> Result<Ext, ExtError> {
    if b.len() < META_SIZE {
        return Err(ExtError::TooLong);
    }
    let size = usize::from(b[1]) * MEI_SLOT_SIZE;
    let len = META_SIZE + size;
    if len > b.len() {
        return Err(ExtError::TooLong);
    }
    let list = &b[META_SIZE..len];
    let mut ext = Ext {
        len,
        vtag: None,
        gsc: false,
    };
    let mut at = 0;
    // `mei_ext_last()`: stop at the end of the announced list. Each TLV is
    // at least one slot, so this runs at most 255 times.
    while at < list.len() {
        let kind = list[at];
        let tlv = usize::from(list.get(at + 1).copied().unwrap_or(0)) * MEI_SLOT_SIZE;
        if tlv == 0 || at + tlv > list.len() {
            return Err(ExtError::BadTlv { kind });
        }
        match kind {
            MEI_EXT_HDR_VTAG => ext.vtag = Some(list.get(at + 2).copied().unwrap_or(0)),
            MEI_EXT_HDR_GSC => ext.gsc = true,
            _ => return Err(ExtError::BadTlv { kind }),
        }
        at += tlv;
    }
    if ext.vtag.is_none() && !ext.gsc {
        return Err(ExtError::Empty);
    }
    Ok(ext)
}

/// `mei_msg_hdr_init()` + `mei_ext_hdr_set_vtag()`: the extended header
/// carrying `vtag`.
#[must_use]
pub const fn vtag(vtag: u8) -> [u8; VTAG_EXT_SIZE] {
    // meta: count 1, size 1 slot; tlv: type, length 1 slot, vtag, reserved.
    [1, 1, 0, 0, MEI_EXT_HDR_VTAG, 1, vtag, 0]
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn vtag_round_trips() {
        let e = parse(&vtag(7)).unwrap();
        assert_eq!(
            e,
            Ext {
                len: 8,
                vtag: Some(7),
                gsc: false
            }
        );
        assert_eq!(parse(&[0, 0, 0, 0]), Err(ExtError::Empty));
        assert_eq!(parse(&[1, 2, 0, 0, 1, 1, 7, 0]), Err(ExtError::TooLong));
        assert_eq!(
            parse(&[1, 1, 0, 0, 9, 1, 0, 0]),
            Err(ExtError::BadTlv { kind: 9 })
        );
        assert_eq!(
            parse(&[1, 1, 0, 0, 1, 0, 0, 0]),
            Err(ExtError::BadTlv { kind: 1 })
        );
    }

    proptest! {
        /// Total over arbitrary bytes; what parses lies within the input.
        #[test]
        fn parse_is_total(b in prop::collection::vec(any::<u8>(), 0..80)) {
            if let Ok(e) = parse(&b) {
                prop_assert!(e.len <= b.len());
                prop_assert!(e.vtag.is_some() || e.gsc);
            }
        }
    }
}
