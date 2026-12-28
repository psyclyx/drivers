//! Header, split messages and errors.
//! linux: struct `gh_rm_rpc_hdr`, and hh_rm_core.c of the 5.4 kernel, where
//! the hypervisor was called Haven, for the order of split messages.

/// Longest message of a queue. linux: `GH_MSGQ_MAX_MSG_SIZE_BYTES`.
pub const MESSAGE: usize = 240;
/// Bytes of the header.
pub const HEADER: usize = 8;
/// Longest part of a payload in one message.
pub const PART: usize = MESSAGE - HEADER;
/// Most messages after the first one. linux: `GH_RM_MAX_NUM_FRAGMENTS`.
pub const MAX_MORE: u8 = 62;
/// Longest payload.
pub const MAX_PAYLOAD: usize = PART * (MAX_MORE as usize + 1);

/// What a message is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// The next part of a split message.
    More,
    /// A call.
    Request,
    /// The answer to a call. Its payload starts with an error word.
    Reply,
    /// Something happened.
    Event,
}
/// The first eight bytes of each message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// What it is.
    pub kind: Kind,
    /// Messages that follow the first one, the same in each part.
    pub more: u8,
    /// Matches a reply to its call.
    pub sequence: u16,
    /// Which call or event.
    pub id: u32,
}
impl Header {
    /// Encode it. Upper bits of `more` are lost, see [`parts`].
    pub const fn pack(self) -> [u8; HEADER] {
        let s = self.sequence.to_le_bytes();
        let id = self.id.to_le_bytes();
        // Version 1, two words long.
        let kind = self.kind as u8 | self.more << 2;
        [0x21, kind, s[0], s[1], id[0], id[1], id[2], id[3]]
    }
    /// Split a message into header and payload. `None` if it is too short
    /// or of another version.
    pub fn unpack(message: &[u8]) -> Option<(Self, &[u8])> {
        let (h, rest) = message.split_first_chunk::<HEADER>()?;
        if h[0] != 0x21 {
            return None;
        }
        let header = Self {
            kind: match h[1] & 3 {
                0 => Kind::More,
                1 => Kind::Request,
                2 => Kind::Reply,
                _ => Kind::Event,
            },
            more: h[1] >> 2,
            sequence: u16::from_le_bytes([h[2], h[3]]),
            id: u32::from_le_bytes([h[4], h[5], h[6], h[7]]),
        };
        Some((header, rest))
    }
}
/// Messages after the first one for a payload of `len` bytes, or `None` if
/// it is too long.
pub const fn parts(len: usize) -> Option<u8> {
    let more = len.div_ceil(PART).saturating_sub(1);
    if more <= MAX_MORE as usize {
        Some(more as u8)
    } else {
        None
    }
}
/// Write part `index` of a call to `out`. Returns its length, or `None`
/// after the last part.
pub fn part(
    out: &mut [u8; MESSAGE],
    (id, sequence): (u32, u16),
    payload: &[u8],
    index: u8,
) -> Option<usize> {
    let more = parts(payload.len())?;
    if index > more {
        return None;
    }
    let rest = payload.get(usize::from(index) * PART..)?;
    let part = &rest[..rest.len().min(PART)];
    let header = Header {
        kind: if index == 0 {
            Kind::Request
        } else {
            Kind::More
        },
        more,
        sequence,
        id,
    };
    let (head, body) = out.split_first_chunk_mut::<HEADER>()?;
    *head = header.pack();
    body.get_mut(..part.len())?.copy_from_slice(part);
    Some(HEADER + part.len())
}
