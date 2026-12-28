//! The descriptor in shared memory and the messages behind it.
//! linux: struct mbox_desc, struct channel_desc in msm_qmp.c,
//! struct tmecom_msg_hdr in tmecom.c, struct tmelog_get_req_t in tmelog.c

/// SMEM item of the descriptor. linux: `QMP_SMEM_ID`
pub const ITEM: u16 = 629;
/// Bytes of the descriptor.
pub const DESC: usize = 64;
/// "MAIL"
pub const MAGIC: u32 = 0x4d41_494c;
/// A link or channel that is up.
pub const UP: u32 = 0x0000_ffff;
/// A link or channel that is down.
pub const DOWN: u32 = 0xffff_0000;

/// Descriptor offsets.
pub mod desc {
    /// Set by the engine once the rest is valid.
    pub const MAGIC: usize = 0;
    /// Protocol version of the engine.
    pub const VERSION: usize = 4;
    /// Protocol features of the engine.
    pub const FEATURES: usize = 8;
    /// The channel structure of the engine.
    pub const REMOTE: usize = 12;
    /// Our channel structure.
    pub const LOCAL: usize = 36;
    /// Link state in a channel structure.
    pub const LINK: usize = 0;
    /// Acknowledgment of the link state by the other side.
    pub const LINK_ACK: usize = 4;
    /// Channel state.
    pub const CHANNEL: usize = 8;
    /// Acknowledgment of the channel state by the other side.
    pub const CHANNEL_ACK: usize = 12;
    /// Mailbox size, with its length word.
    pub const SIZE: usize = 16;
    /// Mailbox offset from the descriptor.
    pub const OFFSET: usize = 20;
}

/// Bytes in front of a request: a reserved word and a transaction number,
/// which Linux leaves zero.
pub const REQUEST: usize = 8;
/// Bytes in front of a reply: the same and a tag.
pub const REPLY: usize = 12;
/// Longest message without its header. linux: `MBOX_MAX_MSG_LEN`
pub const MAX: usize = 1024;

/// One direction of the mailbox. The first word is the length of the
/// message, zero once the reader is done with it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mailbox {
    /// Offset from the descriptor.
    pub offset: u32,
    /// Bytes, with the length word.
    pub size: u32,
}

impl Mailbox {
    /// The structure is in the shared memory, aligned, behind the
    /// descriptor and has room for a message.
    #[must_use]
    pub const fn fits(self, len: usize) -> bool {
        self.offset as usize >= DESC
            && self.offset.is_multiple_of(4)
            && self.size.is_multiple_of(4)
            && self.size > 4
            && self.end() <= len as u64
    }
    const fn end(self) -> u64 {
        self.offset as u64 + self.size as u64
    }
    /// No byte belongs to both.
    #[must_use]
    pub const fn apart(self, other: Self) -> bool {
        self.end() <= other.offset as u64 || other.end() <= self.offset as u64
    }
    /// Largest message in whole words.
    #[must_use]
    pub const fn room(self) -> u32 {
        self.size - 4
    }
}

/// Ask for the engine's log: a tag and the buffer.
#[must_use]
pub const fn log_request(buffer: u32, capacity: u32) -> [u8; 12] {
    // Tag 280 in front of a byte string.
    const TAG: u32 = 0x4818_01d9;
    let (t, c, b) = (
        TAG.to_le_bytes(),
        capacity.to_le_bytes(),
        buffer.to_le_bytes(),
    );
    [
        t[0], t[1], t[2], t[3], c[0], c[1], c[2], c[3], b[0], b[1], b[2], b[3],
    ]
}
