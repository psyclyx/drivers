//! Fast channels: one register for one value, without a message.
use crate::{front, wide};

/// Register to write after the value. linux: struct `scmi_fc_db_info`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Doorbell {
    /// Physical address.
    pub address: u64,
    /// Width in bytes: 1, 2, 4 or 8.
    pub width: u8,
    /// Bits to set.
    pub set: u64,
    /// Bits to keep.
    pub preserve: u64,
}
impl Doorbell {
    /// The value to write over `old`.
    /// linux: `SCMI_PROTO_FC_RING_DB`.
    #[must_use]
    pub const fn value(&self, old: u64) -> u64 {
        self.set | (old & self.preserve)
    }
}
/// A fast channel. linux: struct `scmi_msg_resp_desc_fc`,
/// `scmi_common_fastchannel_init()`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FastChannel {
    /// Physical address of the value.
    pub address: u64,
    /// Bytes of the value.
    pub bytes: u32,
    /// Least microseconds between two writes.
    pub rate_limit_us: u32,
    /// Register to write after the value.
    pub doorbell: Option<Doorbell>,
}
impl FastChannel {
    /// Words of the reply.
    pub const WORDS: usize = 11;
    /// Decode the reply.
    #[must_use]
    pub fn parse(reply: &[u32]) -> Option<Self> {
        let r: [u32; Self::WORDS] = front(reply)?;
        let doorbell = (r[0] & 1 != 0).then(|| Doorbell {
            address: wide(r[5], r[6]),
            width: 1 << ((r[0] >> 1) & 3),
            set: wide(r[7], r[8]),
            preserve: wide(r[9], r[10]),
        });
        Some(Self {
            address: wide(r[2], r[3]),
            bytes: r[4],
            rate_limit_us: r[1] & 0xf_ffff,
            doorbell,
        })
    }
}
