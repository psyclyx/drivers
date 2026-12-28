//! Client map and record header. linux: struct smem_info, struct client_info
//! and struct tlv in smem-mailbox.c.
use crate::{Fault, Result, Unsupported, ring::Ring};
use hw::ByteSource;
/// SMEM item of the mailbox. linux: SMEM_DESCRIPTOR.
pub const ITEM: u16 = 655;
/// SMEM host number of the modem. linux: QCOM_SMEM_HOST_MODEM.
pub const MODEM: u16 = 1;
/// First word of a finished map.
pub const START: u32 = 0xbeef_cafe;
/// Last word of a finished map.
pub const END: u32 = 0x0fed_0fed;
/// Only known map version.
pub const VERSION: u32 = 1;
/// Channels a map can hold.
pub const CLIENTS: usize = 4;
/// Bytes of the client map.
pub const MAP: usize = 80;
/// Bytes of a record header.
pub const HEADER: usize = 4;
/// Record with the sender's counter for the record that follows.
pub const TIME: u16 = 0;
/// Record with client data.
pub const DATA: u16 = 1;
/// Bytes of the time record.
pub const STAMP: usize = HEADER + 8;
/// Head and tail index of one ring.
const INDICES: u32 = 8;
/// One client's pair of rings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Channel {
    /// Number the client asks for.
    pub id: u32,
    /// Records from the modem.
    pub incoming: Ring,
    /// Records to the modem.
    pub outgoing: Ring,
}
/// Read and check the map. `None` means that the modem has not written it.
/// Vendor code checks the cookies and version only. This also refuses a
/// channel that leaves the item, overlaps the map or another channel, repeats
/// a number or has rings that are not whole words.
pub fn map(src: &(impl ByteSource + ?Sized)) -> Result<Option<[Option<Channel>; CLIENTS]>> {
    if src.len() < MAP {
        return Err(Fault::Map.into());
    }
    let word = |i: usize| src.u32_at(4 * i);
    match word(0) {
        0 => return Ok(None),
        START => {}
        _ => return Err(Fault::Map.into()),
    }
    if word(1) != VERSION {
        return Err(Unsupported::Version(word(1)).into());
    }
    if word(3 + 4 * CLIENTS) != END {
        return Err(Fault::Map.into());
    }
    let mut out: [Option<Channel>; CLIENTS] = [None; CLIENTS];
    // Vendor code ignores a count above the four places too.
    let count = (word(2) as usize).min(CLIENTS);
    for i in 0..count {
        let [id, start, read, write] = core::array::from_fn(|n| word(3 + 4 * i + n));
        let c = channel(id, start, [read, write], src.len()).ok_or(Fault::Map)?;
        for other in out[..i].iter().flatten() {
            let apart = c.end() <= other.incoming.base || other.end() <= c.incoming.base;
            if other.id == id || !apart {
                return Err(Fault::Map.into());
            }
        }
        out[i] = Some(c);
    }
    Ok(Some(out))
}
/// Place both rings of one map entry, if they fit in `bytes`.
pub(crate) fn channel(id: u32, start: u32, sizes: [u32; 2], bytes: usize) -> Option<Channel> {
    let [read, write] = sizes;
    // An SMP2P word has 32 bits, one for each client number.
    if id >= 32 || (start as usize) < MAP || !(start | read | write).is_multiple_of(4) {
        return None;
    }
    let second = start.checked_add(INDICES)?.checked_add(read)?;
    let end = second.checked_add(INDICES)?.checked_add(write)?;
    if end as usize > bytes {
        return None;
    }
    Some(Channel {
        id,
        incoming: Ring {
            base: start,
            size: read,
        },
        outgoing: Ring {
            base: second,
            size: write,
        },
    })
}
impl Channel {
    const fn end(self) -> u32 {
        self.outgoing.base + INDICES + self.outgoing.size
    }
}
/// Bytes a record with `length` data bytes takes in the ring, with the time
/// record before it. The modem only accesses whole words.
pub const fn record(length: usize) -> usize {
    (STAMP + HEADER + length).next_multiple_of(4)
}
