//! The mem-buf service: a machine asks another one for memory, in a queue
//! of its own. linux: drivers/soc/qcom/mem_buf/mem-buf-msgq.h.
use crate::{Writer, long, mem, word};

/// What the other machine asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request<'a> {
    /// Allocate memory and give it to the machines in `access`.
    Allocate {
        /// Matches the answer to the request.
        transaction: u32,
        /// Bytes.
        size: u64,
        /// Where the memory comes from.
        source: Source<'a>,
        /// How to give it.
        transfer: mem::Transfer,
        /// Who gets access.
        access: Grants<'a>,
    },
    /// The memory is not used any more.
    Relinquish {
        /// Matches the answer to the request.
        transaction: u32,
        /// Handle from the allocation.
        handle: u32,
        /// Object from the allocation.
        object: u32,
    },
}
/// Where memory comes from. linux: enum `mem_buf_mem_type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source<'a> {
    /// The DMA heap of this name.
    Heap(&'a [u8]),
    /// Free pages.
    Pages,
}
/// The machines of a request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Grants<'a>(&'a [[u8; 4]]);
impl<'a> Grants<'a> {
    /// All of them.
    pub fn iter(&self) -> impl Iterator<Item = mem::Access> + use<'a> {
        self.0.iter().map(|e| mem::Access {
            vmid: u16::from_le_bytes([e[0], e[1]]),
            rights: e[2],
        })
    }
}
/// Bytes of a heap name. linux: `MEM_BUF_MAX_DMAHEAP_NAME_LEN`.
pub const NAME: usize = 128;
impl<'a> Request<'a> {
    /// Decode a message. `None` if it is no request, or malformed.
    pub fn parse(b: &'a [u8]) -> Option<Self> {
        let transaction = word(b, 0)?;
        if usize::try_from(word(b, 8)?).ok()? != b.len() {
            return None;
        }
        match word(b, 4)? {
            0 => {
                let n = usize::try_from(word(b, 28)?).ok()?;
                let end = n.checked_mul(4)?.checked_add(32)?;
                let access = Grants(b.get(32..end)?.as_chunks().0);
                let rest = &b[end..];
                let source = match (word(b, 20)?, rest.len()) {
                    (HEAP, NAME) => {
                        let end = rest.iter().position(|c| *c == 0)?;
                        Source::Heap(&rest[..end])
                    }
                    (PAGES, 0) => Source::Pages,
                    _ => return None,
                };
                Some(Self::Allocate {
                    transaction,
                    size: long(b, 12)?,
                    source,
                    transfer: mem::Transfer::from_raw(u8::try_from(word(b, 24)?).ok()?)?,
                    access,
                })
            }
            2 if b.len() == 20 => Some(Self::Relinquish {
                transaction,
                handle: word(b, 12)?,
                object: word(b, 16)?,
            }),
            _ => None,
        }
    }
}
const HEAP: u32 = 1;
const PAGES: u32 = 2;
/// Answer an allocation: a handle and an object number, or a negative
/// Linux error number.
pub fn allocated(w: &mut Writer<'_>, transaction: u32, result: Result<(u32, u32), i32>) {
    let (code, handle, object) = match result {
        Ok((handle, object)) => (0, handle, object),
        Err(e) => (e.cast_unsigned(), 0, 0),
    };
    w.word(transaction).word(1).word(24);
    w.word(code).word(handle).word(object);
}
/// Confirm that memory came back.
pub fn relinquished(w: &mut Writer<'_>, transaction: u32) {
    w.word(transaction).word(3).word(20).word(0).word(0);
}
