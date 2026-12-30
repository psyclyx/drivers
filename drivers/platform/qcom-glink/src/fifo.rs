//! Single-producer, single-consumer FIFOs. linux: glink_smem_rx_avail,
//! glink_smem_tx_avail and glink_rpm_tx_write. Every cursor and frame
//! starts on an eight-byte boundary relative to the data area.
use crate::{
    Error, Fault, Invalid, Result,
    memory::Memory,
    wire::{self, Command, Header},
};
use hw::{Barrier, Fence};
/// Reserve an empty cell so equal head and tail always means empty.
pub const GAP: usize = 8;
/// One additional cell for a READ_NOTIF when normal traffic is blocked.
pub const RESERVE: usize = GAP + 8;
/// Enough space for the longest OPEN and both reserved cells.
pub const MIN: usize = wire::OPEN_SIZE + RESERVE;
const BAD: Error = Error::Device(Fault::Geometry);
/// Number of published bytes. A malformed cursor never indexes memory.
#[inline]
pub const fn available(len: usize, head: usize, tail: usize) -> Option<usize> {
    if len < MIN
        || !len.is_multiple_of(8)
        || !head.is_multiple_of(8)
        || !tail.is_multiple_of(8)
        || head >= len
        || tail >= len
    {
        return None;
    }
    Some(if head >= tail {
        head - tail
    } else {
        len - (tail - head)
    })
}
/// Advance by at most one full circumference.
#[inline]
pub(crate) const fn advance(len: usize, pos: usize, n: usize) -> usize {
    let left = len - pos;
    if n >= left { n - left } else { pos + n }
}
#[derive(Debug, Copy, Clone)]
pub(crate) struct Pipe {
    pub(crate) tail: usize,
    pub(crate) data: usize,
    pub(crate) len: usize,
}
impl Pipe {
    pub(crate) fn rpm(offset: usize, len: usize, limit: usize) -> Result<Self> {
        let data = offset.checked_add(8).ok_or(BAD)?;
        if data > limit || len > limit - data {
            return Err(BAD);
        }
        Self::shared(offset, data, len)
    }
    pub(crate) fn shared(tail: usize, data: usize, len: usize) -> Result<Self> {
        if !tail.is_multiple_of(4) || !data.is_multiple_of(4) || available(len, 0, 0).is_none() {
            return Err(BAD);
        }
        Ok(Self { tail, data, len })
    }
    pub(crate) fn indices(&self, m: &impl Memory) -> Result<(usize, usize, usize)> {
        let tail = m.word(self.tail);
        let head = m.word(self.tail + 4);
        if tail == u32::MAX || head == u32::MAX {
            return Err(Error::Gone);
        }
        let (head, tail) = (head as usize, tail as usize);
        let bytes = available(self.len, head, tail).ok_or(Error::Device(Fault::Cursor))?;
        Ok((head, tail, bytes))
    }
    #[inline]
    fn read(&self, m: &impl Memory, at: usize, bytes: &mut [u8]) {
        let count = bytes.len().min(self.len - at);
        m.read(self.data + at, &mut bytes[..count]);
        if count < bytes.len() {
            m.read(self.data, &mut bytes[count..]);
        }
    }
    #[inline]
    fn write(&self, m: &mut impl Memory, at: usize, bytes: &[u8]) {
        let count = bytes.len().min(self.len - at);
        m.write(self.data + at, &bytes[..count]);
        if count < bytes.len() {
            m.write(self.data, &bytes[count..]);
        }
    }
    /// Inspect one complete frame. Partial publication never advances tail.
    pub(crate) fn next(
        &self,
        m: &impl Memory,
        h: &(impl Barrier + ?Sized),
    ) -> Result<Option<Frame>> {
        let (_, tail, used) = self.indices(m)?;
        self.frame(m, h, tail, used)
    }
    /// The frame that begins at `tail`, if all of it is in the `used` bytes from there.
    pub(crate) fn frame(
        &self,
        m: &impl Memory,
        h: &(impl Barrier + ?Sized),
        tail: usize,
        used: usize,
    ) -> Result<Option<Frame>> {
        if used < wire::HEADER {
            return Ok(None);
        }
        h.fence(Fence::DmaRead);
        let mut bytes = [0; 8];
        self.read(m, tail, &mut bytes);
        if bytes == [0xff; 8] && m.base().is_none() {
            return Err(Error::Gone);
        }
        let header = Header::decode(bytes)?;
        let bad = Error::Device(Fault::Frame);
        let mut left = 0;
        let mut prefix = wire::HEADER;
        let len = match header.command {
            Command::Open => {
                let n = (header.arg & 0xffff) as usize;
                if !(2..=wire::NAME_SIZE).contains(&n) {
                    return Err(bad);
                }
                n
            }
            Command::Intent => {
                if header.arg == 0 {
                    return Err(bad);
                }
                (header.arg as usize).checked_mul(8).ok_or(bad)?
            }
            Command::Data | Command::Continuation => {
                prefix = wire::DATA_HEADER;
                if used < prefix {
                    return Ok(None);
                }
                self.read(m, advance(self.len, tail, 8), &mut bytes);
                if bytes == [0xff; 8] && m.base().is_none() {
                    return Err(Error::Gone);
                }
                let (n, remain) = wire::split(bytes);
                left = remain;
                if n == 0 || n.checked_add(left).is_none() {
                    return Err(bad);
                }
                n as usize
            }
            _ => 0,
        };
        let size = wire::frame_size(prefix, len).ok_or(bad)?;
        if size > self.len - GAP {
            return Err(bad);
        }
        if size > used {
            return Ok(None);
        }
        Ok(Some(Frame {
            header,
            left,
            len,
            pipe: *self,
            tail,
            size,
            prefix,
        }))
    }
    #[inline]
    pub(crate) fn send(
        &self,
        m: &mut impl Memory,
        h: &(impl Barrier + ?Sized),
        msg: Message<'_>,
    ) -> Result<bool> {
        let prefix = if msg.extra.is_some() { 16 } else { 8 };
        let size =
            wire::frame_size(prefix, msg.bytes.len()).ok_or(Error::Invalid(Invalid::Length))?;
        let reserve = if msg.header.command == Command::ReadNotify {
            GAP
        } else {
            RESERVE
        };
        if size > self.len - reserve {
            return Err(Error::Invalid(Invalid::Length));
        }
        let (head, _, used) = self.indices(m)?;
        if size > self.len.saturating_sub(used).saturating_sub(reserve) {
            return Ok(false);
        }
        h.fence(Fence::Full);
        self.write(m, head, &msg.header.bytes());
        if let Some(pair) = msg.extra {
            self.write(m, advance(self.len, head, 8), &pair);
        }
        if !msg.bytes.is_empty() {
            let addr = advance(self.len, head, prefix);
            let remainder = msg.bytes.len() % 8;
            let split = msg.bytes.len() - remainder;
            if split > 0 {
                self.write(m, addr, &msg.bytes[..split]);
            }
            if remainder > 0 {
                let mut last = [0; 8];
                last[..remainder].copy_from_slice(&msg.bytes[split..]);
                self.write(m, advance(self.len, addr, split), &last);
            }
        }
        h.fence(Fence::DmaWrite);
        m.put(self.tail + 4, advance(self.len, head, size) as u32);
        Ok(true)
    }
}
/// Borrowed output. `extra` carries an intent pair or the data sizes.
#[derive(Debug, Copy, Clone)]
pub(crate) struct Message<'a> {
    pub(crate) header: Header,
    pub(crate) extra: Option<[u8; 8]>,
    pub(crate) bytes: &'a [u8],
}
impl Message<'_> {
    pub(crate) const fn command(header: Header) -> Self {
        Self {
            header,
            extra: None,
            bytes: &[],
        }
    }
    pub(crate) const fn intent(cid: u16, size: u32, id: u32) -> Self {
        Self {
            header: Header::new(Command::Intent, cid, 1),
            extra: Some(wire::pair(size, id)),
            bytes: &[],
        }
    }
}
/// A checked frame retained until processed. The peer may reuse its
/// storage only after [Frame::consume].
#[derive(Debug, Copy, Clone)]
pub(crate) struct Frame {
    pub(crate) header: Header,
    pub(crate) left: u32,
    pub(crate) len: usize,
    pipe: Pipe,
    tail: usize,
    size: usize,
    prefix: usize,
}
impl Frame {
    pub(crate) fn payload(&self, m: &impl Memory, dst: &mut [u8]) {
        debug_assert_eq!(dst.len(), self.len);
        self.pipe
            .read(m, advance(self.pipe.len, self.tail, self.prefix), dst);
    }
    pub(crate) fn intent(&self, m: &impl Memory, index: usize) -> (u32, u32) {
        debug_assert!(index < self.len / 8);
        let mut pair = [0; 8];
        self.pipe.read(
            m,
            advance(self.pipe.len, self.tail, 8 + 8 * index),
            &mut pair,
        );
        wire::split(pair)
    }
    /// Where the next one begins.
    pub(crate) const fn end(&self) -> usize {
        advance(self.pipe.len, self.tail, self.size)
    }
    pub(crate) fn consume(self, m: &mut impl Memory, h: &(impl Barrier + ?Sized)) {
        h.fence(Fence::Full);
        m.put(
            self.pipe.tail,
            advance(self.pipe.len, self.tail, self.size) as u32,
        );
    }
}
