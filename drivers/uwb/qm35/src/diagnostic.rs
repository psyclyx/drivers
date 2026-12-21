//! Firmware logs, upper-layer dispatch and crash reports.
//!
//! linux: hsspi_log.c, hsspi_test.c, hsspi_coredump.c.
use crate::{Block, Controller, Fault, Invalid, Layer, Link, Result};
use core::time::Duration;
use hw::{Diag, Instant, Sleep};

fn bad(layer: Layer) -> crate::Error {
    Fault::Layer(layer as u8).into()
}

/// Firmware logging request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    /// Discover available sources.
    Sources,
    /// Query one source.
    Get(u8),
    /// Set a source's verbosity.
    Set {
        /// Module ID.
        id: u8,
        /// Firmware level.
        level: u8,
    },
}
impl Request {
    /// Encode the packed log packet including its command and body size.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        let packet = match self {
            Self::Sources => [3, 0, 0, 0, 0, 0],
            Self::Get(id) => [2, 0, 1, 0, id, 0],
            Self::Set { id, level } => [1, 0, 2, 0, id, level],
        };
        let n = 4 + usize::from(packet[2]);
        dst.get_mut(..n)
            .ok_or(Invalid::Buffer)?
            .copy_from_slice(&packet[..n]);
        Ok(n)
    }
}
/// One firmware logging source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Module<'a> {
    /// Module ID.
    pub id: u8,
    /// Current verbosity.
    pub level: u8,
    /// Name bytes excluding the NUL terminator.
    pub name: &'a [u8],
}
/// Checked module list.
#[derive(Clone, Debug)]
pub struct Modules<'a> {
    bytes: &'a [u8],
    left: u8,
}
impl<'a> Modules<'a> {
    fn parse(raw: &'a [u8]) -> Result<Self> {
        let (&left, bytes) = raw.split_first().ok_or_else(|| bad(Layer::Log))?;
        let modules = Self { bytes, left };
        let mut check = modules.clone();
        for _ in 0..left {
            check.next().ok_or_else(|| bad(Layer::Log))?;
        }
        if !check.bytes.is_empty() {
            return Err(bad(Layer::Log));
        }
        Ok(modules)
    }
}
impl<'a> Iterator for Modules<'a> {
    type Item = Module<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.left == 0 {
            return None;
        }
        let (&[id, level], rest) = self.bytes.split_first_chunk()?;
        let n = rest.iter().position(|v| *v == 0)?;
        self.bytes = &rest[n + 1..];
        self.left -= 1;
        Some(Module {
            id,
            level,
            name: &rest[..n],
        })
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = usize::from(self.left);
        (n, Some(n))
    }
}
impl ExactSizeIterator for Modules<'_> {}
impl core::iter::FusedIterator for Modules<'_> {}

/// Log-channel data.
#[derive(Clone, Debug)]
pub enum Log<'a> {
    /// Raw firmware trace.
    Trace(&'a [u8]),
    /// Reply to a set operation.
    Applied(&'a [u8]),
    /// Current level.
    Level {
        /// Module ID.
        id: u8,
        /// Verbosity.
        level: u8,
    },
    /// Source list.
    Sources(Modules<'a>),
}
impl<'a> Log<'a> {
    /// Parse an exact-length log-channel message.
    pub fn parse(raw: &'a [u8]) -> Result<Self> {
        let err = || bad(Layer::Log);
        let (&[a, b, lo, hi], body) = raw.split_first_chunk().ok_or_else(err)?;
        if usize::from(u16::from_le_bytes([lo, hi])) != body.len() {
            return Err(err());
        }
        match (u16::from_le_bytes([a, b]), body) {
            (0, bytes) => Ok(Self::Trace(bytes)),
            (1, bytes) => Ok(Self::Applied(bytes)),
            (2, &[id, level]) => Ok(Self::Level { id, level }),
            (3, bytes) => Modules::parse(bytes).map(Self::Sources),
            _ => Err(err()),
        }
    }
}
/// Upper-layer message. The caller supplies bounded storage and
/// decides how to retain and report events.
#[derive(Clone, Debug)]
pub enum Event<'a> {
    /// One or more UCI packets.
    Uci(uci::Frames<'a>),
    /// Logging service.
    Log(Log<'a>),
    /// Crash report header or chunk.
    Dump(&'a [u8]),
    /// Test pattern validated byte by byte.
    Test(&'a [u8]),
    /// Other upper-layer block.
    Other(Block<'a>),
}
impl<'a> Block<'a> {
    /// Dispatch a received block without allocation.
    pub fn decode(self) -> Result<Event<'a>> {
        match self.layer() {
            Some(Layer::Uci) => uci::Frames::new(self.bytes)
                .map(Event::Uci)
                .map_err(|e| Fault::Uci(e).into()),
            Some(Layer::Log) => Log::parse(self.bytes).map(Event::Log),
            Some(Layer::Dump) => Ok(Event::Dump(self.bytes)),
            Some(Layer::Test) => {
                if self.bytes.iter().enumerate().any(|(i, v)| *v != i as u8) {
                    return Err(bad(Layer::Test));
                }
                Ok(Event::Test(self.bytes))
            }
            _ => Ok(Event::Other(self)),
        }
    }
}

/// Crash report assembly result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Progress {
    /// A valid header and its expected byte count.
    Header(usize),
    /// A body chunk, with this many bytes now buffered.
    Received(usize),
    /// Complete with matching checksum. Send ACK.
    Complete,
    /// Oversized, malformed, duplicate, timed out or corrupt. Send NACK.
    Rejected,
}
/// Caller-backed crash report receiver. Completion or failure queues
/// a single status message. Never exposes a report before verification.
pub struct Dump<'a> {
    dst: &'a mut [u8],
    len: usize,
    expected: usize,
    checksum: u16,
    sum: u16,
    gap: Duration,
    deadline: Option<Instant>,
    ack: Option<bool>,
    valid: bool,
}
impl<'a> Dump<'a> {
    /// Reset the report receiver. Use [`crate::Timeouts::dump`] as the gap.
    pub const fn new(dst: &'a mut [u8], gap: Duration) -> Self {
        Self {
            dst,
            len: 0,
            expected: 0,
            checksum: 0,
            sum: 0,
            gap,
            deadline: None,
            ack: None,
            valid: false,
        }
    }
    /// Time to call [`Self::expire`] if no more chunks arrive.
    pub const fn deadline(&self) -> Option<Instant> {
        self.deadline
    }
    /// Complete verified bytes. Copy before accepting the next header.
    pub fn report(&self) -> Option<&[u8]> {
        self.valid.then(|| &self.dst[..self.len])
    }
    /// Current reception status for the dump channel.
    pub fn status(&self) -> Option<[u8; 2]> {
        self.ack.map(|v| [2, u8::from(v)])
    }
    /// Clear status only after successfully sending [`Self::status`].
    pub fn sent(&mut self) {
        self.ack = None;
    }
    fn finish(&mut self, ok: bool) -> Progress {
        self.deadline = None;
        self.ack = Some(ok);
        self.valid = ok;
        if ok {
            Progress::Complete
        } else {
            Progress::Rejected
        }
    }
    /// Timeout an incomplete report and queue its negative status.
    pub fn expire(&mut self, now: Instant) -> bool {
        if self.deadline.is_some_and(|t| now >= t) {
            self.finish(false);
            true
        } else {
            false
        }
    }
    /// Accept one complete crash report channel block.
    pub fn push(&mut self, now: Instant, bytes: &[u8]) -> Result<Progress> {
        if self.ack.is_some() {
            return Err(Invalid::Pending.into());
        }
        if self.expire(now) {
            return Ok(Progress::Rejected);
        }
        let progress = match bytes {
            &[0, a, b, c, d, lo, hi] if self.deadline.is_none() => {
                let size = u32::from_le_bytes([a, b, c, d]) as usize;
                if size == 0 || size > self.dst.len() {
                    return Ok(self.finish(false));
                }
                self.expected = size;
                self.checksum = u16::from_le_bytes([lo, hi]);
                self.len = 0;
                self.sum = 0;
                self.valid = false;
                Progress::Header(size)
            }
            [1, chunk @ ..]
                if self.deadline.is_some()
                    && !chunk.is_empty()
                    && chunk.len() <= self.expected - self.len =>
            {
                let end = self.len + chunk.len();
                self.dst[self.len..end].copy_from_slice(chunk);
                for &byte in chunk {
                    self.sum = self.sum.wrapping_add(u16::from(byte));
                }
                self.len = end;
                if self.len == self.expected {
                    return Ok(self.finish(self.sum == self.checksum));
                }
                Progress::Received(self.len)
            }
            _ => return Ok(self.finish(false)),
        };
        self.deadline = Some(now.saturating_add(self.gap));
        Ok(progress)
    }
    /// Send ACK or NACK, retaining the status on transfer failure.
    pub async fn acknowledge<L: Link + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<L::Pin>,
        l: &mut L,
        h: &H,
    ) -> Result<()> {
        let bytes = self.status().ok_or(Invalid::State)?;
        c.send(l, h, Layer::Dump, &bytes).await?;
        self.sent();
        Ok(())
    }
}
