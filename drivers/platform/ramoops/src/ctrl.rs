//! One writer or reader over a retained RAM page.
use crate::{
    Config, Error, Fault, Header, Invalid, Result, Stamp,
    kmsg::MAX_HEADER,
    regs::{DATA, SIG, SIZE, START},
    wire::MAGIC,
};
use hw::{Barrier, Diag, Fence, Mmio, Window, lifecycle::enter};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Mapping checked without I/O.
    Attached,
    /// Header accepted or initialized.
    Running,
    /// Read the header again before writing.
    Failed,
    /// Released with retained contents intact.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Failed => Failed,
        Stopped => Stopped,
    }
}

/// One independent zone. The mapping begins at the start of the whole region.
pub struct Controller<M> {
    m: Window<M>,
    capacity: u32,
    signature: u32,
    state: State,
}
impl<M: Mmio> Controller<M> {
    /// Check placement and counter widths without reading or clearing memory.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        let capacity = cfg.capacity()?;
        Ok(Self {
            m: Window::new(m, cfg.offset),
            capacity,
            signature: MAGIC ^ cfg.salt,
            state: State::Attached,
        })
    }
    /// Last completed lifecycle change.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Bytes after the header.
    pub const fn capacity(&self) -> u32 {
        self.capacity
    }

    fn signature(&self) -> Result<u32> {
        let sig = self.m.read(SIG);
        if sig == u32::MAX {
            Err(Error::Gone)
        } else {
            Ok(sig)
        }
    }
    fn inspect(&self) -> Result<Header> {
        let header = Header {
            start: self.m.read(START),
            size: self.m.read(SIZE),
        };
        if self.signature()? != self.signature {
            return Err(Error::Device(Fault::Signature));
        }
        if !header.valid(self.capacity) {
            return Err(Error::Device(Fault::Header));
        }
        Ok(header)
    }
    /// Open the prior contents without writing to the mapping. Call
    /// [`Self::clear`] to replace an absent or damaged header.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<Header> {
        let r = self.inspect();
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }
    /// Drop access without erasing retained data.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) {
        enter(h, &mut self.state, State::Stopped);
    }
    /// Read and validate the live header.
    pub fn header(&self) -> Result<Header> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        self.inspect()
    }
    fn copy_out(&self, mut at: usize, mut dst: &mut [u8]) {
        while !dst.is_empty() && at & 3 != 0 {
            dst[0] = self.m.read(DATA.at(at, 1));
            at += 1;
            dst = &mut dst[1..];
        }
        let (words, tail) = dst.as_chunks_mut::<4>();
        for word in words {
            *word = self.m.read32(DATA.offset + at).to_le_bytes();
            at += 4;
        }
        for b in tail {
            *b = self.m.read(DATA.at(at, 1));
            at += 1;
        }
    }
    fn copy_in(&self, mut at: usize, mut src: &[u8]) {
        while !src.is_empty() && at & 3 != 0 {
            self.m.write(DATA.at(at, 1), src[0]);
            at += 1;
            src = &src[1..];
        }
        let (words, tail) = src.as_chunks::<4>();
        for word in words {
            self.m.write32(DATA.offset + at, u32::from_le_bytes(*word));
            at += 4;
        }
        for &b in tail {
            self.m.write(DATA.at(at, 1), b);
            at += 1;
        }
    }
    /// Copy from a logical byte offset (zero is oldest), up to the end
    /// of the record. Discard the destination on error.
    pub fn read(&self, from: usize, dst: &mut [u8]) -> Result<usize> {
        let header = self.header()?;
        let p = header.read(self.capacity, from, dst.len())?;
        self.copy_out(p.offset, &mut dst[..p.first]);
        self.copy_out(0, &mut dst[p.first..p.first + p.second]);
        if self.inspect()? != header {
            return Err(Error::Device(Fault::Changed));
        }
        Ok(p.first + p.second)
    }
    /// Decode a crash timestamp and the logical offset of its payload.
    pub fn stamp(&self) -> Result<(Stamp, usize)> {
        let mut buf = [0; MAX_HEADER];
        let n = self.read(0, &mut buf)?;
        Stamp::decode(&buf[..n])
    }
    fn commit(&self, b: &(impl Barrier + ?Sized), header: Header, initialize: bool) -> Result<()> {
        // The CPU is the sole producer. Publish the cursor after the data.
        b.fence(Fence::Full);
        self.m.write(SIZE, header.size);
        self.m.write(START, header.start);
        if initialize {
            self.m.write(SIG, self.signature);
        }
        b.fence(Fence::Full);
        if self.inspect()? != header {
            return Err(Error::Device(Fault::Commit));
        }
        Ok(())
    }
    /// Format this zone or zap an old log. Payload bytes are left intact.
    pub fn clear<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        // A cold, erased region can contain all ones. Confirm presence
        // by reading back the complete header after explicit initialization.
        let r = self.commit(h, Header::EMPTY, true);
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }
    /// Append bytes, keeping the newest suffix if the source exceeds
    /// capacity. Returns how many of the source bytes remain in RAM.
    #[inline]
    pub fn append(&mut self, b: &(impl Barrier + ?Sized), src: &[u8]) -> Result<usize> {
        let p = self.header()?.append(self.capacity, src.len())?;
        let saved = &src[p.skip..];
        if !saved.is_empty() {
            let (a, z) = saved.split_at(p.parts.first);
            self.copy_in(p.parts.offset, a);
            self.copy_in(0, z);
            self.commit(b, p.next, false)?;
        }
        Ok(saved.len())
    }
    /// Replace a single dump slot. Preserve the timestamp and truncate
    /// the tail of the dump, as in linux: ramoops_pstore_write.
    pub fn dump(&mut self, b: &(impl Barrier + ?Sized), stamp: Stamp, src: &[u8]) -> Result<usize> {
        let mut buf = [0; MAX_HEADER];
        let prefix = stamp.encode(&mut buf)?;
        let cap = self.capacity as usize;
        let keep = src.len().min(
            cap.checked_sub(prefix.len())
                .ok_or(Error::Invalid(Invalid::Range))?,
        );
        self.header()?;
        self.copy_in(0, prefix);
        self.copy_in(prefix.len(), &src[..keep]);
        let next = Header::EMPTY
            .append(self.capacity, prefix.len() + keep)?
            .next;
        self.commit(b, next, false)?;
        Ok(keep)
    }
}
