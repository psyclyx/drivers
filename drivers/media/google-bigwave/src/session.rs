//! Owned register images and DMA relocations. The embedding compiles
//! private job words and supplies an authoritative register layout.
//! The public Linux ABI is described by include/uapi/linux/bigo.h.

use crate::{Access, Completion, Field, Invalid, Result, Revision, Stream, Work, regs};
use hw::{Barrier, DmaBuffer, Fence};
use video::{Arena, Memory, Span, Tag};

/// Generation-checked session handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Id {
    pub(crate) slot: u8,
    pub(crate) generation: u64,
}
impl Id {
    /// Position in the controller's table.
    pub const fn index(self) -> usize {
        self.slot as usize
    }
    /// Session generation.
    pub const fn generation(self) -> u64 {
        self.generation
    }
}

/// A job sequence number, unique for this controller's lifetime.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Token {
    pub(crate) id: Id,
    pub(crate) serial: u64,
}
impl Token {
    /// Owning session.
    pub const fn id(self) -> Id {
        self.id
    }
    /// Monotonic submission ordinal.
    pub const fn serial(self) -> u64 {
        self.serial
    }
}

/// Handle for one pinned I/O mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Buffer {
    pub(crate) id: Id,
    pub(crate) index: u8,
    pub(crate) generation: u64,
}
impl Buffer {
    /// Owning session.
    pub const fn id(self) -> Id {
        self.id
    }
    /// Mapping slot.
    pub const fn index(self) -> usize {
        self.index as usize
    }
    /// Monotonic mapping generation.
    pub const fn generation(self) -> u64 {
        self.generation
    }
}

/// Device pointer binding. Supply one per active pointer in ascending
/// register order. Multiple bindings may address one mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Binding {
    /// Register dword index.
    pub word: u16,
    /// Previously installed mapping.
    pub buffer: Buffer,
    /// Nonempty accessed byte range including hardware padding.
    pub span: Span,
}

/// One caller-compiled image. The driver makes a private copy before
/// returning from [`crate::Controller::enqueue`].
#[derive(Debug, Clone, Copy)]
pub struct Job<'a> {
    /// All aperture words. Use zero for every pointer and read-only word.
    pub image: &'a [u32],
    /// Checked relocations in strictly ascending dword order.
    pub bindings: &'a [Binding],
    /// Returned unchanged at retirement.
    pub tag: Tag,
}

/// Checked register layout provided by a trusted codec compiler.
#[derive(Debug, Clone, Copy)]
pub struct Profile<'a>(&'a [Field]);

impl<'a> Profile<'a> {
    /// Validate public fields and require both DMA directions.
    pub fn new(fields: &'a [Field]) -> Result<Self> {
        if fields.len() < usize::from(regs::MIN_WORDS) || fields.len() > usize::from(u16::MAX) {
            return Err(Invalid::Length.into());
        }
        let mut used = 0;
        for (i, &f) in fields.iter().enumerate() {
            f.validate(i as u16)?;
            if let Field::Pointer { access, .. } = f {
                used |= access as u8;
            }
        }
        if used != Access::Both as u8 {
            return Err(Invalid::Access.into());
        }
        Ok(Self(fields))
    }
    /// Original checked rules.
    pub const fn fields(self) -> &'a [Field] {
        self.0
    }
}

pub(crate) struct Mapping<D> {
    pub key: Buffer,
    pub dma: D,
    pub area: Arena,
    pub access: Access,
}
impl<D> Mapping<D> {
    fn address(&self, span: Span, access: Access, alignment: u32) -> Result<u32> {
        if !self.access.allows(access) {
            return Err(Invalid::Access.into());
        }
        resolve(self.area, span, alignment)
    }
}

/// Resolve a checked pointer without truncating 32-bit bus addresses.
pub(crate) fn resolve(area: Arena, span: Span, alignment: u32) -> Result<u32> {
    let s = area.resolve(span).map_err(|_| Invalid::Buffer)?;
    let addr = s.addr.0 as u32;
    if addr == 0 || !alignment.is_power_of_two() || !addr.is_multiple_of(alignment) {
        return Err(Invalid::Buffer.into());
    }
    Ok(addr)
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Pending {
    pub token: Token,
    pub work: Work,
    pub tag: Tag,
    pub used: u64,
}

/// One compiler layout, register shadow, stream and pinned mapping set.
pub struct Session<'a, D, const N: usize> {
    pub(crate) id: Id,
    pub(crate) fields: Profile<'a>,
    pub(crate) image: &'a mut [u32],
    pub(crate) stream: Stream,
    pub(crate) mappings: [Option<Mapping<D>>; N],
    pub(crate) job: Option<Pending>,
    pub(crate) done: Option<Completion>,
    pub(crate) demand: Option<Work>,
}

impl<'a, D: Memory, const N: usize> Session<'a, D, N> {
    pub(crate) fn new(
        id: Id,
        fields: Profile<'a>,
        image: &'a mut [u32],
        stream: Stream,
    ) -> Result<Self> {
        if fields.0.len() != image.len() {
            return Err(Invalid::Length.into());
        }
        stream.load()?;
        Ok(Self {
            id,
            fields,
            image,
            stream,
            mappings: core::array::from_fn(|_| None),
            job: None,
            done: None,
            demand: None,
        })
    }

    /// Current stream configuration.
    pub const fn stream(&self) -> Stream {
        self.stream
    }
    /// Queued or executing job handle.
    pub fn pending(&self) -> Option<Token> {
        self.job.map(|p| p.token)
    }
    /// Completed transaction and the immutable register readback image.
    pub fn result(&self) -> Option<(Completion, &[u32])> {
        self.done.map(|v| (v, &*self.image))
    }
    /// Firmware-visible address and granted access for a live handle.
    pub fn mapping(&self, key: Buffer) -> Result<(Arena, Access)> {
        let m = self.find(key)?;
        Ok((m.area, m.access))
    }
    /// Return register storage and all DMA mappings after close or
    /// independent external DMA isolation.
    pub fn into_buffers(self) -> (&'a mut [u32], [Option<D>; N]) {
        (self.image, self.mappings.map(|m| m.map(|v| v.dma)))
    }
    pub(crate) fn idle(&self) -> Result<()> {
        if self.job.is_some() || self.done.is_some() {
            Err(Invalid::Busy.into())
        } else {
            Ok(())
        }
    }
    pub(crate) fn find(&self, key: Buffer) -> Result<&Mapping<D>> {
        self.mappings
            .get(key.index())
            .and_then(Option::as_ref)
            .filter(|m| m.key == key)
            .ok_or_else(|| Invalid::Buffer.into())
    }
    fn range(key: Buffer, offset: u32, len: usize, m: &Mapping<D>) -> Result<()> {
        let span = Span::new(offset, u32::try_from(len).map_err(|_| Invalid::Buffer)?);
        if m.key != key || !span.fits(m.area.bytes()) {
            return Err(Invalid::Buffer.into());
        }
        Ok(())
    }
    pub(crate) fn write(&mut self, key: Buffer, offset: u32, src: &[u8]) -> Result<()>
    where
        D: DmaBuffer,
    {
        self.idle()?;
        let m = self
            .mappings
            .get_mut(key.index())
            .and_then(Option::as_mut)
            .ok_or(Invalid::Buffer)?;
        Self::range(key, offset, src.len(), m)?;
        m.dma.write_bytes(offset as usize, src);
        m.dma.sync_for_device(offset as usize, src.len());
        Ok(())
    }
    pub(crate) fn read<B: Barrier + ?Sized>(
        &self,
        h: &B,
        key: Buffer,
        offset: u32,
        dst: &mut [u8],
    ) -> Result<()>
    where
        D: DmaBuffer,
    {
        if self.job.is_some() {
            return Err(Invalid::Busy.into());
        }
        let m = self.find(key)?;
        Self::range(key, offset, dst.len(), m)?;
        h.fence(Fence::DmaRead);
        m.dma.sync_for_cpu(offset as usize, dst.len());
        m.dma.read_bytes(offset as usize, dst);
        Ok(())
    }

    pub(crate) fn prepare(&mut self, rev: Revision, token: Token, job: Job<'_>) -> Result<()> {
        self.idle()?;
        if job.image.len() != self.image.len() {
            return Err(Invalid::Length.into());
        }
        let work = Work::parse(rev, job.image)?;
        let mut used = 0;
        let mut access_mask = 0;
        let mut bindings = job.bindings.iter().peekable();
        for (i, (&word, &rule)) in job.image.iter().zip(self.fields.0).enumerate() {
            let index = i as u16;
            rule.check(index, word)?;
            self.image[i] = match rule {
                Field::Pointer {
                    access,
                    alignment,
                    optional,
                } => {
                    if let Some(binding) = bindings.next_if(|b| b.word == index) {
                        let m = self.find(binding.buffer)?;
                        let addr = m.address(binding.span, access, alignment)?;
                        used |= 1u64 << binding.buffer.index();
                        access_mask |= access as u8;
                        addr
                    } else if optional {
                        0
                    } else {
                        return Err(Invalid::Binding(index).into());
                    }
                }
                _ => word,
            };
        }
        if let Some(rest) = bindings.next() {
            return Err(Invalid::Binding(rest.word).into());
        }
        if access_mask != Access::Both as u8 {
            return Err(Invalid::Access.into());
        }
        self.job = Some(Pending {
            token,
            work,
            tag: job.tag,
            used,
        });
        Ok(())
    }

    pub(crate) fn sync(&self, p: Pending, publish: bool) {
        for m in self.mappings.iter().flatten() {
            if p.used & (1 << m.key.index()) == 0 {
                continue;
            }
            if publish {
                m.dma.clean(0, m.dma.bytes());
            } else {
                m.dma.invalidate(0, m.dma.bytes());
            }
        }
    }
}
