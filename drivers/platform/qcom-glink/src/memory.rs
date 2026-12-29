//! Storage for native FIFOs. linux: qcom_glink_smem.c and
//! qcom_glink_rpm.c, and qcom_glink_spss.c of SM8850. SMEM is coherent DRAM, RPM uses aligned MMIO.
//! Neither transport owns the IPCC interrupt line.
use crate::{Error, Fault, Invalid, Result, error::smem, fifo::Pipe, regs};
use hw::{Barrier, DmaBuffer, Fence, Hal, Mmio};
use qcom_smem::{Controller as Smem, Item, Target};
/// SMEM_GLINK_NATIVE_XPRT_DESCRIPTOR.
pub const DESCRIPTORS: u16 = 478;
/// AP to remote FIFO.
pub const TX_FIFO: u16 = 479;
/// Remote to AP FIFO.
pub const RX_FIFO: u16 = 480;
/// Descriptor area includes four reserved dwords.
pub const DESCRIPTOR_SIZE: usize = 32;
/// Each FIFO of the secure processor. linux: SPSS_TX_FIFO_SIZE
pub const SPSS_FIFO: usize = 2048;
/// Tail, head and length of both, in front. linux: glink_spss_cfg
pub const SPSS_HEADER: usize = 24;
/// The one item with both FIFOs of the secure processor.
pub const SPSS_SIZE: usize = SPSS_HEADER + 2 * SPSS_FIFO;
/// linux: glink_rpm_parse_toc.
pub const TOC_SIZE: usize = 256;
/// RPM transport directory magic.
pub const TOC_MAGIC: u32 = 0x6772_7430;
/// AP-to-RPM FIFO identifier.
pub const RPM_TX: u32 = 0x6170_3272;
/// RPM-to-AP FIFO identifier.
pub const RPM_RX: u32 = 0x7232_6170;
const BAD: Error = Error::Device(Fault::Geometry);

/// FIFO memory with either a coherent or a word-addressed access path.
/// The driver always uses validated, mapping-relative, aligned offsets.
/// An implementation synchronizes each transferred range with the peer.
pub trait Memory {
    /// Mapped bytes.
    fn capacity(&self) -> usize;
    /// SMEM bus address, or None for RPM message RAM.
    fn base(&self) -> Option<u64>;
    /// Copy from a validated word-aligned start. The last word may be partial.
    fn read(&self, offset: usize, b: &mut [u8]);
    /// Publish at a word-aligned start. The last word may be partial.
    fn write(&mut self, offset: usize, b: &[u8]);
    /// Read a single producer or consumer index.
    fn word(&self, offset: usize) -> u32;
    /// Write a single producer or consumer index.
    fn put(&mut self, offset: usize, v: u32);
}
impl<B: DmaBuffer> Memory for B {
    #[inline]
    fn capacity(&self) -> usize {
        self.len()
    }
    #[inline]
    fn base(&self) -> Option<u64> {
        Some(self.bus_addr().0)
    }
    #[inline]
    fn read(&self, i: usize, b: &mut [u8]) {
        self.sync_for_cpu(i, b.len());
        self.read_bytes(i, b);
    }
    #[inline]
    fn write(&mut self, i: usize, b: &[u8]) {
        self.write_bytes(i, b);
        self.sync_for_device(i, b.len());
    }
    #[inline]
    fn word(&self, i: usize) -> u32 {
        self.sync_for_cpu(i, 4);
        self.read_u32_le(i)
    }
    #[inline]
    fn put(&mut self, i: usize, v: u32) {
        self.write_u32_le(i, v);
        self.sync_for_device(i, 4);
    }
}
/// An RPM message RAM mapping, including its trailing directory.
pub struct Rpm<M> {
    m: M,
    len: usize,
}
impl<M: Mmio> Rpm<M> {
    /// Map exactly the RPM message RAM window supplied by the caller.
    pub fn new(m: M, len: usize) -> Result<Self> {
        if len < TOC_SIZE + 80 || !len.is_multiple_of(4) || len > u32::MAX as usize {
            return Err(Error::Invalid(Invalid::Memory));
        }
        Ok(Self { m, len })
    }
    fn check(&self, i: usize, len: usize) {
        assert!(i.is_multiple_of(4) && i <= self.len && len <= self.len - i);
    }
    fn parse(&self) -> Result<(Pipe, Pipe)> {
        let table = self.len - TOC_SIZE;
        let magic = self.word(table);
        if magic == u32::MAX {
            return Err(Error::Gone);
        }
        if magic != TOC_MAGIC {
            return Err(BAD);
        }
        let count = self.word(table + 4);
        if count == u32::MAX {
            return Err(Error::Gone);
        }
        if count as usize > (TOC_SIZE - 8) / 12 {
            return Err(BAD);
        }
        let mut rx = None;
        let mut tx = None;
        for i in 0..count as usize {
            let start = table + 8 + i * 12;
            let id = self.word(start);
            let slot = match id {
                RPM_TX => &mut tx,
                RPM_RX => &mut rx,
                u32::MAX => return Err(Error::Gone),
                _ => continue,
            };
            let offset = self.word(start + 4);
            let len = self.word(start + 8);
            if offset == u32::MAX || len == u32::MAX {
                return Err(Error::Gone);
            }
            let pipe = Pipe::rpm(offset as usize, len as usize, table)?;
            if slot.replace(pipe).is_some() {
                return Err(BAD);
            }
        }
        let (tx, rx) = (tx.ok_or(BAD)?, rx.ok_or(BAD)?);
        if tx.tail < rx.data + rx.len && rx.tail < tx.data + tx.len {
            return Err(BAD);
        }
        Ok((tx, rx))
    }
}
impl<M: Mmio> Memory for Rpm<M> {
    fn capacity(&self) -> usize {
        self.len
    }
    fn base(&self) -> Option<u64> {
        None
    }
    fn read(&self, i: usize, b: &mut [u8]) {
        self.check(i, b.len());
        let (full, last) = b.as_chunks_mut::<4>();
        for (n, dst) in full.iter_mut().enumerate() {
            *dst = self.m.read(regs::RAM.at(i / 4 + n, 4)).to_le_bytes();
        }
        if !last.is_empty() {
            last.copy_from_slice(
                &self
                    .m
                    .read(regs::RAM.at(i / 4 + full.len(), 4))
                    .to_le_bytes()[..last.len()],
            );
        }
    }
    fn write(&mut self, i: usize, b: &[u8]) {
        self.check(i, b.len());
        let (full, last) = b.as_chunks::<4>();
        for (n, src) in full.iter().enumerate() {
            self.m
                .write(regs::RAM.at(i / 4 + n, 4), u32::from_le_bytes(*src));
        }
        if !last.is_empty() {
            // GLINK padding is zero up through the next word boundary.
            let mut v = [0; 4];
            v[..last.len()].copy_from_slice(last);
            self.m
                .write(regs::RAM.at(i / 4 + full.len(), 4), u32::from_le_bytes(v));
        }
    }
    #[inline]
    fn word(&self, i: usize) -> u32 {
        self.check(i, 4);
        self.m.read(regs::RAM.at(i / 4, 4))
    }
    #[inline]
    fn put(&mut self, i: usize, v: u32) {
        self.check(i, 4);
        self.m.write(regs::RAM.at(i / 4, 4), v);
    }
}
/// Discovered mapping and cursor locations.
#[derive(Debug, Copy, Clone)]
pub(crate) struct Mapping {
    pub(crate) tx: Pipe,
    pub(crate) rx: Option<Pipe>,
    pub(crate) smem: Option<Shared>,
    len: usize,
}
#[derive(Debug, Copy, Clone)]
pub(crate) struct Shared {
    desc: Item,
    tx: Item,
    target: Target,
}
impl Mapping {
    pub(crate) fn rpm<M: Mmio>(mem: &Rpm<M>) -> Result<Self> {
        let (tx, rx) = mem.parse()?;
        Ok(Self {
            tx,
            rx: Some(rx),
            smem: None,
            len: mem.len,
        })
    }
    pub(crate) async fn shared<M: Mmio, B: DmaBuffer>(
        h: &(impl Hal + ?Sized),
        sm: &mut Smem<M, B>,
        target: Target,
        tx_len: usize,
    ) -> Result<Self> {
        let desc = sm
            .ensure(h, target, DESCRIPTORS, DESCRIPTOR_SIZE)
            .await
            .map_err(smem)?;
        let data = sm.ensure(h, target, TX_FIFO, tx_len).await.map_err(smem)?;
        if desc.len() != DESCRIPTOR_SIZE || desc.overlaps(data) || !desc.offset().is_multiple_of(4)
        {
            return Err(BAD);
        }
        let tx = Pipe::shared(desc.offset(), data.offset(), data.len())?;
        let len = sm.memory().map_err(smem)?.len();
        Ok(Self {
            tx,
            rx: None,
            smem: Some(Shared {
                desc,
                tx: data,
                target,
            }),
            len,
        })
    }
    /// The secure processor takes a single item with both FIFOs in it.
    /// linux: qcom_glink_spss_register
    pub(crate) async fn spss<M: Mmio, B: DmaBuffer>(
        h: &(impl Hal + ?Sized),
        sm: &mut Smem<M, B>,
        target: Target,
    ) -> Result<Self> {
        let item = sm
            .ensure(h, target, DESCRIPTORS, SPSS_SIZE)
            .await
            .map_err(smem)?;
        if item.len() != SPSS_SIZE {
            return Err(BAD);
        }
        let start = item.offset();
        let data = start + SPSS_HEADER;
        Ok(Self {
            tx: Pipe::shared(start, data, SPSS_FIFO)?,
            rx: Some(Pipe::shared(start + 12, data + SPSS_FIFO, SPSS_FIFO)?),
            smem: Some(Shared {
                desc: item,
                tx: item,
                target,
            }),
            len: sm.memory().map_err(smem)?.len(),
        })
    }
    /// Say where the FIFOs of the secure processor are.
    pub(crate) fn place<N: Mmio>(
        &self,
        h: &(impl Barrier + ?Sized),
        mem: &mut impl Memory,
        at: &N,
    ) -> Result<()> {
        let item = self.smem.ok_or(BAD)?.desc;
        for pipe in [Some(self.tx), self.rx].into_iter().flatten() {
            mem.put(pipe.tail + 8, pipe.len as u32);
        }
        self.reset(mem);
        h.fence(Fence::DmaWrite);
        at.write(regs::ADDR, item.bus_addr().0);
        at.write(regs::SIZE, item.len() as u32);
        Ok(())
    }
    /// Every position of a secure processor that has gone.
    /// linux: qcom_glink_spss_unregister
    pub(crate) async fn rewind_spss<M: Mmio, B: DmaBuffer>(
        h: &(impl Hal + ?Sized),
        sm: &mut Smem<M, B>,
        target: Target,
    ) -> Result<()> {
        let Some(item) = sm.get(h, target, DESCRIPTORS).await.map_err(smem)? else {
            return Ok(());
        };
        if item.len() != SPSS_SIZE || !item.offset().is_multiple_of(4) {
            return Err(BAD);
        }
        let mem = sm.memory().map_err(smem)?;
        for word in [0, 4, 12, 16] {
            Memory::put(mem, item.offset() + word, 0);
        }
        Ok(())
    }
    /// Both of our positions at the start, if there are any.
    pub(crate) async fn rewind<M: Mmio, B: DmaBuffer>(
        h: &(impl Hal + ?Sized),
        sm: &mut Smem<M, B>,
        target: Target,
    ) -> Result<()> {
        let Some(desc) = sm.get(h, target, DESCRIPTORS).await.map_err(smem)? else {
            return Ok(());
        };
        if desc.len() != DESCRIPTOR_SIZE || !desc.offset().is_multiple_of(4) {
            return Err(BAD);
        }
        let mem = sm.memory().map_err(smem)?;
        Memory::put(mem, desc.offset() + 4, 0);
        Memory::put(mem, desc.offset() + 8, 0);
        Ok(())
    }
    pub(crate) async fn discover<M: Mmio, B: DmaBuffer>(
        &mut self,
        h: &(impl Hal + ?Sized),
        sm: &mut Smem<M, B>,
    ) -> Result<bool> {
        let shared = self
            .smem
            .ok_or(Error::Unsupported(crate::Unsupported::Mode))?;
        self.check(sm.memory().map_err(smem)?)?;
        if self.rx.is_none() {
            let Some(item) = sm.get(h, shared.target, RX_FIFO).await.map_err(smem)? else {
                return Ok(false);
            };
            if shared.desc.overlaps(item) || shared.tx.overlaps(item) {
                return Err(BAD);
            }
            self.rx = Some(Pipe::shared(
                shared.desc.offset() + 8,
                item.offset(),
                item.len(),
            )?);
        }
        Ok(true)
    }
    pub(crate) fn check(&self, mem: &impl Memory) -> Result<()> {
        let base = self
            .smem
            .map(|d| d.desc.bus_addr().0 - d.desc.offset() as u64);
        if mem.base() != base || mem.capacity() != self.len {
            return Err(Error::Invalid(Invalid::Memory));
        }
        Ok(())
    }
    pub(crate) fn reset(&self, mem: &mut impl Memory) {
        let tail = if let Some(rx) = self.rx {
            rx.tail
        } else {
            self.tx.tail + 8
        };
        mem.put(self.tx.tail + 4, 0);
        mem.put(tail, 0);
    }
}
