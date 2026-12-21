//! NGD register windows and paired BAM system pipes.
//!
//! linux: drivers/slimbus/slim-msm.c msm_send_msg_buf,
//! msm_slim_post_tx_msgq, msm_slim_post_rx_msgq and msm_slim_handle_rx.
//! qcom-ngd-ctrl.c qcom_slim_ngd_post_rx_msgq uses whole message buffers.
use crate::{Error, Fault, Frame, Identity, Invalid, Pipes, Result, Unsupported, regs, wire};
use dma::bam::{self, Descriptor, Engine, Flags, Pipe};
use hw::{Barrier, DmaBuffer, Fence, Hal, Kind, Mmio, Segment, error::BusError};
use slimbus::{Access, Logical, Space};

/// Message transport. The caller must not use a transport separately
/// while it belongs to a running controller.
pub trait Mailbox {
    /// Message queue enable bits to OR into NGD_CFG.
    fn bits(&self) -> u32;
    /// Claim assigned DMA resources before enabling message traffic.
    fn start<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        identity: Identity,
    ) -> impl Future<Output = Result<()>>;
    /// Post a single padded frame.
    fn submit<B: Barrier + ?Sized>(&mut self, m: &impl Mmio, b: &B, frame: &Frame) -> Result<()>;
    /// Retire the outstanding transmit buffer. `sent` includes NGD
    /// transmit errors which also return ownership.
    fn complete<B: Barrier + ?Sized>(&mut self, b: &B, sent: bool) -> Result<bool>;
    /// Retire one complete message at most, preserving partial input.
    fn receive<B: Barrier + ?Sized>(&mut self, b: &B, pio: Option<Frame>) -> Result<Option<Frame>>;
    /// Stop all message DMA after disabling the satellite.
    fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> impl Future<Output = Result<()>>;
}

/// Register messages. These require no DMA resources.
#[derive(Debug, Clone, Copy, Default)]
pub struct Pio;
impl Mailbox for Pio {
    fn bits(&self) -> u32 {
        0
    }
    fn start<H: Hal + ?Sized>(
        &mut self,
        _h: &H,
        _identity: Identity,
    ) -> impl Future<Output = Result<()>> {
        core::future::ready(Ok(()))
    }
    fn submit<B: Barrier + ?Sized>(&mut self, m: &impl Mmio, b: &B, frame: &Frame) -> Result<()> {
        for (i, &bytes) in frame.padded().as_chunks::<4>().0.iter().enumerate() {
            m.write(regs::TX_MSG.at(i, 4), u32::from_le_bytes(bytes));
        }
        b.fence(Fence::Full);
        Ok(())
    }
    fn complete<B: Barrier + ?Sized>(&mut self, _b: &B, sent: bool) -> Result<bool> {
        Ok(sent)
    }
    fn receive<B: Barrier + ?Sized>(
        &mut self,
        _b: &B,
        pio: Option<Frame>,
    ) -> Result<Option<Frame>> {
        Ok(pio)
    }
    fn stop<H: Hal + ?Sized>(&mut self, _h: &H) -> impl Future<Output = Result<()>> {
        core::future::ready(Ok(()))
    }
}
/// SPS and Linux DMAengine variants.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Receiver {
    /// SPS producer emits four bytes per descriptor. The NGD transmit
    /// interrupt and consumed descriptor are both required.
    Words,
    /// One DMAengine descriptor per message. Transmit completion is
    /// reported directly by the DMA channel.
    Messages,
}
impl Receiver {
    /// DMA slot size in bytes.
    #[must_use]
    pub const fn bytes(self) -> usize {
        match self {
            Self::Words => 4,
            Self::Messages => 40,
        }
    }
}
/// A caller-provided register slice for one bulk descriptor.
#[derive(Debug, Clone, Copy)]
pub struct Write<'a> {
    /// Initial byte offset of the slice.
    pub offset: u16,
    /// One exact element slice.
    pub data: &'a [u8],
    /// Send repeat-change-value instead of a core value write.
    pub repeat: bool,
}
impl Write<'_> {
    fn frame(self, device: Logical) -> Result<Frame> {
        if self.repeat {
            return Frame::repeat(device, self.offset, self.data);
        }
        let access =
            Access::write(Space::Value, self.offset, self.data).map_err(|_| Invalid::Message)?;
        Frame::element(device, &access, 0)
    }
}

/// Producer slots posted per SPS queue, one short of the 32-entry ring.
pub const MAX_DEPTH: usize = 31;

/// Reassembly cursor for SPS word descriptors.
#[derive(Debug, Default)]
pub(crate) struct Assembly {
    bytes: [u8; wire::PADDED],
    used: usize,
}
impl Assembly {
    pub(crate) fn push(&mut self, word: [u8; 4]) -> Result<Option<Frame>> {
        self.bytes[self.used..self.used + 4].copy_from_slice(&word);
        self.used += 4;
        if self.used < usize::from(self.bytes[0] & 31) {
            return Ok(None);
        }
        let n = self.used;
        self.used = 0;
        Frame::parse(&self.bytes[..n]).map(Some)
    }
}

struct Receive<D> {
    buf: D,
    mode: Receiver,
    depth: usize,
    next: usize,
    partial: Assembly,
}
/// One consumer and one optional producer message path. Use coherent
/// storage for the packed receive slots. Payload buffers must be disjoint
/// from each other, all descriptor rings and every other live mapping.
pub struct Queues<E, D> {
    engine: E,
    pipes: Pipes,
    tx: D,
    rx: Option<Receive<D>>,
    outstanding: Option<Descriptor>,
    ready: bool,
}
fn dma_error(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Dma(k).into(),
    }
}
fn end(buf: &impl DmaBuffer, n: usize) -> Result<u64> {
    if buf.len() < n || !buf.bus_addr().is_aligned(4) {
        return Err(Invalid::Buffer.into());
    }
    let end = buf
        .bus_addr()
        .0
        .checked_add(buf.len() as u64)
        .ok_or(Invalid::Buffer)?;
    if end > bam::LIMIT {
        return Err(Invalid::Buffer.into());
    }
    Ok(end)
}
impl<E: Engine, D: DmaBuffer> Queues<E, D> {
    /// Bind both directions. Each allocation holds at least one full
    /// message. Receive depth is limited by the smaller of the allocated
    /// storage and available ring entries.
    pub fn new(engine: E, pipes: Pipes, tx: D, rx: D, mode: Receiver) -> Result<Self> {
        let mut q = Self::tx_only(engine, pipes, tx)?;
        let rx_end = end(&rx, wire::PADDED.max(mode.bytes()))?;
        if rx.bus_addr().0 < end(&q.tx, wire::PADDED)? && q.tx.bus_addr().0 < rx_end {
            return Err(Invalid::Buffer.into());
        }
        q.rx = Some(Receive {
            buf: rx,
            mode,
            depth: 0,
            next: 0,
            partial: Assembly::default(),
        });
        Ok(q)
    }
    /// Transmit through BAM and receive via PIO. Both pipes of the
    /// engine remain assigned to this controller.
    pub fn tx_only(engine: E, pipes: Pipes, tx: D) -> Result<Self> {
        end(&tx, wire::PADDED)?;
        if Pipes::new(pipes.rx)? != pipes {
            return Err(Invalid::Pipes.into());
        }
        Ok(Self {
            engine,
            pipes,
            tx,
            rx: None,
            outstanding: None,
            ready: false,
        })
    }
    /// Reclaim mappings and engine after shutdown or external isolation.
    #[must_use]
    pub fn into_buffers(self) -> (E, D, Option<D>) {
        (self.engine, self.tx, self.rx.map(|r| r.buf))
    }
    fn post<B: Barrier + ?Sized>(&mut self, b: &B, n: usize) -> Result<()> {
        if self.outstanding.is_some() {
            return Err(Invalid::Pending.into());
        }
        let descriptor = Descriptor::new(Segment::new(self.tx.bus_addr(), n as u32), Flags::EOT);
        self.tx.sync_for_device(0, n);
        self.outstanding = Some(descriptor);
        self.engine
            .submit(b, Pipe::Consumer, &[descriptor])
            .map_err(dma_error)
    }
    pub(crate) fn batch<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        device: Logical,
        writes: &[Write<'_>],
    ) -> Result<()> {
        if !self.ready {
            return Err(Invalid::State.into());
        }
        if self.outstanding.is_some() {
            return Err(Invalid::Pending.into());
        }
        if writes.is_empty() {
            return Err(Invalid::Message.into());
        }
        let mut len = 0;
        for &write in writes {
            let frame = write.frame(device)?;
            let bytes = frame.padded();
            if len + bytes.len() > self.tx.len().min(usize::from(u16::MAX)) {
                return Err(Invalid::Buffer.into());
            }
            len += bytes.len();
        }
        let mut offset = 0;
        for &write in writes {
            let frame = write.frame(device)?;
            let bytes = frame.padded();
            self.tx.write_bytes(offset, bytes);
            offset += bytes.len();
        }
        self.post(b, len)
    }
}
impl<D: DmaBuffer> Receive<D> {
    fn descriptor(&self, index: usize) -> Descriptor {
        let size = self.mode.bytes();
        Descriptor::new(
            Segment::new(self.buf.bus_addr_at(index * size), size as u32),
            Flags::NONE,
        )
    }
    fn post<E: Engine, B: Barrier + ?Sized>(&self, e: &mut E, b: &B, i: usize) -> Result<()> {
        let size = self.mode.bytes();
        self.buf.sync_for_device(i * size, size);
        e.submit(b, Pipe::Producer, &[self.descriptor(i)])
            .map_err(dma_error)
    }
    fn poll<E: Engine, B: Barrier + ?Sized>(&mut self, e: &mut E, b: &B) -> Result<Option<Frame>> {
        // At most one 31-byte frame per pass, even with a busy producer.
        for _ in 0..wire::PADDED / 4 {
            let Some(c) = e.poll(b, Pipe::Producer).map_err(dma_error)? else {
                return Ok(None);
            };
            let index = self.next;
            let n = usize::from(c.bytes);
            let capacity = self.mode.bytes();
            if c.descriptor != self.descriptor(index)
                || n == 0
                || n > capacity
                || self.mode == Receiver::Words && n != 4
            {
                return Err(Fault::Completion.into());
            }
            let offset = index * capacity;
            self.buf.sync_for_cpu(offset, capacity);
            b.fence(Fence::DmaRead);
            let mut data = [0; wire::PADDED];
            let bytes = n.min(data.len());
            self.buf.read_bytes(offset, &mut data[..bytes]);
            self.post(e, b, index)?;
            self.next = (index + 1) % self.depth;
            let frame = match self.mode {
                Receiver::Words => self.partial.push([data[0], data[1], data[2], data[3]])?,
                Receiver::Messages => Some(Frame::parse(&data[..bytes])?),
            };
            if frame.is_none() && c.flags.contains(Flags::EOT) {
                // A partial word sequence ended before its own RL. Don't
                // let a later packet supply the missing bytes.
                self.partial = Assembly::default();
                return Err(Fault::Frame.into());
            }
            if frame.is_some() {
                return Ok(frame);
            }
        }
        Ok(None)
    }
}
impl<E: Engine, D: DmaBuffer> Mailbox for Queues<E, D> {
    fn bits(&self) -> u32 {
        if self.rx.is_some() { 6 } else { 4 }
    }
    async fn start<H: Hal + ?Sized>(&mut self, h: &H, identity: Identity) -> Result<()> {
        if self.ready {
            return Err(Invalid::State.into());
        }
        if identity.pipes()?.ok_or(Unsupported::Queues)? != self.pipes {
            return Err(Invalid::Pipes.into());
        }
        self.engine.start(h).await.map_err(dma_error)?;
        if self.engine.free(Pipe::Consumer) == 0 {
            return Err(Invalid::Buffer.into());
        }
        if let Some(rx) = &mut self.rx {
            rx.depth = self
                .engine
                .free(Pipe::Producer)
                .min(MAX_DEPTH)
                .min(rx.buf.len() / rx.mode.bytes());
            let min = wire::PADDED.div_ceil(rx.mode.bytes());
            if rx.depth < min {
                return Err(Invalid::Buffer.into());
            }
            rx.next = 0;
            rx.partial = Assembly::default();
            for i in 0..rx.depth {
                rx.post(&mut self.engine, h, i)?;
            }
        }
        self.ready = true;
        Ok(())
    }
    fn submit<B: Barrier + ?Sized>(&mut self, _m: &impl Mmio, b: &B, frame: &Frame) -> Result<()> {
        if !self.ready {
            return Err(Invalid::State.into());
        }
        if self.outstanding.is_some() {
            return Err(Invalid::Pending.into());
        }
        self.tx.write_bytes(0, frame.padded());
        self.post(b, frame.padded().len())
    }
    fn complete<B: Barrier + ?Sized>(&mut self, b: &B, sent: bool) -> Result<bool> {
        if let Some(d) = self.outstanding {
            let Some(c) = self.engine.poll(b, Pipe::Consumer).map_err(dma_error)? else {
                return Ok(false);
            };
            if c.descriptor != d || u32::from(c.bytes) != d.segment.len {
                return Err(Fault::Completion.into());
            }
            self.tx.sync_for_cpu(0, usize::from(c.bytes));
            self.outstanding = None;
        }
        Ok(sent
            || self
                .rx
                .as_ref()
                .is_some_and(|r| r.mode == Receiver::Messages))
    }
    fn receive<B: Barrier + ?Sized>(&mut self, b: &B, pio: Option<Frame>) -> Result<Option<Frame>> {
        if !self.ready {
            return Err(Invalid::State.into());
        }
        if let Some(frame) = pio {
            return Ok(Some(frame));
        }
        match &mut self.rx {
            None => Ok(None),
            Some(rx) => rx.poll(&mut self.engine, b),
        }
    }
    async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.engine.stop(h).await.map_err(dma_error)?;
        self.ready = false;
        self.outstanding = None;
        Ok(())
    }
}
