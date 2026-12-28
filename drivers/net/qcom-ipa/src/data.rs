//! Packet and aggregate ownership on GSI queues. The command channel is separate.
//! linux: ipa_endpoint_skb_tx, ipa_endpoint_replenish,
//! ipa_endpoint_status_parse and ipa_cmd_pipeline_clear_wait.
use crate::{
    Commands, Controller, Fault, Invalid, Pipe, Result, State, Version, Wait,
    command::{overlap, range},
    error::engine,
};
use hw::{Barrier, ByteSource, DmaBuffer, Hal, Mmio, Segment, wait::Paced};
use ipa::status::{self, Format, Status};
use qcom_gsi::{ChannelKind, Code, Completion, Part, Queues};

pub mod control;
mod gather;
pub mod pages;
pub use gather::Fragment;
/// Host-owned view over an exact range of completed bytes.
#[derive(Debug)]
pub struct Frame<'a, D> {
    data: &'a D,
    offset: usize,
    bytes: usize,
}
impl<D> Clone for Frame<'_, D> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<D> Copy for Frame<'_, D> {}
impl<D: DmaBuffer> ByteSource for Frame<'_, D> {
    #[inline]
    fn len(&self) -> usize {
        self.bytes
    }
    #[inline]
    fn read_into(&self, at: usize, out: &mut [u8]) {
        assert!(at <= self.bytes && out.len() <= self.bytes - at);
        self.data.read_bytes(self.offset + at, out);
    }
}
impl<'a, D: DmaBuffer> Frame<'a, D> {
    /// Narrow the valid region, preserving the same DMA ownership.
    #[inline]
    pub fn slice(self, at: usize, len: usize) -> Option<Self> {
        if at > self.bytes || len > self.bytes - at {
            return None;
        }
        Some(Self {
            data: self.data,
            offset: self.offset + at,
            bytes: len,
        })
    }
    /// Iterate the validated LAN spans without copying payloads.
    pub fn records(self, format: Format) -> Records<'a, D> {
        Records {
            frame: self,
            format,
            version: Version::V4_11,
        }
    }
    /// [`Self::records`] with the status layout of another generation.
    pub fn records_for(self, format: Format, version: Version) -> Records<'a, D> {
        Records {
            version,
            ..self.records(format)
        }
    }
}
/// One receive span.
#[derive(Debug)]
pub struct Record<'a, D> {
    /// Hardware report.
    pub status: Status,
    /// Packet bytes without alignment padding.
    pub packet: Frame<'a, D>,
    /// Optional checksum trailer.
    pub trailer: Frame<'a, D>,
}

/// Iterator stops at the first incomplete or malformed status.
#[derive(Debug)]
pub struct Records<'a, D> {
    frame: Frame<'a, D>,
    format: Format,
    version: Version,
}
impl<'a, D: DmaBuffer> Iterator for Records<'a, D> {
    type Item = Result<Record<'a, D>>;
    fn next(&mut self) -> Option<Self::Item> {
        let src = self.frame;
        if src.is_empty() {
            return None;
        }
        self.frame.bytes = 0;
        Some((|| {
            let status = match self.version {
                Version::V4_11 => Status::read(&src, 0),
                Version::V5_5 => status::v5::read(&src, 0),
            }
            .map_err(|_| Fault::Report)?;
            let (n, total) = self.format.span(status).map_err(|_| Fault::Report)?;
            let trailer = if n != 0 && self.format.trailer { 8 } else { 0 };
            if total > src.len() {
                return Err(Fault::Report.into());
            }
            self.frame = src.slice(total, src.len() - total).ok_or(Fault::Report)?;
            Ok(Record {
                status,
                packet: src.slice(status::SIZE, n).ok_or(Fault::Report)?,
                trailer: src.slice(total - trailer, trailer).ok_or(Fault::Report)?,
            })
        })())
    }
}
#[derive(Clone, Copy, Debug)]
enum Phase {
    Free,
    Submitted {
        lane: usize,
        length: u16,
        next: usize,
    },
    Received(u16),
    Page {
        length: u16,
        next: usize,
    },
}
/// DMA allocation and outstanding lease.
#[derive(Debug)]
pub struct Buffer<D> {
    dma: D,
    phase: Phase,
}
impl<D> Buffer<D> {
    /// Transfer one allocation to the packet pool.
    pub const fn new(dma: D) -> Self {
        Self {
            dma,
            phase: Phase::Free,
        }
    }
    /// Buffer is held by a GSI transaction or retained page chain.
    pub const fn submitted(&self) -> bool {
        matches!(self.phase, Phase::Submitted { .. } | Phase::Page { .. })
    }
    /// Recover a free buffer after the channel is idle.
    pub fn into_buffers(self) -> D {
        self.dma
    }
}
/// A buffer returned to the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Delivery {
    /// Queue index.
    pub lane: usize,
    /// Physical IPA endpoint.
    pub endpoint: u8,
    /// Buffer index.
    pub slot: usize,
    /// Number of slots returned together, including the first.
    pub fragments: u8,
    /// Actual received bytes or submitted transmit bytes.
    pub length: u16,
    /// Terminal completion code.
    pub code: Code,
    /// Coalescing event identifier.
    pub vector: Option<u8>,
}

/// One event consumer and caller-provided packet slots. GCI channels
/// sharing an event ring with ordinary receive pipes are supported.
#[derive(Debug)]
pub struct Data<'a, 'b, M, D, const N: usize = 1> {
    queue: Queues<'a, M, D, N>,
    pipes: [Pipe; N],
    buffers: &'b mut [Buffer<D>],
}
impl<'a, 'b, M: Mmio, D: DmaBuffer, const N: usize> Data<'a, 'b, M, D, N> {
    /// Validate channel assignments, buffer lengths and all local aliases.
    pub fn new(
        queue: Queues<'a, M, D, N>,
        pipes: [Pipe; N],
        buffers: &'b mut [Buffer<D>],
    ) -> Result<Self> {
        if queue.pending() != 0 || buffers.is_empty() {
            return Err(Invalid::Busy.into());
        }
        let limit = match queue.version() {
            qcom_gsi::Version::V2_11 => Version::V4_11.endpoints(),
            qcom_gsi::Version::V5 => Version::V5_5.endpoints(),
        };
        for (i, &pipe) in pipes.iter().enumerate() {
            let c = queue.channel(i).ok_or(Invalid::Channel)?;
            if pipe.id >= limit
                || pipe.channel != c.id
                || c.kind == ChannelKind::Command
                || pipe.local()?.transmit() != c.kind.producer()
                || pipes[..i].iter().any(|p| p.id == pipe.id)
            {
                return Err(Invalid::Channel.into());
            }
        }
        for (i, slot) in buffers.iter().enumerate() {
            if slot.submitted() {
                return Err(Invalid::Busy.into());
            }
            let s = range(&slot.dma, 1, 1)?;
            queue.check_range(s).map_err(engine)?;
            for other in &buffers[..i] {
                if overlap(s, range(&other.dma, 1, 1)?) {
                    return Err(Invalid::Segment.into());
                }
            }
        }
        Ok(Self {
            queue,
            pipes,
            buffers,
        })
    }
    /// Queue for hardware readiness checks.
    pub const fn queue(&self) -> &Queues<'a, M, D, N> {
        &self.queue
    }
    /// Queue setup, pause, reset or release. The data owner has exclusive
    /// responsibility for staging, publication, completions and cancellation.
    pub fn queue_mut(&mut self) -> &mut Queues<'a, M, D, N> {
        &mut self.queue
    }
    /// Return the channel group and slots after stopping all channels.
    pub fn into_buffers(self) -> (Queues<'a, M, D, N>, &'b mut [Buffer<D>]) {
        (self.queue, self.buffers)
    }
    /// Pipe assigned to this queue index.
    pub fn pipe(&self, lane: usize) -> Result<Pipe> {
        self.pipes.get(lane).copied().ok_or(Invalid::Channel.into())
    }
    /// Host can reuse this slot, invalidating any previous receive data.
    #[inline]
    pub fn available(&self, slot: usize) -> bool {
        self.buffers.get(slot).is_some_and(|b| !b.submitted())
    }
    /// Capacity in bytes.
    pub fn capacity(&self, slot: usize) -> Result<usize> {
        Ok(self.buffers.get(slot).ok_or(Invalid::Slot)?.dma.len())
    }
    /// Write packet headers or payload fragments before staging for transmit.
    #[inline]
    pub fn write(&mut self, slot: usize, at: usize, bytes: &[u8]) -> Result<()> {
        let b = self.buffers.get_mut(slot).ok_or(Invalid::Slot)?;
        if b.submitted() {
            return Err(Invalid::Busy.into());
        }
        if at > b.dma.len() || bytes.len() > b.dma.len() - at {
            return Err(Invalid::Capacity.into());
        }
        b.phase = Phase::Free;
        b.dma.write_bytes(at, bytes);
        Ok(())
    }
    /// Read the exact range from a successfully completed receive.
    #[inline]
    pub fn frame(&self, slot: usize) -> Result<Frame<'_, D>> {
        let b = self.buffers.get(slot).ok_or(Invalid::Slot)?;
        let Phase::Received(n) = b.phase else {
            return Err(Invalid::Slot.into());
        };
        Ok(Frame {
            data: &b.dma,
            offset: 0,
            bytes: usize::from(n),
        })
    }
    /// Reserve one descriptor without ringing its doorbell. On receive,
    /// length is the maximum writable size, including all metadata.
    #[inline]
    pub fn stage(
        &mut self,
        lane: usize,
        slot: usize,
        length: usize,
        interrupt: bool,
    ) -> Result<()> {
        self.stage_packet(lane, slot, length, interrupt, None, None)
    }
    #[inline]
    fn stage_packet(
        &mut self,
        lane: usize,
        slot: usize,
        length: usize,
        interrupt: bool,
        packet: Option<&[u8]>,
        aggregate: Option<u32>,
    ) -> Result<()> {
        let pipe = self.pipe(lane)?;
        let b = self.buffers.get_mut(slot).ok_or(Invalid::Slot)?;
        if b.submitted() {
            return Err(Invalid::Busy.into());
        }
        if length == 0 || length > u16::MAX as usize || length > b.dma.len() {
            return Err(Invalid::Capacity.into());
        }
        if let crate::Direction::Receive(rx) = pipe.local()?.direction
            && let Some(a) = rx.aggregation
            && aggregate.unwrap_or(length as u32)
                < u32::from(a.capacity().ok_or(Invalid::Aggregation)?)
        {
            return Err(Invalid::Aggregation.into());
        }
        let parts = [Part::Data(Segment::new(b.dma.bus_addr(), length as u32))];
        self.queue.validate(lane, &parts).map_err(engine)?;
        // A paused or full queue must leave both caller data and cache
        // ownership intact. Only copy after all admission checks succeed.
        if let Some(bytes) = packet {
            b.dma.write_bytes(0, bytes);
        }
        b.dma.sync_for_device(0, length);
        self.queue
            .stage(lane, &parts, slot as u64, interrupt)
            .map_err(engine)?;
        b.phase = Phase::Submitted {
            lane,
            length: length as u16,
            next: slot,
        };
        Ok(())
    }
    /// Publish all entries on this lane. Returns false if already published.
    #[inline]
    pub fn publish(&mut self, b: &impl Barrier, lane: usize) -> Result<bool> {
        self.queue.publish(b, lane).map_err(engine)
    }
    /// Copy one ordinary packet or aggregate, synchronize it and submit.
    #[inline]
    pub fn send(&mut self, b: &impl Barrier, lane: usize, slot: usize, bytes: &[u8]) -> Result<()> {
        if !self.pipe(lane)?.transmit() {
            return Err(Invalid::Direction.into());
        }
        self.stage_packet(lane, slot, bytes.len(), true, Some(bytes), None)?;
        self.publish(b, lane)?;
        Ok(())
    }
    /// Submit a full receive slot.
    #[inline]
    pub fn post(&mut self, b: &impl Barrier, lane: usize, slot: usize) -> Result<()> {
        if self.pipe(lane)?.transmit() {
            return Err(Invalid::Direction.into());
        }
        self.stage(lane, slot, self.capacity(slot)?, true)?;
        self.publish(b, lane)?;
        Ok(())
    }
    fn complete(&mut self, c: Completion) -> Result<Delivery> {
        let (lane, slot) = self.release(c.transaction)?;
        let pipe = self.pipes[lane];
        let length = if pipe.transmit() {
            c.transaction.bytes as u16
        } else {
            c.reported
        };
        if !pipe.transmit() && c.code.success() {
            self.buffers[slot].phase = Phase::Received(length);
        }
        Ok(Delivery {
            endpoint: pipe.id,
            lane,
            slot,
            length,
            code: c.code,
            fragments: c.transaction.entries,
            vector: c.vector,
        })
    }
    /// Consume a completion including terminal errors. Inspect the code
    /// before parsing a frame. A failed completion also releases the slot.
    #[inline]
    pub fn poll(&mut self, b: &impl Barrier) -> Result<Option<Delivery>> {
        self.queue
            .poll(b)
            .map_err(engine)?
            .map(|v| self.complete(v))
            .transpose()
    }
    /// Reclaim an abandoned slot after confirmed GSI reset or release.
    pub fn cancelled(&mut self) -> Result<Option<usize>> {
        self.queue
            .cancelled()
            .map(|tx| self.release(tx).map(|(_, slot)| slot))
            .transpose()
    }
}
impl<M: Mmio, S: Mmio> Controller<'_, M, S> {
    /// Pipeline tag awaiting the command event or the corresponding receive.
    pub const fn draining(&self) -> Option<u64> {
        self.drain
    }
    /// Drain a tagged packet through a dedicated LAN group. Unrelated
    /// reports are delivered before reposting their receive slot. Resume
    /// with the same tag and objects after cancellation or timeout.
    pub async fn drain<G: Mmio, D: DmaBuffer, L: Mmio, B: DmaBuffer>(
        &mut self,
        h: &impl Hal,
        c: &mut Commands<'_, G, D>,
        lan: &mut Data<'_, '_, L, B>,
        tag: u64,
        mut other: impl FnMut(Record<'_, B>),
    ) -> Result<()> {
        let config = &self.config;
        if self.state != State::Running
            || lan.pipe(0)? != config.pipe(config.lan)?
            || c.channel() != config.pipe(config.command)?.channel
        {
            return Err(Invalid::Channel.into());
        }
        let format = lan
            .pipe(0)?
            .local()?
            .format(config.lan)
            .ok_or(Invalid::Direction)?;
        if let Some(pending) = self.drain {
            if pending != tag {
                return Err(Invalid::Busy.into());
            }
        } else {
            self.check_command(c)?;
            if !lan.queue().published(0) {
                return Err(Invalid::Capacity.into());
            }
            self.version.tag(tag)?;
            c.fence(h, config.lan, tag)?;
            self.drain = Some(tag);
        }
        if c.pending() {
            c.finish(h, config.timeouts.transfer).await?;
        }
        let mut wait = Paced::start(h, Wait::Pipeline, config.timeouts.pipeline);
        loop {
            if let Some(done) = lan.poll(h)? {
                if !done.code.success() {
                    lan.post(h, 0, done.slot)?;
                    return Err(Fault::Completion(done.code as u8).into());
                }
                let mut found = false;
                let mut failure = None;
                for record in lan.frame(done.slot)?.records_for(format, self.version) {
                    match record {
                        Ok(r)
                            if r.status.tag() == Some((config.command, tag))
                                && matches!(r.status, Status::Packet(status::Opcode::Packet, p)
                                        if p.destination() == config.lan && p.exception().is_none() && p.length() == 8) =>
                        {
                            found = true;
                        }
                        Ok(r) => other(r),
                        Err(e) => {
                            failure = Some(e);
                            break;
                        }
                    }
                }
                lan.post(h, 0, done.slot)?;
                if found {
                    self.drain = None;
                }
                if let Some(e) = failure {
                    return Err(e);
                }
                if found {
                    return wait.ready(Ok(()));
                }
            }
            self.alive()?;
            wait.not_yet(tag as u32).await?;
        }
    }
}
