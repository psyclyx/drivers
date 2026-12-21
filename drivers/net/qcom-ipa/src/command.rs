//! One outstanding GSI immediate-command transaction. The same DMA objects
//! remain pinned after timeout or cancellation. linux: ipa_cmd_trans_alloc,
//! ipa_cmd_dma_shared_mem_add and ipa_cmd_pipeline_clear_add.
use crate::{
    Fault, Invalid, Result,
    error::{engine, wire},
};
use hw::{Barrier, Bound, BusAddr, DmaBuffer, DmaBytes, Hal, Mmio, Segment};
use ipa::{
    Command,
    command::{self, Dma, Pipeline, Region},
    rule::{self, Pointer},
};
use qcom_gsi::{ChannelKind, Completion, Part, Queues};
/// Maximum descriptors in a single immediate command transaction
/// including the optional final data segment.
pub const MAX: usize = 8;
/// Command scratch allocations. The empty system rule stays pinned
/// until hardware has stopped referencing all filter and routing tables.
#[derive(Debug)]
pub struct Buffers<D> {
    /// Aligned command storage, at least four times [`command::MAX`].
    pub payloads: D,
    /// Staging memory for direct SRAM reads and writes.
    pub data: D,
    /// One 128-byte aligned and padded zero-terminated rule list.
    pub empty: D,
}
pub(crate) fn range(d: &impl DmaBuffer, min: usize, alignment: u64) -> Result<Segment> {
    if d.len() < min
        || d.len() > u16::MAX as usize
        || !d.bus_addr().is_aligned(alignment)
        || d.bus_addr().0.checked_add(d.len() as u64).is_none()
    {
        return Err(Invalid::Buffer.into());
    }
    Ok(Segment::new(d.bus_addr(), d.len() as u32))
}
pub(crate) const fn overlap(a: Segment, b: Segment) -> bool {
    a.addr.0 < b.end() && b.addr.0 < a.end()
}
/// Owns the command channel and its permanent DMA storage.
#[derive(Debug)]
pub struct Commands<'a, M, D> {
    queue: Queues<'a, M, D>,
    buffers: Buffers<D>,
    pending: Option<u16>,
    valid: usize,
}
impl<'a, M: Mmio, D: DmaBuffer> Commands<'a, M, D> {
    /// Validate pinned allocations before writing the zero rule.
    pub fn new(queue: Queues<'a, M, D>, mut buffers: Buffers<D>) -> Result<Self> {
        let c = queue.channel(0).ok_or(Invalid::Channel)?;
        if c.kind != ChannelKind::Command || c.tlvs < 4 || queue.pending() != 0 {
            return Err(Invalid::Channel.into());
        }
        let ranges = [
            range(&buffers.payloads, 4 * command::MAX, 8)?,
            range(&buffers.data, 8, 8)?,
            range(&buffers.empty, rule::BLOCK, rule::BLOCK as u64)?,
        ];
        for (i, &s) in ranges.iter().enumerate() {
            queue.check_range(s).map_err(engine)?;
            if ranges[..i].iter().any(|&other| overlap(s, other)) {
                return Err(Invalid::Segment.into());
            }
        }
        buffers.empty.zero(0, rule::BLOCK);
        buffers.empty.sync_for_device(0, rule::BLOCK);
        Ok(Self {
            queue,
            buffers,
            pending: None,
            valid: 0,
        })
    }
    /// Channel and event queue for setup, control and recovery.
    /// Do not submit unrelated DMA through this dedicated channel.
    pub fn queue_mut(&mut self) -> &mut Queues<'a, M, D> {
        &mut self.queue
    }
    /// Borrow the channel for readiness and assignment checks.
    pub const fn queue(&self) -> &Queues<'a, M, D> {
        &self.queue
    }
    /// Physical GSI channel.
    pub fn channel(&self) -> u8 {
        self.queue.channel(0).map_or(u8::MAX, |c| c.id)
    }
    /// Validated empty list pointer.
    pub fn empty(&self) -> Pointer {
        Pointer::System(self.buffers.empty.bus_addr())
    }
    /// Amount of shared-memory data processable per transfer.
    pub fn capacity(&self) -> usize {
        self.buffers.data.len()
    }
    /// Maximum descriptor count allowed by the hardware and storage.
    pub fn limit(&self) -> usize {
        self.queue.channel(0).map_or(0, |c| {
            MAX.min(usize::from(c.tlvs))
                .min(self.buffers.payloads.len() / command::MAX)
        })
    }
    /// Command memory is leased by the device.
    pub const fn pending(&self) -> bool {
        self.pending.is_some()
    }
    /// Recover allocations after GSI release and retirement of all table users.
    pub fn into_buffers(self) -> (Queues<'a, M, D>, Buffers<D>) {
        (self.queue, self.buffers)
    }
    pub(crate) fn data(&mut self, size: usize) -> Result<&mut D> {
        if self.pending() {
            return Err(Invalid::Busy.into());
        }
        if size == 0 || size > self.capacity() {
            return Err(Invalid::Capacity.into());
        }
        self.valid = 0;
        Ok(&mut self.buffers.data)
    }
    pub(crate) fn stage(&mut self, size: usize, f: impl FnOnce(&mut D)) -> Result<BusAddr> {
        let d = self.data(size)?;
        f(d);
        d.sync_for_device(0, size);
        Ok(d.bus_addr())
    }
    /// Validate and publish a group of commands. Caller-supplied addresses
    /// must stay mapped and DMA-synchronized through successful completion.
    /// The final ordinary packet segment, if present, follows all commands.
    pub fn submit(
        &mut self,
        b: &impl Barrier,
        commands: &[Command],
        tail: Option<Segment>,
    ) -> Result<()> {
        if self.pending() {
            return Err(Invalid::Busy.into());
        }
        let count = commands
            .len()
            .checked_add(usize::from(tail.is_some()))
            .ok_or(Invalid::Capacity)?;
        if commands.is_empty() || count > self.limit() {
            return Err(Invalid::Capacity.into());
        }
        let mut parts = [Part::Nop; MAX];
        let payloads = &mut self.buffers.payloads;
        for (i, &cmd) in commands.iter().enumerate() {
            let p = cmd.encode().map_err(wire)?;
            let offset = i * command::MAX;
            payloads.write_bytes(offset, p.bytes());
            parts[i] = Part::Immediate {
                opcode: p.opcode(),
                payload: Segment::new(payloads.bus_addr_at(offset), p.bytes().len() as u32),
            };
        }
        if let Some(s) = tail {
            parts[commands.len()] = Part::Data(s);
        }
        let parts = &parts[..count];
        self.queue.validate(0, parts).map_err(engine)?;
        payloads.sync_for_device(0, commands.len() * command::MAX);
        self.queue.submit(b, 0, parts, 0, true).map_err(engine)?;
        self.valid = 0;
        self.pending = Some(0);
        Ok(())
    }
    fn complete(&mut self, event: Completion) -> Result<()> {
        if event.transaction.tag != 0 || event.transaction.channel != self.channel() {
            return Err(Fault::Mismatch.into());
        }
        let bytes = usize::from(self.pending.take().ok_or(Fault::Mismatch)?);
        if bytes != 0 {
            self.buffers.data.sync_for_cpu(0, bytes);
        }
        if !event.code.success() {
            return Err(Fault::Completion(event.code as u8).into());
        }
        self.valid = bytes;
        Ok(())
    }
    /// Poll for the active transaction, retaining all DMA when blocked.
    pub fn poll(&mut self, b: &impl Barrier) -> Result<bool> {
        if !self.pending() {
            return Err(Invalid::State.into());
        }
        if let Some(event) = self.queue.poll(b).map_err(engine)? {
            self.complete(event)?;
            Ok(true)
        } else {
            Ok(false)
        }
    }
    /// Await a previously submitted transaction, including one whose first wait timed out.
    pub async fn finish(&mut self, h: &impl Hal, bound: Bound) -> Result<()> {
        if !self.pending() {
            return Err(Invalid::State.into());
        }
        let event = self.queue.wait(h, bound).await.map_err(engine)?;
        self.complete(event)
    }
    /// Recover the command buffers after GSI queue reset or release.
    pub fn cancelled(&mut self) -> Result<bool> {
        let Some(tx) = self.queue.cancelled() else {
            return Ok(false);
        };
        if tx.tag != 0 || tx.channel != self.channel() {
            return Err(Fault::Mismatch.into());
        }
        let bytes = usize::from(self.pending.take().ok_or(Fault::Mismatch)?);
        if bytes != 0 {
            self.buffers.data.sync_for_cpu(0, bytes);
        }
        self.valid = 0;
        Ok(true)
    }
    /// Submit an immediate command batch and wait for GSI completion.
    pub async fn execute(
        &mut self,
        h: &impl Hal,
        bound: Bound,
        commands: &[Command],
    ) -> Result<()> {
        self.submit(h, commands, None)?;
        self.finish(h, bound).await
    }
    /// Copy a staging buffer to local SRAM. The caller supplies a resolved
    /// address such as [`crate::Controller::local`].
    pub fn submit_write(
        &mut self,
        b: &impl Barrier,
        local: u16,
        bytes: &[u8],
        pipeline: Pipeline,
    ) -> Result<()> {
        let n = bytes.len();
        let system = self.stage(n, |d| d.write_bytes(0, bytes))?;
        self.submit(
            b,
            &[memory(
                Region {
                    system,
                    local,
                    size: n as u16,
                },
                pipeline,
            )],
            None,
        )
    }
    /// Initiate a local memory read. Optionally clear counters after sampling.
    pub fn submit_read(
        &mut self,
        b: &impl Barrier,
        local: u16,
        size: u16,
        clear: bool,
        pipeline: Pipeline,
    ) -> Result<()> {
        let system = self.stage(usize::from(size), |_| {})?;
        let cmd = Command::Memory(Dma {
            region: Region {
                system,
                local,
                size,
            },
            read: true,
            clear,
            pipeline,
        });
        self.submit(b, &[cmd], None)?;
        self.pending = Some(size);
        Ok(())
    }
    /// Readback after a successful local memory read. The returned length
    /// limits the valid part of the supplied DMA object.
    pub fn readback(&self) -> Result<(DmaBytes<'_, D>, usize)> {
        if self.pending() || self.valid == 0 {
            return Err(Invalid::State.into());
        }
        Ok((DmaBytes(&self.buffers.data), self.valid))
    }
    /// Submit a full pipeline drain, emitting a tagged packet to the LAN pipe.
    /// Both the command completion and the LAN status must be consumed.
    pub fn fence(&mut self, b: &impl Barrier, destination: u8, tag: u64) -> Result<()> {
        let address = self.stage(8, |d| d.zero(0, 8))?;
        self.submit(
            b,
            &[
                Command::barrier(Pipeline::FULL),
                Command::Packet(destination),
                Command::Tag(tag),
            ],
            Some(Segment::new(address, 8)),
        )
    }
}
pub(crate) const fn memory(region: Region, pipeline: Pipeline) -> Command {
    Command::Memory(Dma {
        region,
        read: false,
        clear: false,
        pipeline,
    })
}
