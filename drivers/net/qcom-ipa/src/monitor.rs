//! Microcontroller event ring and quota, bandwidth and peripheral
//! monitoring. linux: ipa3_uc_setup_event_ring, ipa3_event_ring_hdlr,
//! ipa3_uc_quota_monitor and ipa3_uc_bw_monitor.
use crate::{
    Controller, Fault, Invalid, Result,
    command::{overlap, range},
    uc::Request,
};
use hw::{Barrier, ByteSource, Diag, DmaBuffer, Fence, Hal, Mmio, lifecycle::enter};
/// Register offset for the separate optional IPA_UC_MAILBOX_0 window.
pub const MAILBOX_OFFSET: usize = 0x8_2000;
/// Size of one event.
pub const BYTES: usize = 16;
/// Linux supplies ten event slots and reserves one for wrap detection.
pub const SLOTS: usize = 10;
/// Largest indirect command allocation, addressable with 32 bits.
pub const SCRATCH: usize = 48;
hw::regs! {
    /// Mailbox group zero relative to MAILBOX_OFFSET.
    pub map MAILBOX {
        /// Last released byte position.
        CREDIT: u32 = 0x0;
        /// Next event byte position.
        PRODUCER: u32 = 0x4, unordered;
    }
}

/// Counters sampled by firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sources<'a> {
    /// Peripheral protocol.
    pub protocol: u32,
    /// Sampling interval in milliseconds.
    pub interval: u8,
    /// One to eight byte offsets of 64-bit counters.
    pub offsets: &'a [u16],
}

impl Sources<'_> {
    fn write(self, bytes: &mut [u8]) -> Result<()> {
        if self.offsets.is_empty() || self.offsets.len() > 8 || self.interval == 0 {
            return Err(Invalid::Table.into());
        }
        bytes[0] = self.offsets.len() as u8;
        bytes[1] = self.interval;
        for (entry, &at) in bytes[2..18]
            .as_chunks_mut::<2>()
            .0
            .iter_mut()
            .zip(self.offsets)
        {
            entry.copy_from_slice(&at.to_le_bytes());
        }
        Ok(())
    }
}
/// Firmware threshold command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sampling<'a> {
    /// Byte quota.
    Quota(Sources<'a>, u64),
    /// One to three byte thresholds per interval, empty disables sampling.
    Bandwidth(Sources<'a>, &'a [u64]),
}

impl Sampling<'_> {
    /// Encode the indirect structure and return the IPA 4.11 opcode.
    pub fn encode(self) -> Result<(u8, [u8; SCRATCH])> {
        let mut bytes = [0; SCRATCH];
        let (opcode, sources) = match self {
            Self::Quota(src, quota) => {
                bytes[4..12].copy_from_slice(&quota.to_le_bytes());
                src.write(&mut bytes[12..30])?;
                (21, src)
            }
            Self::Bandwidth(src, thresholds) => {
                if thresholds.len() > 3 {
                    return Err(Invalid::Table.into());
                }
                for (d, x) in bytes[4..28]
                    .as_chunks_mut::<8>()
                    .0
                    .iter_mut()
                    .zip(thresholds)
                {
                    d.copy_from_slice(&x.to_le_bytes());
                }
                src.write(&mut bytes[28..46])?;
                bytes[46] = thresholds.len() as u8;
                bytes[47] = u8::from(thresholds.is_empty());
                (22, src)
            }
        };
        bytes[..4].copy_from_slice(&sources.protocol.to_le_bytes());
        Ok((opcode, bytes))
    }
}
/// Asynchronous firmware event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    /// Peripheral protocol.
    pub protocol: u8,
    /// Interpreted value.
    pub value: Value,
}
/// Reported monitor value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Value {
    /// Threshold index and throughput per interval.
    Bandwidth(u32, u64),
    /// Threshold condition and measured byte count.
    Quota(u32, u64),
    /// Stuck channel, execution environment and timer.
    Blocked(u8, u8, u64),
    /// Recovered channel, execution environment and timer.
    Recovered(u8, u8, u64),
    /// Unknown opcode and parameters.
    Other(u8, u32, u64),
}

impl Report {
    /// Decode a single 16-byte entry.
    pub fn read(bytes: &[u8; BYTES]) -> Self {
        let a = bytes.u32_at(4);
        let b = bytes.u64_at(8);
        let value = match bytes[2] {
            0 => Value::Bandwidth(a, b),
            1 => Value::Quota(a, b),
            2 => Value::Blocked(bytes[4], bytes[5], b),
            3 => Value::Recovered(bytes[4], bytes[5], b),
            op => Value::Other(op, a, b),
        };
        Self {
            protocol: bytes[0],
            value,
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Stage {
    /// Buffers supplied.
    New,
    /// Event ring setup pending.
    Installing,
    /// Sampling available.
    Live,
    /// Sampling update pending.
    Updating,
    /// Recovery requires a hardware reset.
    Lost,
}
hw::staged! {
    Stage {
        New => Attached,
        Installing => Handoff,
        Live => Running,
        Updating => Running,
        Lost => Failed,
    }
}
/// One ring and the shared indirect command workspace. Keep both pinned
/// until microcontroller reset, even if an installation wait timed out.
#[derive(Debug)]
pub struct Monitor<M, D> {
    mailbox: M,
    events: D,
    command: D,
    position: usize,
    state: Stage,
    request: Option<Request>,
}
impl<M: Mmio, D: DmaBuffer> Monitor<M, D> {
    /// Bind a mailbox subwindow and DMA buffers. Event memory requires
    /// coherent or per-entry cache ownership.
    pub fn new(mailbox: M, events: D, command: D) -> Result<Self> {
        let data = range(&events, 2 * BYTES, 16)?;
        let scratch = range(&command, SCRATCH, 8)?;
        if overlap(data, scratch) || scratch.end() > 1 << 32 || !events.len().is_multiple_of(BYTES)
        {
            return Err(Invalid::Segment.into());
        }
        Ok(Self {
            mailbox,
            events,
            command,
            position: 0,
            state: Stage::New,
            request: None,
        })
    }
    /// Current event ring state.
    pub const fn state(&self) -> Stage {
        self.state
    }
    /// Recover buffers after all firmware references have retired.
    pub fn into_buffers(self) -> (D, D) {
        (self.events, self.command)
    }
    fn submit<R: Mmio, S: Mmio>(
        &mut self,
        c: &mut Controller<'_, R, S>,
        h: &impl Hal,
        opcode: u8,
        stage: Stage,
    ) -> Result<()> {
        if c.uc_pending().is_some() || !c.uc_ready() {
            return Err(Invalid::Busy.into());
        }
        self.command.sync_for_device(0, SCRATCH);
        let req = Request {
            opcode,
            argument: self.command.bus_addr().0,
        };
        self.request = Some(req);
        enter(h, &mut self.state, stage);
        c.submit_uc(h, req)
    }
    /// Install the event ring. Resume an interrupted installation with
    /// [`Self::finish`] and the same microcontroller owner.
    pub async fn setup<R: Mmio, S: Mmio>(
        &mut self,
        c: &mut Controller<'_, R, S>,
        h: &impl Hal,
    ) -> Result<()> {
        if self.state != Stage::New {
            return Err(Invalid::State.into());
        }
        self.events.zero(0, self.events.len());
        self.events.sync_for_device(0, self.events.len());
        self.command.zero(0, SCRATCH);
        self.command.write_u64_le(0, self.events.bus_addr().0);
        self.command
            .write_u32_le(8, (self.events.len() / BYTES) as u32);
        self.submit(c, h, 12, Stage::Installing)?;
        self.finish(c, h).await
    }
    /// Enable, update or disable firmware thresholds.
    pub async fn configure<R: Mmio, S: Mmio>(
        &mut self,
        c: &mut Controller<'_, R, S>,
        h: &impl Hal,
        sampling: Sampling<'_>,
    ) -> Result<()> {
        if self.state != Stage::Live {
            return Err(Invalid::State.into());
        }
        let (op, bytes) = sampling.encode()?;
        self.command.write_bytes(0, &bytes);
        self.submit(c, h, op, Stage::Updating)?;
        self.finish(c, h).await
    }
    /// Complete a pending setup or change. Never authorize DMA from an
    /// unrelated microcontroller response.
    pub async fn finish<R: Mmio, S: Mmio>(
        &mut self,
        c: &mut Controller<'_, R, S>,
        h: &impl Hal,
    ) -> Result<()> {
        if self.request.is_none() || c.uc_pending() != self.request {
            return Err(Invalid::State.into());
        }
        if let Err(e) = c.finish_uc(h).await {
            if c.uc_pending().is_none() {
                enter(h, &mut self.state, Stage::Lost);
            }
            return Err(e);
        }
        self.request = None;
        if self.state == Stage::Installing {
            self.mailbox.write(PRODUCER, 0);
            h.fence(Fence::DmaWrite);
            self.mailbox
                .write(CREDIT, (self.events.len() - BYTES) as u32);
            crate::regs::read(&self.mailbox, PRODUCER)?;
        }
        enter(h, &mut self.state, Stage::Live);
        Ok(())
    }
    /// Consume an event and return its ring credit.
    pub fn poll(&mut self, b: &impl Barrier) -> Result<Option<Report>> {
        if !matches!(self.state, Stage::Live | Stage::Updating) {
            return Err(Invalid::State.into());
        }
        let producer = crate::regs::read(&self.mailbox, PRODUCER)? as usize;
        if producer >= self.events.len() || !producer.is_multiple_of(BYTES) {
            return Err(Fault::Report.into());
        }
        if self.position == producer {
            return Ok(None);
        }
        b.fence(Fence::DmaRead);
        let at = self.position;
        self.events.sync_for_cpu(at, BYTES);
        let mut bytes = [0; BYTES];
        self.events.read_bytes(at, &mut bytes);
        self.events.sync_for_device(at, BYTES);
        self.position = (at + BYTES) % self.events.len();
        b.fence(Fence::DmaWrite);
        self.mailbox.write(CREDIT, at as u32);
        Ok(Some(Report::read(&bytes)))
    }
    /// Forget initialization only after firmware can no longer DMA.
    pub fn reset(&mut self, h: &impl Diag) {
        self.request = None;
        self.position = 0;
        enter(h, &mut self.state, Stage::New);
    }
}
